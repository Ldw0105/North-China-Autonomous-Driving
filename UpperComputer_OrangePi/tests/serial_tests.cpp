#include "../include/uart.hpp"
#include "../include/serial_device.hpp"
#include "../param/param.hpp"
#include <chrono>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <unistd.h>

namespace {
void require(bool condition, const std::string &message) {
    if (!condition) throw std::runtime_error(message);
}

template <typename Callable> void requireThrows(Callable callable, const std::string &message) {
    bool threw = false;
    try { callable(); } catch (const std::exception &) { threw = true; }
    require(threw, message);
}

std::array<uint8_t, 8> pitchFrame(float value) {
    // Build the fixture independently of the receive parser.
    std::array<uint8_t, 8> bytes{{0x42, 0x02, 8}};
    uint32_t bits;
    std::memcpy(&bits, &value, 4);
    for (int i = 0; i < 4; ++i) bytes[3 + i] = (bits >> (8 * i)) & 255;
    for (int i = 0; i < 7; ++i) bytes[7] += bytes[i];
    return bytes;
}

void testProtocol() {
    const std::array<uint8_t, 10> golden{{0x42, 0x01, 0x0a, 0, 0, 0x80, 0x3f, 0xee, 2, 0xfc}};
    require(icar_serial::encodeControl(1, 750, 2) == golden, "TC264 control wire format changed");
    const std::array<uint8_t, 10> stop{{0x42, 1, 10, 0, 0, 0, 0, 0xee, 2, 0x3d}};
    require(icar_serial::encodeControl(0, 750, 0) == stop, "TC264 stop wire format changed");
    const auto reverse = icar_serial::encodeControl(-1, 750, 0x1234);
    require(reverse[5] == 0x80 && reverse[6] == 0xbf &&
            reverse[7] == 0xee && reverse[8] == 2 && reverse[9] == 0x7c,
            "Reverse/uint16 endian encoding");
    require(icar_serial::encodeControl(0, 750, 0x1234) == stop, "Unsupported flag leaked onto wire");
    const std::array<uint8_t, 10> drive{{0x42, 3, 10, 0, 0, 0, 0x41, 0x3e, 3, 0xd1}};
    require(icar_serial::encodeDrive(8, 830) == drive, "Percent drive wire format changed");
    require(icar_serial::encodeDrive(70, 830)[0] == 0x42, "70 percent drive rejected");
    requireThrows([] { icar_serial::encodeDrive(71, 830); }, "Drive limit ignored");
    requireThrows([] { icar_serial::encodeDrive(0, 709); }, "Servo limit ignored");
    icar_serial::PitchParser parser;
    float pitch = 0;
    for (uint8_t byte : {0x19, 0x00, 0x42, 0x01, 0x07})
        require(!parser.push(byte, pitch), "Accepted noise or invalid length");
    const auto good = pitchFrame(3.25f);
    for (std::size_t i = 0; i < good.size(); ++i)
        require(parser.push(good[i], pitch) == (i == good.size() - 1), "Partial-frame receive");
    require(pitch == 3.25f, "Pitch float decode");
    auto bad = good;
    bad.back() ^= 0x01;
    for (auto byte : bad) require(!parser.push(byte, pitch), "Accepted bad checksum");
    bool found = false;
    for (auto byte : good) found = parser.push(byte, pitch) || found;
    require(found && pitch == 3.25f, "Failed to resynchronize after bad frame");
    for (auto byte : pitchFrame(std::numeric_limits<float>::infinity()))
        require(!parser.push(byte, pitch), "Accepted non-finite telemetry");
    parser.reset();
    icar_serial::FeedbackParser feedbackParser;
    const std::array<uint8_t, 16> reply{{0x42, 8, 16, 0, 0, 0, 0, 0, 0, 0, 0, 0xee, 2, 5, 1, 0x50}};
    icar_serial::Feedback feedback;
    for (std::size_t i = 0; i < reply.size(); ++i)
        require(feedbackParser.push(reply[i], feedback) == (i == reply.size() - 1), "Feedback framing");
    require(feedback.targetSpeed == 0 && feedback.servo == 750 && feedback.status == 5 &&
            feedback.sequence == 1, "TC264 feedback decode");
    auto corrupt = reply;
    corrupt.back() ^= 1;
    for (const auto byte : corrupt) require(!feedbackParser.push(byte, feedback), "Bad feedback accepted");
    bool recovered = false;
    for (const auto byte : reply) recovered = feedbackParser.push(byte, feedback) || recovered;
    require(recovered, "Feedback resync failed");
}

struct TempTree {
    std::filesystem::path root;
    TempTree() {
        char pattern[] = "/tmp/icar-serial-test-XXXXXX";
        const char *path = mkdtemp(pattern);
        if (!path) throw std::runtime_error("mkdtemp failed");
        root = path;
        std::filesystem::create_directories(root / "sys");
    }
    ~TempTree() { std::error_code error; std::filesystem::remove_all(root, error); }
    void add(const std::string &name, const std::string &vid, const std::string &pid) {
        const auto usb = root / "usb" / name;
        const auto child = usb / "interface" / "port";
        std::filesystem::create_directories(child);
        std::ofstream(usb / "idVendor") << vid;
        std::ofstream(usb / "idProduct") << pid;
        std::filesystem::create_directories(root / "sys" / name);
        std::filesystem::create_directory_symlink(child, root / "sys" / name / "device");
    }
};

void testDevicesAndConfig() {
    TempTree tree;
    const auto sys = tree.root / "sys";
    const auto dev = tree.root / "dev";
    requireThrows([&] { icar_serial::resolveDevice("auto", 0, sys, dev); }, "Missing CH340 must fail");
    tree.add("ttyACM0", "0483", "5740");
    tree.add("ttyUSB7", "1a86", "7523");
    require(icar_serial::resolveDevice("auto", 0, sys, dev) == (dev / "ttyUSB7").string(),
            "Unique CH340 was not selected");
    tree.add("ttyUSB1", "1a86", "7523");
    requireThrows([&] { icar_serial::resolveDevice("auto", 0, sys, dev); }, "Ambiguous CH340 must fail");
    require(icar_serial::resolveDevice("/dev/serial/by-path/example", 0, sys, dev) ==
            "/dev/serial/by-path/example", "Explicit path not preserved");
    require(icar_serial::resolveDevice("", 7, sys, dev) == (dev / "ttyUSB7").string(), "Legacy ttyUsb fallback");
    requireThrows([&] { icar_serial::resolveDevice("", -1); }, "Negative legacy index accepted");
    requireThrows([] { Uart::baudRate(12345); }, "Unsupported baudrate accepted");
    nlohmann::json j;
    std::ifstream input("param/config_110.json");
    input >> j;
    const auto config = j.get<Config>();
    require(config.serial.device == "auto" && config.serial.baudrate == 115200 &&
            !config.serial.receive_pitch, "New serial config not loaded");
    const nlohmann::json saved = config;
    require(saved.at("serial").at("device") == "auto", "Serial config serialization");
    j.erase("serial");
    const auto old = j.get<Config>();
    require(old.serial.device.empty() && old.serial.baudrate == 115200, "Old config compatibility");
    j["serial"] = {{"device", "/dev/ttyUSB2"}, {"baudrate", 57600}, {"receive_pitch", true}};
    const auto custom = j.get<Config>();
    require(custom.serial.device == "/dev/ttyUSB2" && custom.serial.receive_pitch &&
            custom.serial.baudrate == 57600, "Custom config not loaded");
    SerialConfig mapping;
    require(mapControl(110, 4700, mapping).speed == 0 && mapControl(110, 4700, mapping).servo == 830,
            "Disabled mode allowed motion");
    mapping.motion_enabled = true;
    mapping.speed_units = "mps";
    requireThrows([&] { mapControl(110, 3840, mapping); }, "Unknown speed unit allowed motion");
    mapping.speed_units = "pwm_percent";
    require(mapControl(8, 3840, mapping).speed == 8, "Percent demand conversion failed");
    require(mapControl(0, 3000, mapping).servo == 750 && mapControl(0, 3840, mapping).servo == 830 &&
            mapControl(0, 4700, mapping).servo == 910, "Servo anchor conversion failed");
    require(mapControl(110, 3840, mapping).speed == 70, "Percent demand was not limited");
    mapping.motor_reverse = true;
    mapping.servo_reverse = true;
    require(mapControl(8, 3000, mapping).speed == -8 && mapControl(8, 3000, mapping).servo == 910,
            "Direction configuration ignored");
    requireThrows([&] { mapControl(std::numeric_limits<float>::infinity(), 3840, mapping); },
                  "Non-finite demand accepted");
}

struct Pty {
    int master = -1;
    std::string slaveName;
    Pty() {
        int slave;
        char name[256];
        if (openpty(&master, &slave, name, nullptr, nullptr) != 0)
            throw std::runtime_error("openpty failed");
        slaveName = name;
        ::close(slave);
    }
    ~Pty() { if (master >= 0) ::close(master); }
    std::vector<uint8_t> read(std::size_t count) {
        std::vector<uint8_t> result(count);
        std::size_t offset = 0;
        while (offset < count) {
            pollfd descriptor{master, POLLIN, 0};
            require(poll(&descriptor, 1, 1000) > 0, "PTY receive timed out");
            const auto bytes = ::read(master, result.data() + offset, count - offset);
            require(bytes > 0, "PTY read failed");
            offset += bytes;
        }
        return result;
    }
};

void testTransport() {
    Uart unopened("/dev/icar-missing-test-port");
    unopened.close();
    require(!unopened.carControl(0, 750, 0), "Unopened port send succeeded");
    require(unopened.open() != 0, "Missing port opened");
    unopened.close();

    Pty terminal;
    Uart uart(terminal.slaveName);
    // Keep an inspection descriptor before the exclusive claim. On a normal
    // (non-root) account a second open must now be rejected by the kernel.
    const int checkFd = ::open(terminal.slaveName.c_str(), O_RDWR | O_NOCTTY);
    require(uart.open() == 0, "PTY open failed");
    if (geteuid() != 0) {
        const int competing = ::open(terminal.slaveName.c_str(), O_RDWR | O_NOCTTY);
        const int openError = errno;
        if (competing >= 0) ::close(competing);
        require(competing < 0 && openError == EBUSY, "Serial exclusive ownership not enforced");
    }
    termios settings{};
    require(checkFd >= 0 && tcgetattr(checkFd, &settings) == 0, "Cannot inspect termios");
    require(cfgetospeed(&settings) == B115200 && (settings.c_cflag & CSIZE) == CS8 &&
            !(settings.c_cflag & (PARENB | CSTOPB | CRTSCTS)) &&
            !(settings.c_lflag & (ICANON | ECHO)), "Port not configured for raw 115200 8N1");
    ::close(checkFd);
    require(!uart.carControl(std::numeric_limits<float>::quiet_NaN(), 750, 0), "NaN speed accepted");
    require(!uart.carControl(110, 750, 0), "Unconverted speed accepted");
    require(!uart.carControl(0, 3840, 0), "Unconverted servo accepted");
    require(uart.carControl(1, 750, 2), "Control write failed");
    const auto bytes = terminal.read(10);
    const auto expected = icar_serial::encodeControl(1, 750, 2);
    require(std::equal(bytes.begin(), bytes.end(), expected.begin()), "Transport corrupted frame");

    uart.startReceive();
    const auto reply = pitchFrame(-4.5f);
    require(::write(terminal.master, reply.data(), 3) == 3, "PTY write failed");
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    require(!uart.has_pitch.load(), "Accepted partial telemetry");
    require(::write(terminal.master, reply.data() + 3, 5) == 5, "PTY write failed");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!uart.has_pitch.load() && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    require(uart.has_pitch.load() && uart.pitch_angle.load() == -4.5f, "Real receive-thread decode");
    const auto start = std::chrono::steady_clock::now();
    uart.close();
    require(std::chrono::steady_clock::now() - start < std::chrono::seconds(1), "Idle receive thread blocked close");
    const auto stop = terminal.read(10);
    const auto stopExpected = icar_serial::encodeControl(0, 830, 0);
    require(std::equal(stop.begin(), stop.end(), stopExpected.begin()), "Close did not send stop");
    uart.close();

    // Concurrent callers must not interleave complete control frames.
    require(uart.open() == 0, "Reopen failed");
    std::atomic<bool> writesOk{true};
    auto writer = [&](uint16_t flag) {
        for (int i = 0; i < 20; ++i) if (!uart.carControl(0, 750 + flag, 0)) writesOk.store(false);
    };
    std::thread first(writer, 1), second(writer, 2);
    first.join(); second.join();
    require(writesOk.load(), "Concurrent writes failed");
    const auto stream = terminal.read(40 * 10);
    const auto one = icar_serial::encodeControl(0, 751, 0);
    const auto two = icar_serial::encodeControl(0, 752, 0);
    for (int i = 0; i < 40; ++i) {
        const auto begin = stream.begin() + i * 10;
        require(std::equal(one.begin(), one.end(), begin) || std::equal(two.begin(), two.end(), begin),
                "Concurrent writes interleaved");
    }
    ::close(terminal.master);
    terminal.master = -1;
    require(!uart.carControl(0, 750, 0), "Disconnected transport reported success");
    uart.close();

    // A read-only probe must not transmit a stop command on destruction.
    Pty readOnly;
    Uart monitor(readOnly.slaveName);
    require(monitor.open() == 0, "Read-only probe open failed");
    pollfd descriptor{readOnly.master, POLLIN, 0};
    require(poll(&descriptor, 1, 30) == 0, "Opening sent an unsolicited frame");
    monitor.close();
    descriptor.revents = 0;
    poll(&descriptor, 1, 30);
    require(!(descriptor.revents & POLLIN), "Read-only close sent an unsolicited frame");

    // A stalled peer must not block the control thread indefinitely.
    Pty stalled;
    Uart blocked(stalled.slaveName);
    require(blocked.open() == 0, "Stalled-port open failed");
    bool timedOut = false;
    const auto fillStart = std::chrono::steady_clock::now();
    for (int i = 0; i < 10000; ++i) {
        if (!blocked.carControl(0, 750, 0)) { timedOut = true; break; }
    }
    require(timedOut, "Unconsumed output did not reach a bounded write timeout");
    require(std::chrono::steady_clock::now() - fillStart < std::chrono::seconds(3),
            "Stalled write exceeded deadline");
    blocked.close();
}
} // namespace

int main() {
    try {
        testProtocol();
        testDevicesAndConfig();
        testTransport();
        std::cout << "PASS: wire format, parser, device selection, config compatibility, PTY TX/RX and lifecycle\n";
    } catch (const std::exception &e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    return 0;
}
