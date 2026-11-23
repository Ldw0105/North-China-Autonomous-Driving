#include "../include/serial_device.hpp"
#include "../include/uart.hpp"
#include <chrono>
#include <iomanip>

int main(int argc, char **argv) {
    std::string device = "auto";
    int baudrate = 115200;
    int seconds = 0;
    uint16_t servoMid = icar_serial::defaultServoMid;
    bool list = argc == 1;
    bool sendStop = false;
    bool verify = false;
    bool dryRun = false;
    int count = 25;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::string argument = argv[i];
            auto value = [&]() -> std::string {
                if (++i == argc) throw std::invalid_argument("Missing value for " + argument);
                return argv[i];
            };
            if (argument == "--list") list = true;
            else if (argument == "--device") device = value();
            else if (argument == "--baud") baudrate = std::stoi(value());
            else if (argument == "--listen") {
                seconds = std::stoi(value());
                if (seconds < 1 || seconds > 3600) throw std::invalid_argument("--listen requires 1..3600 seconds");
            } else if (argument == "--servo-mid") {
                const int number = std::stoi(value());
                if (number < 250 || number > 1250) throw std::invalid_argument("TC264 servo requires 250..1250");
                servoMid = static_cast<uint16_t>(number);
            } else if (argument == "--send-stop") sendStop = true;
            else if (argument == "--verify") { verify = true; sendStop = true; }
            else if (argument == "--dry-run") dryRun = true;
            else if (argument == "--count") {
                count = std::stoi(value());
                if (count < 1 || count > 1000) throw std::invalid_argument("--count requires 1..1000");
            }
            else if (argument == "--help") {
                std::cout << "serial_probe [--list] [--device auto|/dev/ttyUSB0|/dev/serial/by-path/...]\n"
                             "             [--baud 115200] [--send-stop] [--servo-mid 750] [--listen 3]\n"
                             "             [--verify --count 25] [--dry-run]\n"
                             "Default: list only. Opening/listening sends no control frames.\n"
                             "--send-stop uses the TC264 10-byte protocol (zero speed).\n"
                             "--verify requires the new TC264 feedback test firmware.\n"
                             "--listen interprets TC264 feedback, not IMU pitch.\n";
                return 0;
            } else throw std::invalid_argument("Unknown option: " + argument);
        }
        if (dryRun) {
            const auto frame = icar_serial::encodeControl(0, servoMid, 0);
            for (std::size_t i = 0; i < frame.size(); ++i) {
                if (i) std::cout << ' ';
                std::cout << std::hex << std::setfill('0') << std::setw(2) << int(frame[i]);
            }
            std::cout << '\n';
            return 0;
        }
        if (list) {
            const auto devices = icar_serial::listDevices();
            for (const auto &entry : devices) {
                std::cout << entry.path << " USB " << entry.vendor << ':' << entry.product
                          << (entry.isCh340() ? " CH340/CH341 candidate" : "") << '\n';
            }
            if (devices.empty()) std::cout << "No USB serial devices. Check data cable, power and ch341 driver.\n";
            return 0;
        }
        Uart uart(icar_serial::resolveDevice(device), baudrate, servoMid);
        if (uart.open() != 0) return 1;
        if (verify) {
            uint8_t previous = 0;
            for (int i = 0; i < count; ++i) {
                if (!uart.carControl(0, servoMid, 0)) return 1;
                icar_serial::Feedback reply;
                if (!uart.readFeedback(reply) || reply.targetSpeed != 0 ||
                    reply.servo != servoMid || !(reply.status & 1) ||
                    (i > 0 && reply.sequence == previous)) {
                    std::cerr << "Feedback missing/mismatched. Check new firmware, run state and UART wiring.\n";
                    return 1;
                }
                previous = reply.sequence;
                std::cout << "ACK " << i + 1 << '/' << count << " seq=" << int(reply.sequence)
                          << " target=" << reply.targetSpeed << " measured=" << reply.measuredSpeed
                          << " servo=" << reply.servo << " outputs_disabled=" << bool(reply.status & 4) << '\n';
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            std::cout << "PASS: TC264 accepted and echoed " << count << " zero-speed frames.\n";
            uart.close();
            return 0;
        }
        if (sendStop) {
            const auto frame = icar_serial::encodeControl(0, servoMid, 0);
            std::cout << "STOP TX:" << std::hex << std::setfill('0');
            for (auto byte : frame) std::cout << ' ' << std::setw(2) << int(byte);
            std::cout << std::dec << '\n';
            if (!uart.carControl(0, servoMid, 0)) return 1;
            std::cout << "Frame written; this is not a firmware acknowledgement.\n";
        }
        if (seconds > 0) {
            const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(seconds);
            while (std::chrono::steady_clock::now() < end) {
                icar_serial::Feedback reply;
                if (uart.readFeedback(reply))
                    std::cout << "TC264 RX: target=" << reply.targetSpeed << " measured=" << reply.measuredSpeed
                              << " servo=" << reply.servo << " status=" << int(reply.status)
                              << " seq=" << int(reply.sequence) << '\n';
            }
        }
        uart.close();
    } catch (const std::exception &e) {
        std::cerr << "[Serial probe] " << e.what() << '\n';
        return 1;
    }
    return 0;
}
