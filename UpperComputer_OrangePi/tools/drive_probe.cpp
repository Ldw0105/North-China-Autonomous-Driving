#include "../include/serial_device.hpp"
#include "../include/uart.hpp"
#include <csignal>
#include <iomanip>

static volatile std::sig_atomic_t interrupted = 0;
static void stopSignal(int) { interrupted = 1; }

static icar_serial::Feedback matched(Uart &uart, uint8_t sequence, float demand,
                                     uint16_t servo, bool disabled) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
    while (!interrupted && std::chrono::steady_clock::now() < until) {
        icar_serial::Feedback reply;
        if (!uart.readFeedback(reply, 25) || reply.sequence != sequence) continue;
        if (reply.targetSpeed != demand || reply.servo != servo || !(reply.status & 0x40) ||
            bool(reply.status & 4) != disabled || (reply.status & 0x30))
            throw std::runtime_error("Unexpected drive acknowledgement");
        return reply;
    }
    throw std::runtime_error("No matching drive acknowledgement; outputs will be stopped");
}

int main(int argc, char **argv) {
    try {
        std::string device = "auto";
        float percent = 0;
        int servo = 0, duration = 1000;
        bool verify = false, dryRun = false, stop = false, requested = false;
        for (int i = 1; i < argc; ++i) {
            const std::string option = argv[i];
            auto value = [&]() {
                if (++i == argc) throw std::invalid_argument("Missing argument");
                return std::string(argv[i]);
            };
            if (option == "--device") device = value();
            else if (option == "--percent") { percent = std::stof(value()); requested = true; }
            else if (option == "--servo") { servo = std::stoi(value()); requested = true; }
            else if (option == "--duration-ms") duration = std::stoi(value());
            else if (option == "--verify") verify = true;
            else if (option == "--stop") stop = true;
            else if (option == "--dry-run") dryRun = true;
            else if (option == "--help") {
                std::cout << "drive_probe --device auto [--stop | --verify | --percent -70..70 --servo 710..910]\n"
                             "  [--duration-ms 1..5000] [--dry-run]\n"
                             "--verify sends nonzero PWM requests: actuator power MUST be off.\n"
                             "No arguments: stop both outputs. Zero percent with servo 830 holds steering.\n";
                return 0;
            } else throw std::invalid_argument("Unknown option: " + option);
        }
        if ((verify && (requested || stop || dryRun)) || (stop && requested) ||
            duration < 1 || duration > 5000 || servo < 0 || servo > 65535)
            throw std::invalid_argument("Invalid drive options");
        if (requested && servo == 0 && percent != 0) servo = 830;
        const auto packet = icar_serial::encodeDrive(percent, static_cast<uint16_t>(servo));
        if (dryRun) {
            for (auto byte : packet) std::cout << std::hex << std::setw(2) << std::setfill('0') << int(byte) << ' ';
            std::cout << '\n'; return 0;
        }
        std::signal(SIGINT, stopSignal);
        std::signal(SIGTERM, stopSignal);
        Uart uart(icar_serial::resolveDevice(device), 115200);
        if (uart.open() != 0) return 1;
        icar_serial::Feedback reply;
        while (uart.readFeedback(reply, 30)) {}
        const uint16_t identifyServo = icar_serial::defaultServoMid - 1;
        if (!uart.carControl(0, identifyServo, 0)) throw std::runtime_error("Zero write failed");
        const auto identifyEnd = std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
        bool identified = false;
        while (std::chrono::steady_clock::now() < identifyEnd) {
            if (uart.readFeedback(reply, 50) && reply.servo == identifyServo && reply.targetSpeed == 0 &&
                (reply.status & 0x45) == 0x45 && !(reply.status & 0x30)) {
                identified = true; break;
            }
        }
        if (!identified) throw std::runtime_error("Percent-drive firmware not identified; no drive frame sent");
        uint8_t seq = reply.sequence;
        auto command = [&](float pwm, uint16_t angle) {
            if (!uart.driveControl(pwm, angle)) throw std::runtime_error("Drive write failed");
            reply = matched(uart, ++seq, pwm, angle ? angle : 830, angle == 0);
        };
        command(0, 0);
        if (verify) {
            for (int i = 0; i < 12; ++i) {
                command(i < 6 ? 8.0f : -8.0f, i < 6 ? 810 : 850);
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            bool timedOut = false;
            const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(650);
            while (!interrupted && std::chrono::steady_clock::now() < end) {
                if (uart.readFeedback(reply, 50) && reply.sequence == seq &&
                    (reply.status & 7) == 6 && reply.targetSpeed == 0 && reply.servo == 830) {
                    timedOut = true; break;
                }
            }
            if (!timedOut) throw std::runtime_error("Watchdog timeout not acknowledged");
            command(0, 0);
            std::cout << "PASS: simultaneous percent-PWM and steering, renewal, reversal requests, timeout and stop.\n";
            std::cout << "Software acknowledgements only; physical direction and waveform require observation.\n";
        } else if (!requested || stop) {
            command(0, 0);
            std::cout << "PASS: both outputs disabled, seq=" << int(seq) << '\n';
        } else {
            const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(duration);
            while (!interrupted && std::chrono::steady_clock::now() < end) {
                command(percent, static_cast<uint16_t>(servo));
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            if (!interrupted) command(0, 0);
            std::cout << "Finished: demand=" << percent << "% servo=" << servo << "; closing with zero output.\n";
        }
        uart.close();
        return interrupted ? 130 : 0;
    } catch (const std::exception &error) {
        std::cerr << "[Drive probe] " << error.what() << '\n';
        return 1;
    }
}
