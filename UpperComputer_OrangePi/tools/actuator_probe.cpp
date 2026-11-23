#include "../include/serial_device.hpp"
#include "../include/uart.hpp"
#include <iomanip>

int main(int argc, char **argv) {
    try {
        std::string device = "auto";
        int motor = 0, servo = 0, pulseMs = 150, modes = 0;
        bool dryRun = false, stop = false;
        for (int i = 1; i < argc; ++i) {
            const std::string option = argv[i];
            auto value = [&]() {
                if (++i >= argc) throw std::invalid_argument("Missing value for " + option);
                return std::string(argv[i]);
            };
            auto number = [&]() {
                const auto text = value();
                std::size_t used = 0;
                const int result = std::stoi(text, &used);
                if (used != text.size()) throw std::invalid_argument("Invalid number: " + text);
                return result;
            };
            if (option == "--device") device = value();
            else if (option == "--motor-percent") { motor = number(); ++modes; }
            else if (option == "--servo") { servo = number(); ++modes; }
            else if (option == "--stop") { stop = true; ++modes; }
            else if (option == "--pulse-ms") pulseMs = number();
            else if (option == "--dry-run") dryRun = true;
            else if (option == "--help") {
                std::cout << "actuator_probe --device auto|/dev/ttyUSB0\n"
                             "  --servo 710..910 --pulse-ms 1..250\n"
                             "  --motor-percent 1..20 --pulse-ms 1..5000\n"
                             "  --stop | --dry-run\n"
                             "Exactly one actuator per command; no automatic repeat.\n";
                return 0;
            } else throw std::invalid_argument("Unknown option: " + option);
        }
        if (modes != 1) throw std::invalid_argument("Choose exactly one of --servo, --motor-percent, --stop");
        if (!stop && (pulseMs < 1 || pulseMs > (motor ? 5000 : 250) || motor < 0 || motor > 20 ||
            (servo == 0 && motor == 0) || (servo && (servo < 710 || servo > 910))))
            throw std::invalid_argument("Command outside actuator test limits");
        const auto duty = static_cast<uint16_t>(motor * 100);
        const auto duration = static_cast<uint16_t>(stop ? 0 : pulseMs);
        const auto steering = static_cast<uint16_t>(servo);
        const auto frame = icar_serial::encodeBench(duty, duration, steering);
        if (dryRun) {
            for (std::size_t i = 0; i < frame.size(); ++i)
                std::cout << (i ? " " : "") << std::hex << std::setfill('0') << std::setw(2) << int(frame[i]);
            std::cout << '\n';
            return 0;
        }
        Uart uart(icar_serial::resolveDevice(device), 115200);
        if (uart.open() != 0) return 1;
        // A previous tool's closing zero command can leave ACK/timeout packets
        // queued in the USB driver. Drain them before establishing our sequence.
        icar_serial::Feedback stale;
        const auto drainUntil = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
        while (std::chrono::steady_clock::now() < drainUntil && uart.readFeedback(stale, 50)) {}
        // A zero control command cancels any prior test and identifies the firmware
        // before the one potentially moving command is sent.
        const uint16_t identifyServo = icar_serial::defaultServoMid - 1;
        if (!uart.carControl(0, identifyServo, 0)) return 1;
        icar_serial::Feedback baseline;
        const auto identifyUntil = std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
        bool identified = false;
        while (std::chrono::steady_clock::now() < identifyUntil) {
            if (uart.readFeedback(baseline, 100) && baseline.targetSpeed == 0 &&
                baseline.servo == identifyServo && (baseline.status & 0x0d) == 0x0d &&
                !(baseline.status & 0x30)) { identified = true; break; }
        }
        if (!identified) throw std::runtime_error("Bench firmware not identified; no actuator test sent");
        if (!uart.benchControl(duty, duration, steering)) return 1;
        bool acknowledged = false, finished = false;
        uint8_t acceptedSequence = 0;
        const auto expected = static_cast<uint8_t>(baseline.sequence + 1);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(duration + 1000);
        while (std::chrono::steady_clock::now() < deadline) {
            icar_serial::Feedback reply;
            if (!uart.readFeedback(reply, 100) || reply.sequence != expected) continue;
            const uint8_t outputs = reply.status & 0x30;
            std::cout << "RX seq=" << int(reply.sequence) << " servo=" << reply.servo
                      << " encoder_available=" << !(reply.status & 0x80)
                      << " motor_pulse=" << bool(outputs & 0x10)
                      << " servo_pulse=" << bool(outputs & 0x20) << '\n';
            if (!(reply.status & 8)) throw std::runtime_error("Unexpected firmware feedback");
            if (!stop && (reply.status & 1) && reply.targetSpeed == 0 &&
                reply.servo == (steering ? steering : icar_serial::defaultServoMid) &&
                outputs == (motor ? 0x10 : 0x20) && !(reply.status & 4)) {
                acknowledged = true;
                acceptedSequence = reply.sequence;
            }
            if (!(reply.status & 1) && outputs == 0 && (reply.status & 4) &&
                (stop || (acknowledged && reply.sequence == acceptedSequence))) {
                finished = true;
                break;
            }
        }
        if (!finished) throw std::runtime_error("No matched pulse completion feedback; stop command sent on close");
        uart.close();
        std::cout << "PASS: test command completed with outputs off. Physical movement requires observation.\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "[Actuator probe] " << error.what() << '\n';
        return 1;
    }
}
