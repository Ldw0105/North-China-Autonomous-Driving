#pragma once
/**
 * Original protocol: (c) 2024 SaiShu.Lcc.; Leo; https://bjsstech.com
 * SASU-北京赛曙科技有限公司，开源学习，请勿商用。
 * USB serial adaptation: Orange Pi 5 -> PCB4 CH340N -> TC264.
 */

#include "serial_protocol.hpp"
#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#include <atomic>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

class Uart {
public:
    explicit Uart(const std::string &port, int baudrate = 115200,
                  uint16_t stopServo = icar_serial::defaultServoMid)
        : portName(port), baudrate(baudrate), stopServo(stopServo) {}
    ~Uart() { close(); }

    bool keypress = false;
    std::atomic<float> pitch_angle{0.0f};
    std::atomic<bool> has_pitch{false};
    enum Buzzer { BUZZER_OK = 0, BUZZER_WARNNING, BUZZER_FINISH,
                  BUZZER_DING, BUZZER_START };

    int open() {
        if (isOpen.load()) return -1;
        try {
            const auto rate = baudRate(baudrate);
            serialFd = ::open(portName.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
            if (serialFd < 0) throw std::runtime_error(std::strerror(errno));
            if (ioctl(serialFd, TIOCEXCL) != 0)
                throw std::runtime_error("Cannot claim exclusive serial access");
            exclusiveClaimed = true;
            termios settings{};
            if (tcgetattr(serialFd, &settings) != 0) throw std::runtime_error(std::strerror(errno));
            cfmakeraw(&settings);
            settings.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
            settings.c_cflag |= CS8 | CLOCAL | CREAD;
            settings.c_cc[VMIN] = 0;
            settings.c_cc[VTIME] = 0;
            if (cfsetispeed(&settings, rate) != 0 || cfsetospeed(&settings, rate) != 0 ||
                tcsetattr(serialFd, TCSANOW, &settings) != 0)
                throw std::runtime_error(std::strerror(errno));
        } catch (const std::exception &e) {
            std::cerr << "[Serial] Cannot open " << portName << ": " << e.what()
                      << ". Check serial.device, baudrate, permissions and port ownership.\n";
            if (serialFd >= 0) {
                if (exclusiveClaimed) ioctl(serialFd, TIOCNXCL);
                ::close(serialFd);
            }
            exclusiveClaimed = false;
            serialFd = -1;
            return -2;
        }
        parser.reset();
        feedbackParser.reset();
        telemetryParser.reset();
        { std::lock_guard<std::mutex> lock(telemetryMutex); odometryReceived=false; }
        has_pitch.store(false);
        pitch_angle.store(0.0f);
        controlSent = false;
        isOpen.store(true);
        std::cout << "[Serial] " << portName << " @ " << baudrate << " 8N1\n";
        return 0;
    }

    void startReceive() {
        if (!isOpen.load() || receiveRunning.load()) return;
        if (threadRec && threadRec->joinable()) threadRec->join();
        receiveRunning.store(true);
        threadRec = std::make_unique<std::thread>([this]() {
            while (receiveRunning.load()) receiveCheck();
        });
    }

    // Called after control producers have stopped. A read timeout lets join finish.
    void close() noexcept {
        receiveRunning.store(false);
        if (threadRec && threadRec->joinable()) threadRec->join();
        threadRec.reset();
        std::lock_guard<std::mutex> guard(writeMutex);
        if (serialFd < 0) return;
        if (isOpen.load() && controlSent) writeControl(0.0f, stopServo, 0);
        isOpen.store(false);
        // Bound the output-drain wait, including on unplug. No throwing library
        // destructor and no unbounded tcdrain() call are involved.
        if (controlSent) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
            int pending = 0;
            while (ioctl(serialFd, TIOCOUTQ, &pending) == 0 && pending > 0 &&
                   std::chrono::steady_clock::now() < deadline)
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        if (exclusiveClaimed) ioctl(serialFd, TIOCNXCL);
        exclusiveClaimed = false;
        ::close(serialFd);
        serialFd = -1;
    }

    bool carControl(float speed, uint16_t servo, uint16_t flag) {
        std::lock_guard<std::mutex> guard(writeMutex);
        return writeControl(speed, servo, flag);
    }

    bool benchControl(uint16_t motorDuty, uint16_t pulseMs, uint16_t servo) {
        const auto frame = icar_serial::encodeBench(motorDuty, pulseMs, servo);
        std::lock_guard<std::mutex> guard(writeMutex);
        return writeFrame(frame);
    }

    bool driveControl(float percent, uint16_t servo) {
        const auto frame = icar_serial::encodeDrive(percent, servo);
        std::lock_guard<std::mutex> guard(writeMutex);
        return writeFrame(frame);
    }

    bool configureEncoder(float countsPerMeter, int sign) {
        const auto frame=icar_serial::encodeEncoderConfig(countsPerMeter,sign);
        std::lock_guard<std::mutex> guard(writeMutex);
        return writeFrame(frame);
    }
    icar_serial::OdometrySnapshot telemetry() const {
        std::lock_guard<std::mutex> lock(telemetryMutex);
        icar_serial::OdometrySnapshot s;
        s.value=odometry; s.received=odometryReceived;
        if(s.received) s.ageMs=std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now()-odometryAt).count();
        return s;
    }

    // Synchronous test feedback; do not use together with the legacy RX thread.
    bool readFeedback(icar_serial::Feedback &feedback, int timeoutMs = 200) {
        if (serialFd < 0 || receiveRunning.load()) return false;
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        while (std::chrono::steady_clock::now() < end) {
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                end - std::chrono::steady_clock::now()).count();
            pollfd descriptor{serialFd, POLLIN, 0};
            const int ready = poll(&descriptor, 1, static_cast<int>(remaining));
            if (ready < 0 && errno == EINTR) continue;
            if (ready <= 0 || (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))) return false;
            uint8_t byte;
            const auto count = ::read(serialFd, &byte, 1);
            if (count < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
            if (count != 1) return false;
            icar_serial::Odometry value;
            const auto message=telemetryParser.push(byte,feedback,value);
            if(message==icar_serial::TelemetryParser::Message::Odometry) rememberOdometry(value);
            if(message==icar_serial::TelemetryParser::Message::Feedback) return true;
        }
        return false;
    }

    void receiveCheck() {
        if (serialFd < 0) { receiveRunning.store(false); return; }
        pollfd descriptor{serialFd, POLLIN, 0};
        const int ready = poll(&descriptor, 1, 30);
        if (ready == 0 || (ready < 0 && errno == EINTR)) return;
        if (ready < 0 || (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))) {
            std::cerr << "[Serial] Receive connection lost on " << portName << '\n';
            receiveRunning.store(false);
            return;
        }
        unsigned char byte = 0;
        const auto count = ::read(serialFd, &byte, 1);
        if (count < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) return;
        if (count != 1) {
            std::cerr << "[Serial] Receive failed on " << portName << '\n';
            receiveRunning.store(false);
            return;
        }
        float pitch;
        icar_serial::Feedback feedback;
        icar_serial::Odometry odometryValue;
        if(telemetryParser.push(byte,feedback,odometryValue)==icar_serial::TelemetryParser::Message::Odometry)
            rememberOdometry(odometryValue);
        if (parser.push(byte, pitch)) {
            pitch_angle.store(pitch);
            has_pitch.store(true);
        }
    }

    static speed_t baudRate(int baudrate) {
        switch (baudrate) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default: throw std::invalid_argument("Unsupported serial baudrate: " + std::to_string(baudrate));
        }
    }

private:
    void rememberOdometry(const icar_serial::Odometry &value) {
        std::lock_guard<std::mutex> lock(telemetryMutex);
        if(!odometryReceived || value.sampleSequence!=odometry.sampleSequence) {
            odometryAt=std::chrono::steady_clock::now();
        }
        odometry=value; odometryReceived=true;
    }
    bool writeControl(float speed, uint16_t servo, uint16_t flag) {
        if (!isOpen.load() || serialFd < 0) return false;
        if (!std::isfinite(speed)) {
            std::cerr << "[Serial] Refusing non-finite speed\n";
            return false;
        }
        if (std::fabs(speed) > 10.0f || servo < 250 || servo > 1250) {
            std::cerr << "[Serial] TC264 command outside calibrated speed/servo range\n";
            return false;
        }
        const auto frame = icar_serial::encodeControl(speed, servo, flag);
        return writeFrame(frame);
    }

    bool writeFrame(const icar_serial::ControlFrame &frame) {
        if (!isOpen.load() || serialFd < 0) return false;
        // Serialize complete frames and handle partial writes with a deadline.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
        std::size_t offset = 0;
        while (offset < frame.size()) {
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - std::chrono::steady_clock::now()).count();
            if (remaining <= 0) {
                std::cerr << "[Serial] Write timed out on " << portName << '\n';
                return false;
            }
            pollfd descriptor{serialFd, POLLOUT, 0};
            const int ready = poll(&descriptor, 1, static_cast<int>(remaining));
            if (ready < 0 && errno == EINTR) continue;
            if (ready <= 0 || (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))) {
                std::cerr << "[Serial] Send failed or disconnected: " << portName << '\n';
                return false;
            }
            const auto count = ::write(serialFd, frame.data() + offset, frame.size() - offset);
            if (count < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
            if (count <= 0) {
                std::cerr << "[Serial] Send failed on " << portName << ": " << std::strerror(errno) << '\n';
                return false;
            }
            offset += static_cast<std::size_t>(count);
        }
        controlSent = true;
        return true;
    }

    std::string portName;
    int baudrate;
    uint16_t stopServo;
    int serialFd = -1;
    std::unique_ptr<std::thread> threadRec;
    std::atomic<bool> isOpen{false};
    std::atomic<bool> receiveRunning{false};
    std::mutex writeMutex;
    bool controlSent = false;
    bool exclusiveClaimed = false;
    icar_serial::PitchParser parser;
    icar_serial::FeedbackParser feedbackParser;
    icar_serial::TelemetryParser telemetryParser;
    mutable std::mutex telemetryMutex;
    icar_serial::Odometry odometry;
    bool odometryReceived=false;
    std::chrono::steady_clock::time_point odometryAt;
};
