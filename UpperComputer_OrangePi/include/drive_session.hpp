#pragma once
#include "uart.hpp"

// A single owner sends one command at a time and consumes the matching ACK.
// Startup uses diagnostics only; no actuator is enabled during identification.
class DriveSession {
public:
    explicit DriveSession(const std::string &device) : uart(device) {
        if (uart.open() != 0) throw std::runtime_error("Serial open failed");
        icar_serial::Feedback feedback;
        const auto drainEnd = Clock::now() + std::chrono::milliseconds(150);
        while (Clock::now() < drainEnd && uart.readFeedback(feedback, 10)) {}
        // Two different markers reject an old buffered handshake response.
        for (uint16_t marker : {uint16_t(828), uint16_t(829)}) {
            if (!uart.carControl(0, marker, 0)) throw std::runtime_error("Handshake write failed");
            bool found = false;
            const auto end = Clock::now() + std::chrono::milliseconds(200);
            while (Clock::now() < end) {
                if (!uart.readFeedback(feedback, 10)) continue;
                if (feedback.targetSpeed == 0 && feedback.servo == marker &&
                    (feedback.status & 0x77) == 0x45 &&
                    (marker == 828 || feedback.sequence == uint8_t(sequence + 1))) {
                    sequence = feedback.sequence;
                    found = true;
                    break;
                }
            }
            if (!found) throw std::runtime_error("TC264 percent-drive handshake failed");
        }
        send(0, 0);
    }
    DriveSession(const DriveSession &) = delete;
    DriveSession &operator=(const DriveSession &) = delete;
    ~DriveSession() { emergencyStop(); }

    void send(float percent, uint16_t servo) {
        if (!uart.driveControl(percent, servo)) throw std::runtime_error("Drive write failed");
        const uint8_t expected = ++sequence;
        const auto end = Clock::now() + std::chrono::milliseconds(120);
        while (Clock::now() < end) {
            icar_serial::Feedback feedback;
            if (!uart.readFeedback(feedback, 10) || feedback.sequence != expected) continue;
            const uint16_t acknowledgedServo = servo ? servo : icar_serial::defaultServoMid;
            const uint8_t expectedStatus = servo ? 0x41 : 0x44;
            if (feedback.targetSpeed != percent || feedback.servo != acknowledgedServo ||
                (feedback.status & 0x77) != expectedStatus)
                throw std::runtime_error("TC264 returned an unexpected command/status");
            ++acknowledged;
            return;
        }
        throw std::runtime_error("TC264 acknowledgement timed out");
    }
    void emergencyStop() noexcept {
        try { uart.carControl(0, icar_serial::defaultServoMid, 0); } catch (...) {}
    }
    void configureEncoder(float countsPerMeter, int sign) {
        if(!uart.configureEncoder(countsPerMeter,sign)) throw std::runtime_error("Encoder config write failed");
        const uint8_t expected=++sequence;
        const auto end=Clock::now()+std::chrono::milliseconds(200);
        bool acknowledgedConfig=false;
        while(Clock::now()<end) {
            icar_serial::Feedback f;
            if(uart.readFeedback(f,10) && f.sequence==expected) acknowledgedConfig=true;
            const auto s=telemetry();
            if(acknowledgedConfig && s.received && s.value.commandSequence==expected &&
                (s.value.status&0x15)==0x11 && (countsPerMeter==0 || (s.value.status&2)) &&
                ((s.value.status&32)!=0)==(sign<0) &&
                s.value.countsPerMeter==countsPerMeter) return;
        }
        throw std::runtime_error("Encoder configuration was not acknowledged while stopped");
    }
    icar_serial::OdometrySnapshot telemetry() const { return uart.telemetry(); }
    unsigned ackCount() const { return acknowledged; }
private:
    using Clock = std::chrono::steady_clock;
    Uart uart;
    uint8_t sequence = 0;
    unsigned acknowledged = 0;
};
