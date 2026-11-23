#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

namespace icar_serial {
constexpr uint8_t frameHead = 0x42;
constexpr std::size_t controlFrameSize = 10;
constexpr std::size_t pitchFrameSize = 8;
constexpr uint16_t defaultServoMid = 830;
using ControlFrame = std::array<uint8_t, controlFrameSize>;

inline ControlFrame encodeBench(uint16_t motorDuty, uint16_t pulseMs, uint16_t servo) {
    const bool stop = motorDuty == 0 && pulseMs == 0 && servo == 0;
    const bool motor = motorDuty > 0 && motorDuty <= 2000 && servo == 0 && pulseMs > 0 && pulseMs <= 5000;
    const bool steering = motorDuty == 0 && servo >= 710 && servo <= 910 && pulseMs > 0 && pulseMs <= 250;
    if (!stop && !motor && !steering) throw std::invalid_argument("Bench command exceeds test limits");
    ControlFrame frame{{frameHead, 0x02, controlFrameSize}};
    frame[3] = motorDuty & 0xff; frame[4] = motorDuty >> 8;
    frame[5] = pulseMs & 0xff; frame[6] = pulseMs >> 8;
    frame[7] = servo & 0xff; frame[8] = servo >> 8;
    for (std::size_t i = 0; i < frame.size() - 1; ++i) frame.back() += frame[i];
    return frame;
}

// Address 1 is zero-only diagnostics, never actuator output in drive firmware.
inline ControlFrame encodeControl(float speed, uint16_t servo, uint16_t /*flag*/) {
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
                  "Protocol requires IEEE754 binary32");
    uint32_t speedBits;
    std::memcpy(&speedBits, &speed, sizeof(speedBits));
    ControlFrame frame{{frameHead, 0x01, controlFrameSize}};
    for (int i = 0; i < 4; ++i) frame[3 + i] = (speedBits >> (8 * i)) & 0xff;
    frame[7] = servo & 0xff;
    frame[8] = servo >> 8;
    uint8_t checksum = 0;
    for (std::size_t i = 0; i < frame.size() - 1; ++i) checksum += frame[i];
    frame.back() = checksum;
    return frame;
}

// Address 3 explicitly selects signed PWM percent, not physical speed.
inline ControlFrame encodeDrive(float percent, uint16_t servo) {
    const bool stop = percent == 0 && servo == 0;
    if (!std::isfinite(percent) || std::fabs(percent) > 70 ||
        (!stop && (servo < 710 || servo > 910)))
        throw std::invalid_argument("Drive requires -20..20 PWM percent and servo 710..910");
    auto frame = encodeControl(percent, servo, 0);
    frame[1] = 3;
    frame.back() += 2;
    return frame;
}

struct Feedback {
    float targetSpeed = 0;
    float measuredSpeed = 0;
    uint16_t servo = defaultServoMid;
    uint8_t status = 0;
    uint8_t sequence = 0;
};

inline ControlFrame encodeEncoderConfig(float countsPerMeter, int sign) {
    if (!std::isfinite(countsPerMeter) || countsPerMeter < 0 || (sign != 1 && sign != -1))
        throw std::invalid_argument("Encoder requires nonnegative counts/m and sign +/-1");
    auto frame = encodeControl(countsPerMeter, sign < 0 ? 3 : 1, 0);
    frame[1] = 4; frame.back() += 3;
    return frame;
}
struct Odometry {
    uint32_t sampleSequence = 0;
    uint32_t uptimeMs = 0;
    int32_t totalCounts = 0;
    float speedMps = 0;
    float distanceM = 0;
    int16_t appliedDuty = 0;
    uint8_t status = 0;
    uint8_t commandSequence = 0;
    float countsPerMeter = 0;
};
struct OdometrySnapshot {
    Odometry value;
    bool received = false;
    int64_t ageMs = 0;
};

// Demultiplex complete frames before decoding, so header-like payload bytes do
// not become false ACKs or feedback while the other frame type is in flight.
class TelemetryParser {
public:
    enum class Message { None, Feedback, Odometry };
    void reset() { buffer.clear(); }
    Message push(uint8_t byte, Feedback &feedback, Odometry &odometry) {
        buffer.push_back(byte);
        while (!buffer.empty()) {
            if (buffer.front() != frameHead) { buffer.erase(buffer.begin()); continue; }
            if (buffer.size() < 3) return Message::None;
            const unsigned length = buffer[1] == 8 && buffer[2] == 16 ? 16 :
                buffer[1] == 9 && buffer[2] == 32 ? 32 : 0;
            if (!length) { buffer.erase(buffer.begin()); continue; }
            if (buffer.size() < length) return Message::None;
            uint8_t sum = 0;
            for (unsigned i=0; i<length-1; ++i) sum += buffer[i];
            if (sum != buffer[length-1]) { buffer.erase(buffer.begin()); continue; }
            Message message = Message::None;
            if (length == 16) {
                Feedback f;
                f.targetSpeed = real(3); f.measuredSpeed = real(7);
                f.servo = word(11); f.status = buffer[13]; f.sequence = buffer[14];
                if (std::isfinite(f.targetSpeed) && std::isfinite(f.measuredSpeed)) {
                    feedback = f; message = Message::Feedback;
                }
            } else {
                Odometry o;
                o.sampleSequence = dword(3); o.uptimeMs = dword(7);
                const uint32_t counts = dword(11); std::memcpy(&o.totalCounts, &counts, 4);
                o.speedMps = real(15); o.distanceM = real(19);
                const uint16_t duty = word(23); std::memcpy(&o.appliedDuty, &duty, 2);
                o.status = buffer[25]; o.commandSequence = buffer[26]; o.countsPerMeter = real(27);
                if (std::isfinite(o.speedMps) && std::isfinite(o.distanceM) &&
                    std::isfinite(o.countsPerMeter) && o.countsPerMeter >= 0) {
                    odometry = o; message = Message::Odometry;
                }
            }
            buffer.erase(buffer.begin(), buffer.begin()+length);
            if (message != Message::None) return message;
        }
        return Message::None;
    }
private:
    uint16_t word(unsigned n) const { return uint16_t(buffer[n]) | (uint16_t(buffer[n+1])<<8); }
    uint32_t dword(unsigned n) const {
        uint32_t b=0; for(unsigned i=0;i<4;++i)b |= uint32_t(buffer[n+i])<<(8*i); return b;
    }
    float real(unsigned n) const { const auto b=dword(n); float f; std::memcpy(&f,&b,4); return f; }
    std::vector<uint8_t> buffer;
};

// Test firmware: 42 08 10 target_f32 measured_f32 servo_u16 status seq sum.
class FeedbackParser {
public:
    void reset() { buffer.clear(); }
    bool push(uint8_t byte, Feedback &feedback) {
        buffer.push_back(byte);
        while (!buffer.empty()) {
            if (buffer.front() != frameHead) { buffer.erase(buffer.begin()); continue; }
            if (buffer.size() < 3) return false;
            if (buffer[1] != 0x08 || buffer[2] != 16) { buffer.erase(buffer.begin()); continue; }
            if (buffer.size() < 16) return false;
            uint8_t sum = 0;
            for (int i = 0; i < 15; ++i) sum += buffer[i];
            if (sum != buffer[15]) { buffer.erase(buffer.begin()); continue; }
            Feedback value;
            uint32_t target = 0, measured = 0;
            for (int i = 0; i < 4; ++i) {
                target |= uint32_t(buffer[3 + i]) << (8 * i);
                measured |= uint32_t(buffer[7 + i]) << (8 * i);
            }
            std::memcpy(&value.targetSpeed, &target, 4);
            std::memcpy(&value.measuredSpeed, &measured, 4);
            value.servo = uint16_t(buffer[11]) | (uint16_t(buffer[12]) << 8);
            value.status = buffer[13];
            value.sequence = buffer[14];
            buffer.erase(buffer.begin(), buffer.begin() + 16);
            if (!std::isfinite(value.targetSpeed) || !std::isfinite(value.measuredSpeed)) continue;
            feedback = value;
            return true;
        }
        return false;
    }
private:
    std::vector<uint8_t> buffer;
};

// Optional legacy receive format: 42 address 08 float32_le checksum.
// The supplied PCB PDFs do not specify firmware message addresses.
class PitchParser {
public:
    void reset() { buffer.clear(); }
    bool push(uint8_t byte, float &pitch) {
        buffer.push_back(byte);
        while (!buffer.empty()) {
            if (buffer.front() != frameHead) { buffer.erase(buffer.begin()); continue; }
            if (buffer.size() < 3) return false;
            if (buffer[2] != pitchFrameSize) { buffer.erase(buffer.begin()); continue; }
            if (buffer.size() < pitchFrameSize) return false;
            uint8_t checksum = 0;
            for (std::size_t i = 0; i < pitchFrameSize - 1; ++i) checksum += buffer[i];
            if (checksum != buffer[pitchFrameSize - 1]) {
                buffer.erase(buffer.begin());
                continue;
            }
            uint32_t bits = 0;
            for (int i = 0; i < 4; ++i) bits |= uint32_t(buffer[3 + i]) << (8 * i);
            float value;
            std::memcpy(&value, &bits, sizeof(value));
            buffer.erase(buffer.begin(), buffer.begin() + pitchFrameSize);
            if (!std::isfinite(value)) continue;
            pitch = value;
            return true;
        }
        return false;
    }
private:
    std::vector<uint8_t> buffer;
};
} // namespace icar_serial
