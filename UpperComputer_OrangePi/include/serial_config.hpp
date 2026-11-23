#pragma once

#include "json.hpp"
#include <string>
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <stdexcept>

// PCB4: Orange Pi USB host -> Type-C U22 -> CH340N U2 -> TC264 UART.
struct SerialConfig {
    // Empty preserves the old ttyUsb setting; "auto" selects a unique CH340.
    std::string device;
    int baudrate = 115200;
    // Enable only when firmware sends the original 8-byte pitch frame.
    bool receive_pitch = false;
    bool motion_enabled = false;
    std::string speed_units = "pwm_percent";
    // Algorithm demand multiplied by this factor becomes PWM percent.
    float speed_scale = 1.0f;
    float speed_limit_percent = 70.0f;
    bool motor_reverse = false;
    bool servo_reverse = false;
    int servo_min = 750;
    int servo_mid = 830;
    int servo_max = 910;
};

inline void to_json(nlohmann::json &j, const SerialConfig &config) {
    j = {{"device", config.device}, {"baudrate", config.baudrate},
         {"receive_pitch", config.receive_pitch},
         {"motion_enabled", config.motion_enabled}, {"speed_scale", config.speed_scale},
         {"speed_units", config.speed_units}, {"speed_limit_percent", config.speed_limit_percent},
         {"motor_reverse", config.motor_reverse}, {"servo_reverse", config.servo_reverse},
         {"servo_min", config.servo_min}, {"servo_mid", config.servo_mid},
         {"servo_max", config.servo_max}};
}

inline void from_json(const nlohmann::json &j, SerialConfig &config) {
    config.device = j.value("device", std::string{});
    config.baudrate = j.value("baudrate", 115200);
    config.receive_pitch = j.value("receive_pitch", false);
    config.motion_enabled = j.value("motion_enabled", false);
    config.speed_units = j.value("speed_units", std::string("pwm_percent"));
    config.speed_scale = j.value("speed_scale", 1.0f);
    config.speed_limit_percent = j.value("speed_limit_percent", 70.0f);
    config.motor_reverse = j.value("motor_reverse", false);
    config.servo_reverse = j.value("servo_reverse", false);
    config.servo_min = j.value("servo_min", 750);
    config.servo_mid = j.value("servo_mid", 830);
    config.servo_max = j.value("servo_max", 910);
}

inline void validateSerialMapping(const SerialConfig &config) {
    if (config.servo_min < 710 || config.servo_max > 910 ||
        config.servo_min >= config.servo_mid || config.servo_mid >= config.servo_max)
        throw std::invalid_argument("Invalid TC264 servo calibration");
    if (config.speed_units != "pwm_percent" || !std::isfinite(config.speed_limit_percent) ||
        config.speed_limit_percent <= 0 || config.speed_limit_percent > 70)
        throw std::invalid_argument("Drive requires PWM percent with a limit in (0,70]");
    if (!std::isfinite(config.speed_scale) || config.speed_scale < 0 ||
        (config.motion_enabled && config.speed_scale == 0))
        throw std::invalid_argument("Motion requires a positive demand-to-PWM scale");
    if (config.baudrate != 115200)
        throw std::invalid_argument("Current TC264 firmware requires 115200 baud");
    if (config.receive_pitch)
        throw std::invalid_argument("TC264 has no legacy pitch telemetry; set receive_pitch=false");
}

struct Tc264Command { float speed; uint16_t servo; };

inline Tc264Command mapControl(float legacySpeed, int legacyServo, const SerialConfig &config) {
    validateSerialMapping(config);
    if (!config.motion_enabled) return {0.0f, static_cast<uint16_t>(config.servo_mid)};
    const float raw = legacySpeed * config.speed_scale;
    if (!std::isfinite(raw)) throw std::invalid_argument("Non-finite PWM demand");
    const float speed = std::max(-config.speed_limit_percent,
        std::min(config.speed_limit_percent, raw)) * (config.motor_reverse ? -1 : 1);
    const int value = std::max(3000, std::min(4700, legacyServo));
    float servo = value <= 3840
        ? config.servo_mid + (value - 3840) * (config.servo_mid - config.servo_min) / 840.0f
        : config.servo_mid + (value - 3840) * (config.servo_max - config.servo_mid) / 860.0f;
    if (config.servo_reverse) {
        servo = value <= 3840
            ? config.servo_mid + (3840 - value) * (config.servo_max - config.servo_mid) / 840.0f
            : config.servo_mid - (value - 3840) * (config.servo_mid - config.servo_min) / 860.0f;
    }
    return {speed, static_cast<uint16_t>(std::lround(servo))};
}
