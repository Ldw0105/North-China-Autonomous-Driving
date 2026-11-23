#pragma once
#include "serial_protocol.hpp"
#include "json.hpp"
#include <algorithm>
#include <string>

struct MotionControlSettings {
    std::string mode = "pwm_percent";
    float encoderCountsPerMeter = 0;
    int encoderSign = 1;
    bool calibrated = false;
    int feedbackTimeoutMs = 150;
    float algorithmUnitToMps = .02f;
    float maxSpeedMps = .45f;
    float kp = 20, ki = 10, feedforward = 40, maxPwmPercent = 20;
    static MotionControlSettings read(const nlohmann::json &j) {
        MotionControlSettings s;
        if (j.is_null()) return s;
        if (!j.is_object()) throw std::invalid_argument("motion must be an object");
        s.mode=j.value("mode",s.mode);
        s.encoderCountsPerMeter=j.value("encoder_counts_per_meter",s.encoderCountsPerMeter);
        s.encoderSign=j.value("encoder_sign",s.encoderSign);
        s.calibrated=j.value("calibrated",s.calibrated);
        s.feedbackTimeoutMs=j.value("feedback_timeout_ms",s.feedbackTimeoutMs);
        s.algorithmUnitToMps=j.value("algorithm_unit_to_mps",s.algorithmUnitToMps);
        s.maxSpeedMps=j.value("max_speed_mps",s.maxSpeedMps);
        s.kp=j.value("kp",s.kp); s.ki=j.value("ki",s.ki);
        s.feedforward=j.value("feedforward",s.feedforward);
        s.maxPwmPercent=j.value("max_pwm_percent",s.maxPwmPercent);
        s.validate(); return s;
    }
    void validate() const {
        for(float v : {encoderCountsPerMeter,algorithmUnitToMps,maxSpeedMps,kp,ki,feedforward,maxPwmPercent})
            if(!std::isfinite(v) || v<0) throw std::invalid_argument("motion values must be finite and nonnegative");
        if ((mode!="pwm_percent" && mode!="speed_mps") || (encoderSign!=1 && encoderSign!=-1) ||
            feedbackTimeoutMs<=0 || maxPwmPercent>70 ||
            maxPwmPercent<=0 || maxSpeedMps<=0 || algorithmUnitToMps<=0)
            throw std::invalid_argument("Invalid motion mode, sign, timeout or limits");
        if(mode=="speed_mps" && (!calibrated || encoderCountsPerMeter<=0))
            throw std::invalid_argument("speed_mps requires calibrated encoder counts/m");
    }
    nlohmann::json toJson() const {
        return {{"mode",mode},{"encoder_counts_per_meter",encoderCountsPerMeter},{"encoder_sign",encoderSign},
            {"calibrated",calibrated},{"feedback_timeout_ms",feedbackTimeoutMs},
            {"algorithm_unit_to_mps",algorithmUnitToMps},{"max_speed_mps",maxSpeedMps},
            {"kp",kp},{"ki",ki},{"feedforward",feedforward},{"max_pwm_percent",maxPwmPercent}};
    }
};

class MotionControl {
public:
    explicit MotionControl(MotionControlSettings settings = {}) : settings(settings) { settings.validate(); }
    bool feedbackValid(const icar_serial::OdometrySnapshot &snapshot) const {
        const auto &o=snapshot.value;
        return snapshot.received && snapshot.ageMs>=0 && snapshot.ageMs<=settings.feedbackTimeoutMs &&
            (o.status&0x1f)==0x13 && ((o.status&32)!=0)==(settings.encoderSign<0) &&
            std::isfinite(o.speedMps) && std::isfinite(o.countsPerMeter) &&
            std::fabs(o.countsPerMeter-settings.encoderCountsPerMeter)<=
                settings.encoderCountsPerMeter*.0001f;
    }
    float output(float demand,const icar_serial::OdometrySnapshot &snapshot,float dtSeconds) {
        if (!std::isfinite(demand)) { integral=0; return 0; }
        if (settings.mode=="pwm_percent") return demand;
        const auto &o=snapshot.value;
        if (!feedbackValid(snapshot) || !std::isfinite(dtSeconds) || dtSeconds<=0) {
            integral=0; return 0;
        }
        const float target=std::clamp(demand*settings.algorithmUnitToMps,-settings.maxSpeedMps,settings.maxSpeedMps);
        if(target==0 || (previousTarget*target<0)) integral=0;
        previousTarget=target;
        if(target==0) return 0;
        const float error=target-o.speedMps;
        const float next=std::clamp(integral+error*std::min(dtSeconds,.1f)*settings.ki,
                                    -settings.maxPwmPercent,settings.maxPwmPercent);
        const float base=target*settings.feedforward+settings.kp*error;
        // Integrate only if it is not driving an already saturated output farther.
        if ((base+next<=settings.maxPwmPercent || error<0) &&
            (base+next>=-settings.maxPwmPercent || error>0)) integral=next;
        // A positive demand never commands active reverse braking (and vice versa).
        return target>0 ? std::clamp(base+integral,0.0f,settings.maxPwmPercent) :
            std::clamp(base+integral,-settings.maxPwmPercent,0.0f);
    }
private:
    MotionControlSettings settings;
    float integral=0, previousTarget=0;
};
