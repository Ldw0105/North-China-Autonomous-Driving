#pragma once
#include "json.hpp"
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <stdexcept>
#include <string>

namespace competition {
inline void taskKeys(const nlohmann::json &j,std::initializer_list<const char*> allowed,const char *path) {
    if(!j.is_object())throw std::invalid_argument(std::string(path)+" must be an object");
    for(auto it=j.begin();it!=j.end();++it) {
        bool found=false;for(const auto *key:allowed)found|=it.key()==key;
        if(!found)throw std::invalid_argument(std::string("Unknown ")+path+" key: "+it.key());
    }
}
struct AlignmentSettings {
    int acquireServoDelta=150,retainServoDelta=250,straightServoDelta=250,minLaneWidthPx=70;
    int completionServoDelta=30,handoverGraceMs=100,turnSeenDelta=150,turnConfirmFrames=3;
    static AlignmentSettings read(const nlohmann::json &j) {
        taskKeys(j,{"acquire_servo_delta","retain_servo_delta","straight_servo_delta","min_lane_width_px",
            "completion_servo_delta","handover_grace_ms","turn_seen_delta","turn_confirm_frames"},"competition.alignment");
        AlignmentSettings s;
        s.acquireServoDelta=j.value("acquire_servo_delta",150);s.retainServoDelta=j.value("retain_servo_delta",250);
        s.straightServoDelta=j.value("straight_servo_delta",250);s.minLaneWidthPx=j.value("min_lane_width_px",70);
        s.completionServoDelta=j.value("completion_servo_delta",30);s.handoverGraceMs=j.value("handover_grace_ms",100);
        s.turnSeenDelta=j.value("turn_seen_delta",150);s.turnConfirmFrames=j.value("turn_confirm_frames",3);
        if(s.acquireServoDelta<10 || s.retainServoDelta<s.acquireServoDelta || s.retainServoDelta>860 ||
           s.straightServoDelta<10 || s.straightServoDelta>860 || s.minLaneWidthPx<30 || s.minLaneWidthPx>250 ||
           s.completionServoDelta<1 || s.completionServoDelta>s.acquireServoDelta || s.handoverGraceMs<0 ||
           s.handoverGraceMs>1000 || s.turnSeenDelta<10 || s.turnSeenDelta>700 ||
           s.turnConfirmFrames<2 || s.turnConfirmFrames>20)
            throw std::invalid_argument("Invalid competition.alignment settings");
        return s;
    }
    nlohmann::json toJson() const { return {{"acquire_servo_delta",acquireServoDelta},{"retain_servo_delta",retainServoDelta},
        {"straight_servo_delta",straightServoDelta},{"min_lane_width_px",minLaneWidthPx},
        {"completion_servo_delta",completionServoDelta},{"handover_grace_ms",handoverGraceMs},
        {"turn_seen_delta",turnSeenDelta},{"turn_confirm_frames",turnConfirmFrames}}; }
};
struct ParkingDistanceSettings {
    bool enabled=false;
    double alignM=0,bayTurnM=0,bayStraightM=0,reverseStraightM=0,reverseTurnM=0,exitTurnM=0;
    double directionToleranceM=.01,arrivalToleranceM=.005;
    float settleSpeedMps=.03f;
    int feedbackTimeoutMs=150,phaseTimeoutMs=6000;
    static ParkingDistanceSettings read(const nlohmann::json &j) {
        taskKeys(j,{"enabled","align_m","bay_turn_m","bay_straight_m","reverse_straight_m","reverse_turn_m",
            "exit_turn_m","direction_tolerance_m","arrival_tolerance_m","settle_speed_mps","feedback_timeout_ms","phase_timeout_ms"},
            "competition.parking.distance_control");
        ParkingDistanceSettings s;s.enabled=j.value("enabled",false);
        s.alignM=j.value("align_m",0.0);s.bayTurnM=j.value("bay_turn_m",0.0);s.bayStraightM=j.value("bay_straight_m",0.0);
        s.reverseStraightM=j.value("reverse_straight_m",0.0);s.reverseTurnM=j.value("reverse_turn_m",0.0);s.exitTurnM=j.value("exit_turn_m",0.0);
        s.directionToleranceM=j.value("direction_tolerance_m",.01);s.arrivalToleranceM=j.value("arrival_tolerance_m",.005);
        s.settleSpeedMps=j.value("settle_speed_mps",.03f);s.feedbackTimeoutMs=j.value("feedback_timeout_ms",150);
        s.phaseTimeoutMs=j.value("phase_timeout_ms",6000);
        for(double value:{s.alignM,s.bayTurnM,s.bayStraightM,s.reverseStraightM,s.reverseTurnM,s.exitTurnM})
            if(!std::isfinite(value) || value<0 || value>3 || (s.enabled && value<.01))
                throw std::invalid_argument("Parking distance control needs measured distances in [0.01,3] m");
        if(!std::isfinite(s.directionToleranceM) || s.directionToleranceM<0 || s.directionToleranceM>.1 ||
           !std::isfinite(s.arrivalToleranceM) || s.arrivalToleranceM<0 || s.arrivalToleranceM>.05 ||
           !std::isfinite(s.settleSpeedMps) || s.settleSpeedMps<=0 || s.settleSpeedMps>.2 ||
           s.feedbackTimeoutMs<50 || s.feedbackTimeoutMs>500 || s.phaseTimeoutMs<500 || s.phaseTimeoutMs>15000)
            throw std::invalid_argument("Invalid parking feedback bounds");
        if(s.enabled && s.arrivalToleranceM>=std::min({s.alignM,s.bayTurnM,s.bayStraightM,s.reverseStraightM,s.reverseTurnM,s.exitTurnM}))
            throw std::invalid_argument("Parking arrival tolerance must be smaller than every target distance");
        return s;
    }
    nlohmann::json toJson() const { return {{"enabled",enabled},{"align_m",alignM},{"bay_turn_m",bayTurnM},
        {"bay_straight_m",bayStraightM},{"reverse_straight_m",reverseStraightM},{"reverse_turn_m",reverseTurnM},
        {"exit_turn_m",exitTurnM},{"direction_tolerance_m",directionToleranceM},{"arrival_tolerance_m",arrivalToleranceM},
        {"settle_speed_mps",settleSpeedMps},{"feedback_timeout_ms",feedbackTimeoutMs},{"phase_timeout_ms",phaseTimeoutMs}}; }
};
}
