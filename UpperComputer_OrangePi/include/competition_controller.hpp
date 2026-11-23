#pragma once
#include "competition_labels.hpp"
#include "competition_gate.hpp"
#include "competition_task_settings.hpp"
#include "json.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace competition {
// Times are milliseconds, speeds are signed algorithm PWM percent. These are
// calibration starting values, not encoder distances or measured m/s.
struct Settings {
    bool enabled = false;
    GateSettings gate;
    AlignmentSettings alignment;
    ParkingDistanceSettings distanceControl;
    std::string crosswalkLayout="single_start_finish";
    double minLapDistanceM=0;
    float branchSteeringGain=1;
    int branchMaxServoOffset=860;
    int confirm = 3, detectionTimeoutMs = 1000, startupTimeoutMs = 5000;
    int laps = 2, signNearY = 115, crossNearY = 190, crossRearmMs = 5000;
    float score = .25f, slowPwm = 8, obstaclePwm = 8;
    int obstacleTriggerY=110,curveSlowHoldMs=300;
    float obstacleSteeringGain=4;
    bool curvePreviewEnabled = true;
    float curvePreviewMetres = .85f, curvePreviewWeight = .8f, curvePreviewMaxLead = 12, curvePwm = 13;
    int turnMs = 900, turnPwm = 350, constructionSide = 1;
    int entrySide = 1, baySide = -1, exitSide = 1;
    float parkingPwm = 8;
    float reverseParkingPwm = 8;
    float entryPwm = 8;
    int entryApproachSignY = 115, entryBranchY = 100, entryGeometryConfirmFrames = 3;
    int entryTurnMs = 850, seekBayMinMs = 600, seekBayMaxMs = 12000;
    int entryTimeoutMs = 3000, entryHandoverMs = 350, entryConfirmFrames = 5;
    int entrySlewPerSecond = 1600;
    float entrySteeringGain = 1.0f; // Entry direction only; ordinary tracking and corrective turns retain their gain.
    int alignMs = 300, bayTurnMs = 850, bayStraightMs = 700, holdMs = 2000;
    int exitMinMs = 1000, exitMaxMs = 12000, exitTurnMs = 850;
    int parkingTurnPwm = 500, entryTurnPwm = 500, parkingCooldownMs = 8000;
    int vehicleHalfWidthPx = 22, obstacleMarginPx = 12;
    bool calibrated = false; // Recorded in reports; only real-car measurement can establish this.

    static Settings read(const nlohmann::json &j) {
        Settings s;
        s.gate=GateSettings::read(j.value("gate",nlohmann::json::object()));
        s.alignment=AlignmentSettings::read(j.value("alignment",nlohmann::json::object()));
        const auto course=j.value("course",nlohmann::json::object());
        taskKeys(course,{"crosswalk_layout","min_lap_distance_m"},"competition.course");
        s.crosswalkLayout=course.value("crosswalk_layout",std::string("single_start_finish"));
        s.minLapDistanceM=course.value("min_lap_distance_m",0.0);
        if(s.crosswalkLayout!="single_start_finish" || !std::isfinite(s.minLapDistanceM) || s.minLapDistanceM<0 || s.minLapDistanceM>100)
            throw std::invalid_argument("Only single_start_finish layout is supported; min_lap_distance_m must be 0..100");
        const auto branch=j.value("branch",nlohmann::json::object());
        taskKeys(branch,{"steering_gain","max_servo_offset"},"competition.branch");
        s.branchSteeringGain=branch.value("steering_gain",1.0f);
        s.branchMaxServoOffset=branch.value("max_servo_offset",860);
        if(!std::isfinite(s.branchSteeringGain) || s.branchSteeringGain<=0 || s.branchSteeringGain>3 ||
            s.branchMaxServoOffset<1 || s.branchMaxServoOffset>860)
            throw std::invalid_argument("Invalid competition.branch steering settings");
        s.distanceControl=ParkingDistanceSettings::read(j.value("parking",nlohmann::json::object()).value("distance_control",nlohmann::json::object()));
        s.enabled = j.value("enabled", false);
        if (!s.enabled) return s;
        s.confirm = j.value("confirm_detections", 3);
        s.detectionTimeoutMs = j.value("detection_timeout_ms", 1000);
        s.startupTimeoutMs = j.value("startup_timeout_ms", 5000);
        s.laps = j.value("laps", 2);
        s.score = j.value("confidence", .25f);
        s.slowPwm = j.value("speed_limit_pwm_percent", 8.0f);
        s.obstaclePwm = j.value("obstacle_pwm_percent", 8.0f);
        s.obstacleTriggerY=j.value("obstacle_trigger_y",110);
        s.obstacleSteeringGain=j.value("obstacle_steering_gain",4.0f);
        const auto curve=j.value("curve_preview",nlohmann::json::object());
        s.curvePreviewEnabled=curve.value("enabled",true);
        s.curvePreviewMetres=curve.value("lookahead_m",.85f);
        s.curvePreviewWeight=curve.value("weight",.8f);
        s.curvePreviewMaxLead=curve.value("max_lead_deg",12.0f);
        s.curvePwm=curve.value("pwm_percent",13.0f);
        s.curveSlowHoldMs=curve.value("slow_hold_ms",300);
        s.signNearY = j.value("sign_trigger_y", 115);
        s.crossNearY = j.value("crosswalk_pass_y", 190);
        s.crossRearmMs = j.value("crosswalk_rearm_ms", 5000);
        s.turnMs = j.value("branch_turn_ms", 900);
        s.turnPwm = j.value("branch_servo_offset", 350);
        auto side = [](const nlohmann::json &v, const char *key, const char *fallback) {
            const auto value = v.value(key, std::string(fallback));
            if (value != "left" && value != "right") throw std::invalid_argument(std::string(key) + " must be left/right");
            return value == "left" ? 1 : -1; // Legacy servo: larger is left.
        };
        s.constructionSide = side(j, "construction_side", "left");
        const auto p = j.value("parking", nlohmann::json::object());
        s.entrySide = side(p, "entrance_side", "left");
        s.baySide = side(p, "bay_side", "right");
        s.exitSide = side(p, "exit_side", "left");
        s.parkingPwm = p.value("pwm_percent", 8.0f);
        s.reverseParkingPwm = p.value("reverse_pwm_percent", s.parkingPwm);
        s.entryPwm = p.value("entrance_pwm_percent", s.parkingPwm);
        s.entryApproachSignY = p.value("entrance_approach_sign_y", s.signNearY);
        s.entryBranchY = p.value("entrance_branch_trigger_y", 100);
        s.entryGeometryConfirmFrames = p.value("entrance_geometry_confirm_frames", 3);
        s.entryTurnMs = p.value("entrance_turn_ms", 850);
        s.entryTimeoutMs = p.value("entrance_timeout_ms", std::max(3000, s.entryTurnMs + 1500));
        s.entryHandoverMs = p.value("entrance_handover_ms", 350);
        s.entryConfirmFrames = p.value("entrance_confirm_frames", 5);
        s.entrySlewPerSecond = p.value("entrance_servo_slew_per_second", 1600);
        s.entrySteeringGain = p.value("entrance_steering_gain", 1.0f);
        s.seekBayMinMs = p.value("seek_bay_min_ms", 600);
        s.seekBayMaxMs = p.value("seek_bay_timeout_ms", 12000);
        s.alignMs = p.value("align_ms", 300);
        s.bayTurnMs = p.value("bay_turn_ms", 850);
        s.bayStraightMs = p.value("bay_straight_ms", 700);
        s.holdMs = p.value("hold_ms", 2000);
        s.exitMinMs = p.value("exit_min_ms", 1000);
        s.exitMaxMs = p.value("exit_timeout_ms", 12000);
        s.exitTurnMs = p.value("exit_turn_ms", 850);
        s.parkingTurnPwm = p.value("servo_offset", 500);
        s.entryTurnPwm = p.value("entrance_servo_offset", s.parkingTurnPwm);
        s.parkingCooldownMs = p.value("rearm_ms", 8000);
        s.calibrated = p.value("calibrated", false);
        s.vehicleHalfWidthPx = j.value("vehicle_half_width_px", 22);
        s.obstacleMarginPx = j.value("obstacle_margin_px", 12);
        if (s.confirm < 2 || s.confirm > 10 || s.laps < 2 || s.laps > 3 ||
            s.detectionTimeoutMs < 100 || s.detectionTimeoutMs > 2000 ||
            s.startupTimeoutMs < s.detectionTimeoutMs || s.startupTimeoutMs > 15000 ||
            !std::isfinite(s.score) || s.score <= 0 || s.score >= 1)
            throw std::invalid_argument("Invalid competition detection/lap settings");
        if(!std::isfinite(s.curvePreviewMetres) || s.curvePreviewMetres<.4f || s.curvePreviewMetres>1.2f ||
           !std::isfinite(s.curvePreviewWeight) || s.curvePreviewWeight<0 || s.curvePreviewWeight>1 ||
           !std::isfinite(s.curvePreviewMaxLead) || s.curvePreviewMaxLead<0 || s.curvePreviewMaxLead>20 ||
           s.curveSlowHoldMs<0 || s.curveSlowHoldMs>2000 || s.obstacleTriggerY<40 || s.obstacleTriggerY>239 ||
           !std::isfinite(s.obstacleSteeringGain) || s.obstacleSteeringGain<=0 || s.obstacleSteeringGain>10)
            throw std::invalid_argument("Invalid cruise curve preview");
        for (float value : {s.slowPwm, s.obstaclePwm, s.parkingPwm, s.reverseParkingPwm, s.entryPwm, s.curvePwm})
            if (!std::isfinite(value) || value <= 0 || value > 20)
                throw std::invalid_argument("Competition maneuver PWM must be in (0,20]");
        for (int value : {s.turnMs, s.entryTurnMs, s.seekBayMinMs, s.alignMs, s.bayTurnMs,
                          s.bayStraightMs, s.holdMs, s.exitMinMs, s.exitTurnMs})
            if (value < 100 || value > 10000) throw std::invalid_argument("Maneuver time must be 100..10000 ms");
        if (s.entryTimeoutMs <= s.entryTurnMs + s.entryHandoverMs || s.entryTimeoutMs > 15000 ||
            s.entryHandoverMs < 100 || s.entryHandoverMs > 1500 ||
            s.entryConfirmFrames < 3 || s.entryConfirmFrames > 20 ||
            s.entrySlewPerSecond < 300 || s.entrySlewPerSecond > 6000 ||
            s.entryApproachSignY < 40 || s.entryApproachSignY > s.signNearY ||
            s.entryBranchY < 40 || s.entryBranchY > 200 ||
            s.entryGeometryConfirmFrames < 3 || s.entryGeometryConfirmFrames > 10 ||
            !std::isfinite(s.entrySteeringGain) || s.entrySteeringGain <= 0 || s.entrySteeringGain > 3 ||
            s.seekBayMaxMs <= s.seekBayMinMs || s.seekBayMaxMs > 30000 ||
            s.exitMaxMs <= s.exitMinMs || s.exitMaxMs > 30000 ||
            s.holdMs < 1000 || s.parkingCooldownMs < 1000 || s.parkingCooldownMs > 60000 ||
            s.turnPwm <= 0 || s.turnPwm > 700 || s.parkingTurnPwm <= 0 || s.parkingTurnPwm > 700 ||
            s.entryTurnPwm <= 0 || s.entryTurnPwm > 860 ||
            s.signNearY < 40 || s.signNearY > 220 || s.crossNearY < 120 || s.crossNearY > 239 ||
            s.crossRearmMs < 1000 || s.crossRearmMs > 60000 ||
            s.vehicleHalfWidthPx < 5 || s.vehicleHalfWidthPx > 70 ||
            s.obstacleMarginPx < 0 || s.obstacleMarginPx > 60)
            throw std::invalid_argument("Invalid parking/geometry settings");
        return s;
    }
    nlohmann::json toJson() const {
        return {{"enabled",enabled},{"gate",gate.toJson()},{"alignment",alignment.toJson()},
            {"course",{{"crosswalk_layout",crosswalkLayout},{"min_lap_distance_m",minLapDistanceM}}},
            {"branch",{{"steering_gain",branchSteeringGain},{"max_servo_offset",branchMaxServoOffset}}},
            {"confirm_detections",confirm},{"detection_timeout_ms",detectionTimeoutMs},{"startup_timeout_ms",startupTimeoutMs},
            {"laps",laps},{"confidence",score},{"speed_limit_pwm_percent",slowPwm},{"obstacle_pwm_percent",obstaclePwm},
            {"obstacle_trigger_y",obstacleTriggerY},{"obstacle_steering_gain",obstacleSteeringGain},
            {"curve_preview",{{"enabled",curvePreviewEnabled},{"lookahead_m",curvePreviewMetres},{"weight",curvePreviewWeight},
                {"max_lead_deg",curvePreviewMaxLead},{"pwm_percent",curvePwm},{"slow_hold_ms",curveSlowHoldMs}}},
            {"sign_trigger_y",signNearY},{"crosswalk_pass_y",crossNearY},{"crosswalk_rearm_ms",crossRearmMs},
            {"branch_turn_ms",turnMs},{"construction_side",constructionSide>0?"left":"right"},
            {"vehicle_half_width_px",vehicleHalfWidthPx},{"obstacle_margin_px",obstacleMarginPx},
            {"parking",{{"entrance_side",entrySide>0?"left":"right"},{"bay_side",baySide>0?"left":"right"},
                {"exit_side",exitSide>0?"left":"right"},{"pwm_percent",parkingPwm},{"reverse_pwm_percent",reverseParkingPwm},
                {"entrance_pwm_percent",entryPwm},{"entrance_approach_sign_y",entryApproachSignY},{"entrance_branch_trigger_y",entryBranchY},
                {"entrance_geometry_confirm_frames",entryGeometryConfirmFrames},{"entrance_turn_ms",entryTurnMs},
                {"entrance_timeout_ms",entryTimeoutMs},{"entrance_handover_ms",entryHandoverMs},{"entrance_confirm_frames",entryConfirmFrames},
                {"entrance_servo_slew_per_second",entrySlewPerSecond},{"entrance_steering_gain",entrySteeringGain},
                {"seek_bay_min_ms",seekBayMinMs},{"seek_bay_timeout_ms",seekBayMaxMs},{"align_ms",alignMs},{"bay_turn_ms",bayTurnMs},
                {"bay_straight_ms",bayStraightMs},{"hold_ms",holdMs},{"exit_min_ms",exitMinMs},{"exit_timeout_ms",exitMaxMs},
                {"exit_turn_ms",exitTurnMs},{"servo_offset",parkingTurnPwm},{"entrance_servo_offset",entryTurnPwm},
                {"rearm_ms",parkingCooldownMs},{"calibrated",calibrated},{"distance_control",distanceControl.toJson()}}}};
    }
};

struct EntryPathObservation {
    bool valid = false, aligned = false;
    int servo = 3840;
    bool singleCorridor = false; // No lateral exit: usable only after a turn has actually been observed.
    bool branchVisible = false;
    int branchExitY = -1;
    bool corridorCandidate = false, acquiredCorridor = false;
};
struct Observation {
    int64_t nowMs = 0, detectionAgeMs = 0;
    uint64_t detectionSequence = 0;
    std::vector<PredictResult> detections;
    bool trackValid = false, roadVisible = false, bayVisible = false, exitVisible = false;
    float trackSpeed = 0;
    int trackServo = 3840;
    bool motionValid = false;
    int64_t motionAgeMs = -1;
    double distanceM = 0;
    float measuredSpeedMps = 0;
    int laneLeft = -1, laneRight = -1;
    bool curvePreviewValid = false, curveApproach = false, curveBoundaryConflict = false;
    float curvePreviewAngle = 0, curveLeadAngle = 0;
    int curvePreviewServo = 3840;
    EntryPathObservation entryPath;
    EntryPathObservation straightPath, branchPath;
    bool junctionVisible = false;
    int branchPathSide = 0;
};
struct Decision {
    bool valid = true, finished = false;
    float speed = 0;
    int servo = 3840;
    std::string state, error;
};

class Controller {
public:
    enum class State { Cruise, EntryTurn, EntryHandover, SeekBay, AlignBay, BayTurn, BayStraight,
                       ParkHold, ReverseStraight, ReverseTurn, ExitLot, ExitTurn,
                       BranchTurn, SignalHold, Finished, Fault };
    explicit Controller(Settings settings) : s(settings) {}
    const char *stateName() const {
        switch (state) {
        case State::Cruise: return "cruise";
        case State::EntryTurn: return "parking_enter";
        case State::EntryHandover: return "parking_entry_handover";
        case State::SeekBay: return "parking_seek_bay";
        case State::AlignBay: return "parking_align";
        case State::BayTurn: return "parking_turn_in";
        case State::BayStraight: return "parking_drive_in";
        case State::ParkHold: return "parking_hold";
        case State::ReverseStraight: return "parking_reverse_straight";
        case State::ReverseTurn: return "parking_reverse_turn";
        case State::ExitLot: return "parking_leave_aisle";
        case State::ExitTurn: return "parking_exit";
        case State::BranchTurn: return "branch_turn";
        case State::SignalHold: return "signal_stop";
        case State::Finished: return "finished";
        case State::Fault: return "fault";
        }
        return "fault";
    }
    int completedParking() const { return parkingCount; }
    int completedLaps() const { return lapCount; }
    const char *parkingControlMode() const { return s.distanceControl.enabled?"distance_feedback":"timed_calibration"; }
    bool limited() const { return speedLimited; }
    bool stopPending() const { return pendingStop; }
    int parkingConfirmations() const { return counts[ParkingSign]; }
    bool parkingReady() const { return parkingArmed; }
    bool enteringParking() const { return state == State::EntryTurn || state == State::EntryHandover; }
    int entryAlignmentFrames() const { return entryAlignedFrames; }
    const char *entryTriggerName() const { return entryTrigger.c_str(); }
    int entryGeometryFrames() const { return geometryFrames; }
    bool branchTurnCommitted() const { return (enteringParking() || state==State::BranchTurn) && entryTurnSeen; }
    bool followingEntryCorridor() const { return branchTurnCommitted() && entryCorridorAcquired; }
    int entryCorridorConfirmationFrames() const { return entryCorridorFrames; }
    int requestedRouteSide(const Observation &o) const {
        if(state==State::BranchTurn) return branchSide;
        if(enteringParking()) return s.entrySide;
        bool parking=false,left=false,right=false,construction=false;
        for(const auto &d:o.detections) {
            if(!usable(d)) continue;
            const bool geometryApproach=d.type==ParkingSign && d.y+d.height>=s.entryApproachSignY &&
                geometryCandidate(o) && geometryFrames+1>=s.entryGeometryConfirmFrames;
            if(d.y+d.height<s.signNearY && !geometryApproach) continue;
            bool overridden=false;
            if(d.type==ParkingSign || d.type==ConstructionSign) for(const auto &green:o.detections) {
                if(!usable(green) || green.type!=StraightSign || green.score<d.score)continue;
                const double overlap=double(std::max(0,std::min(d.x+d.width,green.x+green.width)-std::max(d.x,green.x)))*
                    std::max(0,std::min(d.y+d.height,green.y+green.height)-std::max(d.y,green.y));
                const double area=double(d.width)*d.height+double(green.width)*green.height-overlap;
                if(area>0 && overlap/area>=.3)overridden=true;
            }
            if(overridden)continue;
            parking|=d.type==ParkingSign;
            left|=d.type==KeepLeftSign; right|=d.type==KeepRightSign;
            construction|=d.type==ConstructionSign;
        }
        const int needed=s.confirm-int(o.detectionSequence!=lastSequence);
        if(parkingArmed && parking && counts[ParkingSign]>=needed)return s.entrySide;
        if(left && counts[KeepLeftSign]>=needed)return 1;
        if(right && counts[KeepRightSign]>=needed)return -1;
        if(construction && counts[ConstructionSign]>=needed)return s.constructionSide;
        return s.entrySide;
    }
    Decision update(const Observation &o) {
        if (startedMs < 0) startedMs = o.nowMs;
        const int64_t frameStep = lastMs < 0 ? 0 : o.nowMs - lastMs;
        if (frameStep < 0) fault("non-monotonic control clock");
        lastMs = o.nowMs;
        if (state == State::Fault || state == State::Finished) return output(o);
        if (!o.detectionSequence) {
            if (o.nowMs - startedMs > s.startupTimeoutMs) fault("YOLO startup timeout");
            auto d = output(o); d.speed = 0; d.servo = 3840; return d;
        }
        if (o.detectionAgeMs < 0 || o.detectionAgeMs > s.detectionTimeoutMs) {
            fault("stale YOLO result"); return output(o);
        }
        const bool motionFresh=o.motionValid && o.motionAgeMs>=0 &&
            o.motionAgeMs<=s.distanceControl.feedbackTimeoutMs && std::isfinite(o.distanceM) &&
            std::isfinite(o.measuredSpeedMps);
        if(motionFresh)currentDistanceM=o.distanceM;
        if(s.minLapDistanceM>0 && !motionFresh) {
            fault("lap distance requires fresh calibrated odometry");return output(o);
        }
        geometryFrames=state==State::Cruise && geometryCandidate(o)
            ? std::min(geometryFrames+1,s.entryGeometryConfirmFrames):0;
        const auto avoidance=obstacleTarget(o);
        const bool crossingMotionSuspended=state==State::Cruise &&
            (avoidance.blocked || output(o).speed<=0);
        bool crossed = false;
        if (o.detectionSequence != lastSequence) {
            lastSequence = o.detectionSequence;
            std::array<bool, 14> seen{};
            std::array<int, 14> bottoms{};
            for (const auto &d : o.detections) {
                if (!usable(d)) continue;
                // Confirm a P board during approach, then require a current
                // near board at the entry transition below. Waiting until it
                // is near to start all three confirmations misses boards that
                // leave the side of the image at the junction. A red signal
                // also needs approach confirmation: its action is gated by
                // crossing the zebra, not by the board's final image position.
                // Green remains near-only so another distant board cannot
                // release a latched red signal at the current crossing.
                if (d.type <= KeepRightSign && d.type != ParkingSign && d.type != StopSign &&
                    d.y + d.height < s.signNearY) continue;
                if (d.type == ParkingSign || d.type == ConstructionSign) {
                    bool greenOverrides = false;
                    for (const auto &green : o.detections) {
                        if (!usable(green) || green.type != StraightSign || green.score < d.score) continue;
                        const int width = std::max(0, std::min(d.x+d.width,green.x+green.width)-std::max(d.x,green.x));
                        const int height = std::max(0, std::min(d.y+d.height,green.y+green.height)-std::max(d.y,green.y));
                        const double intersection = double(width)*height;
                        const double area = double(d.width)*d.height + double(green.width)*green.height - intersection;
                        if (area > 0 && intersection / area >= .3) greenOverrides = true;
                    }
                    if (greenOverrides) continue;
                }
                seen[d.type] = true;
                bottoms[d.type] = std::max(bottoms[d.type], d.y + d.height);
            }
            for (int cls = 0; cls < 14; ++cls) counts[cls] = seen[cls] ? std::min(counts[cls] + 1, s.confirm) : 0;
            parkingSignBottom=seen[ParkingSign]?bottoms[ParkingSign]:0;
            absentParking = seen[ParkingSign] ? 0 : std::min(absentParking + 1, s.confirm);
            if (state == State::Cruise && !parkingArmed && absentParking >= s.confirm &&
                o.nowMs - parkingFinishedMs >= s.parkingCooldownMs)
                parkingArmed = true;
            if (counts[SpeedLimitSign] >= s.confirm) speedLimited = true;
            if (counts[SpeedLimitEndSign] >= s.confirm) speedLimited = false;
            if (counts[StopSign] >= s.confirm) pendingStop = true;
            if (counts[StraightSign] >= s.confirm) pendingStop = false;
            // Ignore parking-lot paint and detections while maneuvering. Only
            // crossings on the main road can count as start/finish or signal lines.
            if (state == State::Cruise || state == State::SignalHold) {
                if(state==State::SignalHold) {
                    // Detector flicker at a stationary crossing is not a lap.
                    // After green, first observe departure, then re-arm normally.
                    zebraNear=false;missingZebra=0;zebraDepartureRequired=true;lastCrossMs=o.nowMs;
                } else if(crossingMotionSuspended) {
                    // A blocked/invalid/zero-demand cruise cannot pass a line.
                    // Preserve an initial approach so clearing an obstacle near
                    // the first line does not silently discard the race start.
                    if(!startCrossed && !zebraDepartureRequired && seen[Crosswalk] &&
                       bottoms[Crosswalk]>=s.crossNearY)zebraNear=true;
                    missingZebra=0;
                } else if(zebraDepartureRequired) {
                    missingZebra=seen[Crosswalk]?0:missingZebra+1;
                    if(missingZebra>=s.confirm) {
                        zebraDepartureRequired=false;missingZebra=0;lastCrossMs=o.nowMs;
                    }
                } else {
                    if (seen[Crosswalk] && bottoms[Crosswalk] >= s.crossNearY &&
                        o.nowMs - lastCrossMs >= s.crossRearmMs) zebraNear = true;
                    missingZebra = seen[Crosswalk] ? 0 : missingZebra + 1;
                    if (zebraNear && missingZebra >= s.confirm) {
                        crossed = true; zebraNear = false; missingZebra = 0; lastCrossMs = o.nowMs;
                        // The user-confirmed layout has ONE start/finish zebra.
                        // Measured travel additionally rejects short repeated views.
                        const bool lapTravelReady=!startCrossed || s.minLapDistanceM==0 ||
                            currentDistanceM-lastLapDistanceM>=s.minLapDistanceM;
                        if (!startCrossed) { startCrossed = true;lastLapDistanceM=currentDistanceM; }
                        else if(lapTravelReady) { ++lapCount;lastLapDistanceM=currentDistanceM; }
                        if (lapCount >= s.laps) enter(State::Finished, o.nowMs);
                        else if (pendingStop) enter(State::SignalHold, o.nowMs);
                    }
                }
                if (state == State::SignalHold && counts[StraightSign] >= s.confirm)
                    enter(State::Cruise, o.nowMs);
                if (state == State::Cruise && !crossed) {
                    if (parkingTriggerReady(o)) {
                        beginParking(o);
                    } else if (o.nowMs - lastBranchMs >= s.parkingCooldownMs &&
                        ((counts[KeepLeftSign] >= s.confirm && bottoms[KeepLeftSign] >= s.signNearY) ||
                         (counts[KeepRightSign] >= s.confirm && bottoms[KeepRightSign] >= s.signNearY) ||
                         (counts[ConstructionSign] >= s.confirm && bottoms[ConstructionSign] >= s.signNearY))) {
                        branchSide = counts[KeepLeftSign] >= s.confirm ? 1 :
                                     counts[KeepRightSign] >= s.confirm ? -1 : s.constructionSide;
                        enter(State::BranchTurn, o.nowMs);
                        lastBranchMs = o.nowMs;
                        entryStartedMs=o.nowMs; entryAlignedFrames=entryTurnFrames=0; entryTurnSeen=false;
                        entryCorridorFrames=0; entryCorridorAcquired=false;
                        entryServo=branchSide>0?std::clamp(o.trackServo,3840,4700):std::clamp(o.trackServo,3000,3840);
                    }
                }
            }
        }
        // Once independent inference batches have confirmed the P board,
        // evaluate CURRENT branch position every camera frame. Reusing a batch
        // must not add sign confirmations or delay geometry by another inference.
        if(state==State::Cruise && !crossed && parkingTriggerReady(o)) beginParking(o);
        if(s.distanceControl.enabled && parkingActive() && !motionFresh) {
            fault("parking requires fresh calibrated odometry");return output(o);
        }
        // Update physical rest even when an obstacle will pause the phase below.
        // The hold requires one uninterrupted measured stationary interval.
        if(s.distanceControl.enabled && state==State::ParkHold) {
            if(std::abs(o.measuredSpeedMps)<=s.distanceControl.settleSpeedMps) {
                if(stationarySinceMs<0)stationarySinceMs=o.nowMs;
            } else stationarySinceMs=-1;
        }
        if(state==State::Cruise && !o.junctionVisible && s.curvePreviewEnabled && o.curveApproach)
            curveSlowUntilMs=o.nowMs+s.curveSlowHoldMs;
        // People/cones have priority over every moving phase. Wait if a passage
        // cannot be formed inside the visible lane. Pause maneuver timers too.
        if (avoidance.blocked) {
            phaseMs += std::max<int64_t>(0, frameStep);
            if (enteringParking() || state==State::BranchTurn) { entryStartedMs += std::max<int64_t>(0, frameStep); entryAlignedFrames = 0; entryServo = 3840; }
            auto d = output(o); d.speed = 0; d.servo = 3840;
            d.state += ":obstacle_wait"; return d;
        }
        if (avoidance.present && state != State::Cruise && state != State::SeekBay &&
            state != State::ExitLot && state != State::ParkHold && state != State::SignalHold &&
            state != State::Finished && state != State::Fault) {
            phaseMs += std::max<int64_t>(0, frameStep);
            if (enteringParking() || state==State::BranchTurn) { entryStartedMs += std::max<int64_t>(0, frameStep); entryAlignedFrames = 0; entryServo = 3840; }
            auto d = output(o); d.speed = 0; d.servo = 3840;
            d.state += ":obstacle_wait"; return d;
        }
        const auto elapsed = o.nowMs - phaseMs;
        if(branchTurnCommitted()) {
            const auto &selected=state==State::BranchTurn?o.branchPath:o.entryPath;
            entryCorridorFrames=selected.corridorCandidate?std::min(entryCorridorFrames+1,3):0;
            if(selected.acquiredCorridor && entryCorridorFrames>=3)entryCorridorAcquired=true;
        }
        switch (state) {
        case State::EntryTurn: case State::EntryHandover: {
            if (!o.roadVisible || !o.entryPath.valid) { fault("parking entry path unavailable"); break; }
            if(o.entryPath.singleCorridor && !entryTurnSeen) { fault("requested parking branch not visible"); break; }
            // The alignment deadline ends when stable alignment is confirmed.
            // A handover starting near that deadline still needs its own full
            // blend interval; sharing the old deadline stopped an aligned car.
            if (state==State::EntryTurn && o.nowMs-entryStartedMs>=s.entryTimeoutMs) {
                fault("parking entry alignment timeout"); break;
            }
            if (!entryTurnSeen) {
                entryTurnFrames = s.entrySide * (o.entryPath.servo - 3840) >= s.alignment.turnSeenDelta ? entryTurnFrames + 1 : 0;
                entryTurnSeen = entryTurnFrames >= s.alignment.turnConfirmFrames;
            }
            // Acquisition and retention have different thresholds. Once five
            // aligned frames establish the aisle, small path/PD disagreement
            // during blending must not restart the already finished deadline.
            const int agreement = state==State::EntryHandover ? s.alignment.retainServoDelta : s.alignment.acquireServoDelta;
            const bool aligned = entryTurnSeen && o.trackValid && o.entryPath.aligned &&
                o.laneLeft >= 0 && o.laneRight - o.laneLeft >= s.alignment.minLaneWidthPx &&
                std::abs(o.trackServo - 3840) <= s.alignment.straightServoDelta &&
                std::abs(o.trackServo - o.entryPath.servo) <= agreement;
            if (state == State::EntryHandover && !aligned) {
                if(o.nowMs-entryStartedMs>=s.entryTimeoutMs) {
                    fault("parking entry alignment timeout"); break;
                }
                enter(State::EntryTurn, o.nowMs);
                entryAlignedFrames = 0;
            }
            if (state == State::EntryTurn) {
                entryAlignedFrames = aligned && o.nowMs - entryStartedMs >= s.entryTurnMs
                    ? entryAlignedFrames + 1 : 0;
                if (entryAlignedFrames >= s.entryConfirmFrames) enter(State::EntryHandover, o.nowMs);
            }
            const int offset = std::clamp(o.entryPath.servo,3000,4700) - 3840;
            // Increase only the requested entry direction. Opposite corrections
            // and the neutral point are unchanged, and absolute legacy/TC264
            // limits still apply before the existing slew and handover logic.
            const double gainedOffset = s.entrySide * offset > 0 ? offset * s.entrySteeringGain : offset;
            int target = std::clamp(int(std::lround(3840 + gainedOffset)),
                std::max(3000,3840-s.entryTurnPwm),std::min(4700,3840+s.entryTurnPwm));
            if (state == State::EntryHandover) {
                const double blend = std::clamp(double(o.nowMs - phaseMs) / s.entryHandoverMs, 0.0, 1.0);
                target = int(std::lround((1 - blend) * target + blend * o.trackServo));
            }
            // Bound steering velocity in elapsed time, including the first entry frame.
            const double maxStep = s.entrySlewPerSecond * std::min<int64_t>(frameStep, 100) / 1000.0;
            entryServo += std::clamp(double(target) - entryServo, -maxStep, maxStep);
            if (state == State::EntryHandover && o.nowMs - phaseMs >= s.entryHandoverMs &&
                std::abs(entryServo - o.trackServo) <= s.alignment.completionServoDelta)
                enter(State::SeekBay, o.nowMs);
            else if(state==State::EntryHandover && o.nowMs-phaseMs>=s.entryHandoverMs+s.alignment.handoverGraceMs)
                fault("parking entry handover timeout");
            break;
        }
        case State::SeekBay:
            bayConfirm = o.bayVisible && elapsed >= s.seekBayMinMs ? bayConfirm + 1 : 0;
            if (bayConfirm >= s.confirm) enter(State::AlignBay, o.nowMs);
            else if (elapsed > s.seekBayMaxMs) fault("parking bay not found");
            break;
        case State::AlignBay:
            if(phaseComplete(o,elapsed,s.alignMs,s.distanceControl.alignM,1))enter(State::BayTurn,o.nowMs);
            break;
        case State::BayTurn:
            if(phaseComplete(o,elapsed,s.bayTurnMs,s.distanceControl.bayTurnM,1))enter(State::BayStraight,o.nowMs);
            break;
        case State::BayStraight:
            if(phaseComplete(o,elapsed,s.bayStraightMs,s.distanceControl.bayStraightM,1))enter(State::ParkHold,o.nowMs);
            break;
        case State::ParkHold:
            if(!s.distanceControl.enabled) { if(elapsed>=s.holdMs)enter(State::ReverseStraight,o.nowMs); }
            else {
                if(stationarySinceMs>=0 && o.nowMs-stationarySinceMs>=s.holdMs)
                    enter(State::ReverseStraight,o.nowMs);
                if(state==State::ParkHold && elapsed>s.holdMs+s.distanceControl.phaseTimeoutMs)
                    fault("parking vehicle did not settle");
            }
            break;
        case State::ReverseStraight:
            if(phaseComplete(o,elapsed,s.bayStraightMs,s.distanceControl.reverseStraightM,-1))enter(State::ReverseTurn,o.nowMs);
            break;
        case State::ReverseTurn:
            if(phaseComplete(o,elapsed,s.bayTurnMs,s.distanceControl.reverseTurnM,-1))enter(State::ExitLot,o.nowMs);
            break;
        case State::ExitLot:
            exitConfirm = o.exitVisible && elapsed >= s.exitMinMs ? exitConfirm + 1 : 0;
            if (exitConfirm >= s.confirm) enter(State::ExitTurn, o.nowMs);
            else if (elapsed > s.exitMaxMs) fault("parking exit not found");
            break;
        case State::ExitTurn:
            if(s.distanceControl.enabled) {
                if(phaseComplete(o,elapsed,s.exitTurnMs,s.distanceControl.exitTurnM,1))exitDistanceReached=true;
                const bool aligned=exitDistanceReached && o.roadVisible && o.trackValid &&
                    o.laneLeft>=0 && o.laneRight-o.laneLeft>=s.alignment.minLaneWidthPx &&
                    std::abs(o.trackServo-3840)<=s.alignment.straightServoDelta;
                exitAlignedFrames=aligned?exitAlignedFrames+1:0;
            }
            if (state!=State::Fault && ((!s.distanceControl.enabled && elapsed>=s.exitTurnMs) ||
                (s.distanceControl.enabled && exitAlignedFrames>=s.entryConfirmFrames))) {
                ++parkingCount; parkingFinishedMs = o.nowMs; absentParking = 0;
                enter(State::Cruise, o.nowMs);
            }
            break;
        case State::BranchTurn: {
            if(!o.roadVisible || !o.branchPath.valid || o.branchPathSide!=branchSide ||
               (o.branchPath.singleCorridor && !entryTurnSeen)) { fault("requested branch path unavailable"); break; }
            if(o.nowMs-entryStartedMs>=s.entryTimeoutMs) { fault("branch acquisition timeout"); break; }
            if(!entryTurnSeen) {
                entryTurnFrames=branchSide*(o.branchPath.servo-3840)>=s.alignment.turnSeenDelta?entryTurnFrames+1:0;
                entryTurnSeen=entryTurnFrames>=s.alignment.turnConfirmFrames;
            }
            const bool aligned=entryTurnSeen && o.trackValid && o.branchPath.aligned &&
                o.laneLeft>=0 && o.laneRight-o.laneLeft>=s.alignment.minLaneWidthPx &&
                std::abs(o.trackServo-3840)<=s.alignment.straightServoDelta &&
                std::abs(o.branchPath.servo-o.trackServo)<=s.alignment.acquireServoDelta;
            entryAlignedFrames=aligned && elapsed>=s.turnMs?entryAlignedFrames+1:0;
            const double maxStep=s.entrySlewPerSecond*std::min<int64_t>(frameStep,100)/1000.;
            const int offset=std::clamp(int(std::lround((o.branchPath.servo-3840)*s.branchSteeringGain)),
                -s.branchMaxServoOffset,s.branchMaxServoOffset);
            const int target=std::clamp(3840+offset,3000,4700);
            entryServo+=std::clamp(double(target)-entryServo,-maxStep,maxStep);
            if(entryAlignedFrames>=s.entryConfirmFrames && std::abs(entryServo-o.trackServo)<=s.alignment.completionServoDelta) enter(State::Cruise,o.nowMs);
            break;
        }
        default: break;
        }
        auto d = output(o);
        if (avoidance.present && d.speed > 0) {
            d.speed = std::min(d.speed, s.obstaclePwm);
            if (state == State::Cruise || state == State::SeekBay || state == State::ExitLot)
                d.servo = std::clamp(int(std::lround(d.servo + (160 - avoidance.x) * s.obstacleSteeringGain)), 3000, 4700);
            else { d.speed = 0; d.servo = 3840; }
        }
        return d;
    }
private:
    bool geometryCandidate(const Observation &o) const {
        return o.roadVisible && o.entryPath.valid && !o.entryPath.singleCorridor &&
            o.entryPath.branchVisible && o.entryPath.branchExitY>=s.entryBranchY &&
            s.entrySide*(o.entryPath.servo-3840)>=s.alignment.turnSeenDelta;
    }
    bool parkingActive() const {
        return state==State::EntryTurn || state==State::EntryHandover || state==State::SeekBay ||
            state==State::AlignBay || state==State::BayTurn || state==State::BayStraight || state==State::ParkHold ||
            state==State::ReverseStraight || state==State::ReverseTurn || state==State::ExitLot || state==State::ExitTurn;
    }
    bool phaseComplete(const Observation &o,int64_t elapsed,int timedMs,double metres,int direction) {
        if(!s.distanceControl.enabled)return elapsed>=timedMs;
        if(elapsed>s.distanceControl.phaseTimeoutMs) {fault("parking distance phase timeout");return false;}
        const double progress=direction*(o.distanceM-phaseDistanceM);
        if(progress < -s.distanceControl.directionToleranceM) {fault("parking movement in wrong direction");return false;}
        return progress+s.distanceControl.arrivalToleranceM>=metres;
    }
    bool parkingTriggerReady(const Observation &o) const {
        return parkingArmed && counts[ParkingSign]>=s.confirm &&
            (parkingSignBottom>=s.signNearY ||
             (parkingSignBottom>=s.entryApproachSignY && geometryCandidate(o) &&
              geometryFrames>=s.entryGeometryConfirmFrames));
    }
    void beginParking(const Observation &o) {
        parkingArmed=false;
        entryTrigger=parkingSignBottom>=s.signNearY?"near_sign":"confirmed_sign_and_branch";
        // Entry-gate waiting remains bypassed as requested on 2026-10-18.
        enter(State::EntryTurn,o.nowMs); entryStartedMs=o.nowMs;
        entryServo=s.entrySide>0?std::clamp(o.trackServo,3840,4700):std::clamp(o.trackServo,3000,3840);
        entryAlignedFrames=entryTurnFrames=0; entryTurnSeen=false;
        entryCorridorFrames=0; entryCorridorAcquired=false;
    }
    bool usable(const PredictResult &d) const {
        return d.type >= 0 && d.type < 14 && !unsupportedGate(d.type) &&
            std::isfinite(d.score) && d.score >= s.score && d.width > 0 && d.height > 0;
    }
    struct Avoidance { bool present = false, blocked = false; int x = 160; };
    Avoidance obstacleTarget(const Observation &o) const {
        std::vector<std::pair<int,int>> occupied;
        for (const auto &d : o.detections) {
            if (!usable(d) || (d.type != Cone && d.type != Pedestrian) || d.y + d.height < s.obstacleTriggerY) continue;
            if (o.laneLeft < 0 || o.laneRight <= o.laneLeft) return {true, true, 160};
            if (d.x + d.width < o.laneLeft || d.x > o.laneRight) continue;
            occupied.emplace_back(std::max(o.laneLeft, d.x - s.obstacleMarginPx),
                                  std::min(o.laneRight, d.x + d.width + s.obstacleMarginPx));
        }
        if (occupied.empty()) return {};
        std::sort(occupied.begin(), occupied.end());
        const int margin = s.vehicleHalfWidthPx;
        int left = o.laneLeft, chosen = -1, best = 10000;
        auto gap = [&](int a, int b) {
            if (b - a <= 2 * margin) return;
            const int target = std::clamp(160, a + margin, b - margin);
            if (std::abs(target - 160) < best) { chosen = target; best = std::abs(target - 160); }
        };
        for (const auto &interval : occupied) { gap(left, interval.first); left = std::max(left, interval.second); }
        gap(left, o.laneRight);
        return {true, chosen < 0, chosen < 0 ? 160 : chosen};
    }
    void enter(State next, int64_t now) {
        state = next; phaseMs = now; bayConfirm = exitConfirm = 0;
        phaseDistanceM=currentDistanceM;stationarySinceMs=-1;exitDistanceReached=false;exitAlignedFrames=0;
    }
    void fault(const std::string &why) { state = State::Fault; error = why; }
    Decision output(const Observation &o) const {
        Decision d;
        d.state = stateName(); d.error = error;
        d.speed = o.trackSpeed; d.servo = o.trackServo; d.valid = o.trackValid;
        const int offset = s.parkingTurnPwm;
        switch (state) {
        case State::Cruise:
            if(o.junctionVisible) { d.servo=o.straightPath.servo; d.valid=o.roadVisible && o.straightPath.valid; }
            else if(s.curvePreviewEnabled) {
                if(o.curvePreviewValid)d.servo=o.curvePreviewServo;
                if(o.nowMs<=curveSlowUntilMs)d.speed=std::min(d.speed,s.curvePwm);
            }
            break;
        case State::EntryTurn: case State::EntryHandover:
            d.speed = s.entryPwm; d.servo = int(std::lround(entryServo));
            d.valid = o.roadVisible && o.entryPath.valid; break;
        case State::SeekBay: case State::AlignBay: case State::ExitLot: d.speed = s.parkingPwm; break;
        case State::BayTurn: d.speed = s.parkingPwm; d.servo = 3840 + s.baySide * offset; d.valid = o.roadVisible; break;
        case State::BayStraight: d.speed = s.parkingPwm; d.servo = 3840; d.valid = o.roadVisible; break;
        case State::ReverseStraight: d.speed = -s.reverseParkingPwm; d.servo = 3840; d.valid = o.roadVisible; break;
        case State::ReverseTurn: d.speed = -s.reverseParkingPwm; d.servo = 3840 + s.baySide * offset; d.valid = o.roadVisible; break;
        case State::ExitTurn: d.speed = s.parkingPwm;
            d.servo=s.distanceControl.enabled && exitDistanceReached?o.trackServo:3840+s.exitSide*offset;
            d.valid=o.roadVisible && (!exitDistanceReached || o.trackValid);break;
        case State::BranchTurn:
            d.speed=s.obstaclePwm; d.servo=int(std::lround(entryServo));
            d.valid=o.roadVisible && o.branchPath.valid && o.branchPathSide==branchSide; break;
        case State::ParkHold: case State::SignalHold: case State::Finished:
            d.speed = 0; d.servo = 3840; d.valid = true; d.finished = state == State::Finished; break;
        case State::Fault: d.speed = 0; d.servo = 3840; d.valid = false; break;
        default: break;
        }
        if (speedLimited && d.speed > 0) d.speed = std::min(d.speed, s.slowPwm);
        if (!d.valid || !std::isfinite(d.speed)) { d.speed = 0; d.servo = 3840; }
        return d;
    }
    Settings s;
    State state = State::Cruise;
    std::array<int, 14> counts{};
    uint64_t lastSequence = 0;
    int64_t startedMs = -1, lastMs = -1, phaseMs = 0, parkingFinishedMs = 0;
    int64_t lastBranchMs = -60000, lastCrossMs = -60000;
    int64_t curveSlowUntilMs = -1;
    bool parkingArmed = true, speedLimited = false, pendingStop = false, zebraNear = false, startCrossed = false;
    bool zebraDepartureRequired = false;
    int absentParking = 0, bayConfirm = 0, exitConfirm = 0, branchSide = 1;
    int64_t entryStartedMs = 0;
    int entryAlignedFrames = 0;
    int entryTurnFrames = 0;
    bool entryTurnSeen = false;
    int entryCorridorFrames = 0;
    bool entryCorridorAcquired = false;
    int geometryFrames=0,parkingSignBottom=0;
    std::string entryTrigger="none";
    double entryServo = 3840;
    int missingZebra = 0, lapCount = 0, parkingCount = 0;
    double currentDistanceM=0,phaseDistanceM=0,lastLapDistanceM=0;
    int64_t stationarySinceMs=-1;
    bool exitDistanceReached=false;
    int exitAlignedFrames=0;
    std::string error;
};
}
