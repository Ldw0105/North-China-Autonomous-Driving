#pragma once
#include "predict_types.hpp"
#include <array>

// YOLO11's zero-based training IDs. Keep separate from the legacy EdgeBoard
// labels: feeding these IDs to the old charging/layby modules is incorrect.
namespace competition {
enum Label { ParkingSign = 0, StraightSign, StopSign, ConstructionSign,
             KeepLeftSign, KeepRightSign, SpeedLimitSign, SpeedLimitEndSign,
             Cone, Pedestrian, GateClosed, GateOpen, GatePartial, Crosswalk };
inline constexpr std::array<const char *, 14> classNames{{
    "parking_sign", "straight_sign", "stop_sign", "construction_sign",
    "keep_left_sign", "keep_right_sign", "speed_limit_sign", "speed_limit_end_sign",
    "cone", "pedestrian", "gate_closed", "gate_open", "gate_partial", "crosswalk"}};
inline bool unsupportedGate(int type) { return type >= GateClosed && type <= GatePartial; }
}
