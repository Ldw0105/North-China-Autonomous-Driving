#pragma once
#include <string>

// Shared scene inputs do not require an AI runtime for camera-only tracking.
enum PredictLabel { battery, block, bridge, burger, car, company, cone,
                    crosswalk, pedestrian, school };
struct PredictResult {
    int type;
    std::string label;
    float score;
    int x, y, width, height;
};
