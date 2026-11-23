#pragma once
#include "json.hpp"
#include <cstdint>
#include <stdexcept>

namespace competition {
// Reserved seam only. No gate detector or passage algorithm is shipped yet.
enum class GateState { Unknown, Closed, Partial, Open };
struct GateObservation {
    GateState state = GateState::Unknown;
    float confidence = 0;
    int64_t capturedAtMs = -1;
    bool available = false;
};
struct GateDecision {
    bool active = false, stopRequested = false, passageComplete = false;
};
struct GateSettings {
    bool enabled = false;
    static GateSettings read(const nlohmann::json &j) {
        if (!j.is_object()) throw std::invalid_argument("competition.gate must be an object");
        for (auto it=j.begin();it!=j.end();++it)
            if(it.key()!="enabled") throw std::invalid_argument("Unknown competition.gate key: "+it.key());
        if(j.value("enabled",false))
            throw std::invalid_argument("competition.gate.enabled: gate algorithm not implemented; leave false until equipment is ready");
        return {};
    }
    nlohmann::json toJson() const { return {{"enabled",enabled}}; }
};
inline GateDecision evaluateGate(const GateObservation &,const GateSettings &settings={}) {
    if(settings.enabled)throw std::invalid_argument("Gate algorithm not implemented");
    return {};
}
}
