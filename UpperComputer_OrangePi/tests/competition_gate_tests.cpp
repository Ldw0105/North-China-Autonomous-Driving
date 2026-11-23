#include "../include/competition_gate.hpp"
#include <cassert>
#include <iostream>
int main() {
    using namespace competition;
    for(const auto state:{GateState::Unknown,GateState::Closed,GateState::Partial,GateState::Open}) {
        GateObservation o;o.state=state;o.available=true;o.confidence=1;o.capturedAtMs=100;
        const auto d=evaluateGate(o,GateSettings::read({{"enabled",false}}));
        assert(!d.active && !d.stopRequested && !d.passageComplete);
    }
    bool rejected=false;try{GateSettings::read({{"enabled",true}});}catch(const std::invalid_argument&){rejected=true;}
    assert(rejected);
    GateSettings forced;forced.enabled=true;rejected=false;
    try{evaluateGate({},forced);}catch(const std::invalid_argument&){rejected=true;}
    assert(rejected);
    std::cout<<"PASS: disabled gate never takes control or completes; unsupported activation is rejected\n";
}
