#include "../include/competition_controller.hpp"
#include <functional>
#include <iostream>
#include <stdexcept>
using namespace competition;
static void require(bool ok,const char *message) { if(!ok)throw std::runtime_error(message); }
template<class F> static bool rejects(F action) { try{action();return false;}catch(const std::invalid_argument&){return true;} }
struct Rig {
    Settings settings;
    Controller race;
    Observation o;
    explicit Rig(const nlohmann::json &json):settings(Settings::read(json)),race(settings) {
        o.trackValid=o.roadVisible=true; o.trackSpeed=16; o.trackServo=3840;
        o.laneLeft=30; o.laneRight=290;
        o.entryPath={true,false,4190}; o.branchPath={true,false,4190}; o.branchPathSide=1;
    }
    Decision step(int ms,int label=-1) {
        o.nowMs+=ms; ++o.detectionSequence; o.detections.clear();
        if(label>=0)o.detections.push_back({label,classNames[label],.9f,240,90,35,40});
        return race.update(o);
    }
    Decision confirm(int label) { Decision d;for(int i=0;i<3;++i)d=step(100,label);return d; }
};
int main() {
    int failed=0;
    auto test=[&](const char *name,const std::function<void()> &body){try{body();std::cout<<"PASS "<<name<<'\n';}catch(const std::exception&e){++failed;std::cerr<<"FAIL "<<name<<": "<<e.what()<<'\n';}};
    test("unimplemented gate cannot be enabled",[]{
        require(rejects([]{Settings::read({{"enabled",true},{"gate",{{"enabled",true}}}});}),"gate.enabled=true was silently accepted");
    });
    test("unknown crosswalk layout is rejected",[]{
        require(rejects([]{Settings::read({{"enabled",true},{"course",{{"crosswalk_layout","ambiguous"}}}});}),"unsupported crossing identity was silently accepted");
    });
    test("signal hold and resume cannot recount the same zebra",[]{
        Rig r(nlohmann::json{{"enabled",true}});r.confirm(StopSign);
        auto observe=[&](int ms,bool zebra,bool green=false){
            r.o.nowMs+=ms;++r.o.detectionSequence;r.o.detections.clear();
            if(zebra)r.o.detections.push_back({Crosswalk,classNames[Crosswalk],.9f,90,180,140,40});
            if(green)r.o.detections.push_back({StraightSign,classNames[StraightSign],.9f,240,90,35,40});
            return r.race.update(r.o);
        };
        auto crossing=[&](){observe(6000,true);for(int i=0;i<3;++i)observe(100,false);};
        crossing();require(r.race.stateName()==std::string("signal_stop"),"fixture did not stop at initial line");
        crossing();crossing();
        require(r.race.completedLaps()==0 && r.race.stateName()==std::string("signal_stop"),"stationary zebra flicker counted laps");
        for(int i=0;i<3;++i)observe(100,true,true);
        require(r.race.stateName()==std::string("cruise"),"confirmed green did not release signal hold");
        crossing();require(r.race.completedLaps()==0,"same zebra after resume counted before departure");
        crossing();require(r.race.completedLaps()==1,"new rearmed crossing did not count a lap");
    });
    test("blocked cruise suspends crossings and retains the pending first line",[]{
        Rig r(nlohmann::json{{"enabled",true}});
        auto observe=[&](int ms,bool zebra,bool blocked){
            r.o.nowMs+=ms;++r.o.detectionSequence;r.o.detections.clear();
            if(zebra)r.o.detections.push_back({Crosswalk,classNames[Crosswalk],.9f,90,180,140,40});
            if(blocked)r.o.detections.push_back({Pedestrian,classNames[Pedestrian],.9f,0,100,320,130});
            return r.race.update(r.o);
        };
        auto crossing=[&](bool blocked){auto d=observe(6000,true,blocked);
            for(int i=0;i<3;++i)d=observe(100,false,blocked);return d;};
        for(int i=0;i<4;++i)require(crossing(true).speed==0,"blocked cruise did not remain stopped");
        require(r.race.completedLaps()==0 && r.race.stateName()==std::string("cruise"),"stationary obstacle wait counted laps");
        for(int i=0;i<3;++i)observe(100,false,false);
        require(r.race.completedLaps()==0,"pending first line was counted as a completed lap");
        crossing(false);require(r.race.completedLaps()==1,"pending first line was lost during obstacle stop");
        for(int i=0;i<3;++i)crossing(true);
        require(r.race.completedLaps()==1 && r.race.stateName()==std::string("cruise"),"blocked repeat sighting rearmed a consumed line");
    });
    test("alignment hysteresis is validated",[]{
        require(rejects([]{Settings::read({{"enabled",true},{"alignment",{{"acquire_servo_delta",300},{"retain_servo_delta",100}}}});}),"retention narrower than acquisition was accepted");
    });
    test("branch offset limit constrains real command",[]{
        Rig r({{"enabled",true},{"branch",{{"steering_gain",.5},{"max_servo_offset",100}}}});
        const auto d=r.confirm(KeepLeftSign);
        require(d.state=="branch_turn" && d.valid,"left branch did not activate");
        require(d.servo>=3840 && d.servo<=3940,"configured branch offset did not constrain output");
    });
    test("configurable acquisition threshold controls handover",[]{
        Rig r({{"enabled",true},{"alignment",{{"acquire_servo_delta",200},{"retain_servo_delta",280}}}});
        r.confirm(ParkingSign); r.step(100); r.step(100);
        r.o.entryPath={true,true,4000};
        r.step(1000); Decision d;
        for(int i=0;i<4;++i)d=r.step(50);
        require(d.state=="parking_entry_handover","aligned path inside configured threshold did not acquire");
    });
    test("obstacle trigger row changes when slowing begins",[]{
        Rig r({{"enabled",true},{"obstacle_trigger_y",180}});
        r.o.nowMs=100;r.o.detectionSequence=1;
        r.o.detections={{Cone,classNames[Cone],.9f,145,100,50,50}};
        const auto d=r.race.update(r.o);
        require(d.speed==16 && d.servo==3840,"far obstacle ignored the configured trigger row");
    });
    test("obstacle gain changes the actual avoidance command",[]{
        Rig r({{"enabled",true},{"obstacle_steering_gain",1}});
        r.o.nowMs=100;r.o.detectionSequence=1;
        r.o.detections={{Cone,classNames[Cone],.9f,145,100,50,50}};
        const auto d=r.race.update(r.o);
        require(d.speed==8 && d.servo==3889,"avoidance gain did not reach actual steering");
    });
    test("curve slowdown hold is configurable",[]{
        Rig r({{"enabled",true},{"curve_preview",{{"slow_hold_ms",600}}}});
        r.o.curveApproach=true;r.step(100);r.o.curveApproach=false;
        require(r.step(400).speed==13,"curve slowdown ended before configured hold elapsed");
    });
    return failed?1:0;
}
