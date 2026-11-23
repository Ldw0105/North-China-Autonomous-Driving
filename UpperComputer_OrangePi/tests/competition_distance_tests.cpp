#include "../include/competition_controller.hpp"
#include <functional>
#include <iostream>
#include <stdexcept>
using namespace competition;
static void require(bool ok,const char *why){if(!ok)throw std::runtime_error(why);}
struct Rig {
    Settings settings;
    Controller race;
    Observation o;
    static nlohmann::json config() {
        return {{"enabled",true},{"parking",{{"distance_control",{{"enabled",true},{"align_m",.05},{"bay_turn_m",.2},
            {"bay_straight_m",.15},{"reverse_straight_m",.12},{"reverse_turn_m",.2},{"exit_turn_m",.2}}}}}};
    }
    explicit Rig(nlohmann::json j=config()):settings(Settings::read(j)),race(settings) {
        o.trackValid=o.roadVisible=true;o.trackSpeed=16;o.trackServo=3840;o.laneLeft=30;o.laneRight=290;
        o.entryPath={true,false,4190};o.motionValid=true;o.motionAgeMs=0;
    }
    Decision step(int ms,int type=-1){o.nowMs+=ms;++o.detectionSequence;o.detections.clear();
        if(type>=0)o.detections.push_back({type,classNames[type],.9f,240,90,35,40});return race.update(o);}
    Decision align() {
        for(int i=0;i<3;++i)step(100,ParkingSign);
        step(100);step(100);o.entryPath={true,true,3840};step(settings.entryTurnMs);
        Decision d;for(int i=0;i<4;++i)d=step(50);
        for(int i=0;i<20 && d.state!="parking_seek_bay";++i)d=step(50);
        require(d.state=="parking_seek_bay","fixture did not acquire parking aisle");
        o.bayVisible=true;step(settings.seekBayMinMs);step(50);d=step(50);
        require(d.state=="parking_align","fixture did not select a bay");return d;
    }
    void hold() {align();o.distanceM=.05;step(100);o.distanceM=.25;step(100);o.distanceM=.40;
        require(step(100).state=="parking_hold","distance targets did not reach hold");}
};
int main(){int failures=0;
    auto test=[&](const char *name,const std::function<void()>&body){try{body();std::cout<<"PASS "<<name<<'\n';}catch(const std::exception&e){++failures;std::cerr<<"FAIL "<<name<<": "<<e.what()<<'\n';}};
    test("elapsed time cannot complete an untravelled parking phase",[]{Rig r;r.align();
        require(r.step(1000).state=="parking_align","stationary car progressed solely on time");});
    test("parking rejects stale feedback and latches stop",[]{Rig r;r.align();r.o.motionAgeMs=151;
        auto d=r.step(10);require(!d.valid && d.speed==0 && d.state=="fault","stale feedback did not stop parking");
        r.o.motionAgeMs=0;require(r.step(10).state=="fault","feedback recovery restarted a faulted maneuver");});
    test("wrong travel direction cannot satisfy forward target",[]{Rig r;r.align();r.o.distanceM=-.03;
        auto d=r.step(10);require(d.state=="fault" && d.speed==0,"reverse motion was accepted as forward progress");});
    test("hold begins only after the measured vehicle settles",[]{Rig r;r.hold();r.o.measuredSpeedMps=.1f;
        require(r.step(2500).state=="parking_hold","hold completed while car was still moving");
        r.o.measuredSpeedMps=0;r.step(10);require(r.step(1999).state=="parking_hold","minimum stationary hold was shortened");
        require(r.step(1).state=="parking_reverse_straight","stationary hold did not release");});
    test("motion during obstacle wait restarts the stationary hold",[]{Rig r;r.hold();r.step(10);
        r.o.measuredSpeedMps=.1f;r.o.nowMs+=2500;++r.o.detectionSequence;
        r.o.detections={{Pedestrian,classNames[Pedestrian],.9f,0,100,320,130}};
        const auto blocked=r.race.update(r.o);require(blocked.speed==0,"blocked hold did not request stop");
        r.o.measuredSpeedMps=0;
        require(r.step(10).state=="parking_hold","movement hidden by obstacle wait retained old stationary timer");
        require(r.step(1999).state=="parking_hold","new stationary hold was shortened");
        require(r.step(1).state=="parking_reverse_straight","fresh stationary hold did not release");});
    test("reverse phases use signed independent distances",[]{Rig r;r.hold();r.step(10);r.step(2000);
        require(r.step(1000).state=="parking_reverse_straight","untravelled reverse completed on time");
        r.o.distanceM=.28;require(r.step(10).state=="parking_reverse_turn","reverse straight distance not applied");
        r.o.distanceM=.08;require(r.step(10).state=="parking_leave_aisle","reverse turn distance not applied");});
    test("distance completion still requires main-road alignment",[]{Rig r;r.hold();r.step(10);r.step(2000);
        r.o.distanceM=.28;r.step(10);r.o.distanceM=.08;r.step(10);r.o.exitVisible=true;
        r.step(1000);r.step(50);require(r.step(50).state=="parking_exit","exit not selected");
        r.o.distanceM=.28;r.o.trackServo=4400;
        for(int i=0;i<8;++i)require(r.step(50).state=="parking_exit","unaligned car counted as completed parking");
        require(r.race.completedParking()==0,"parking counter incremented before alignment");
        r.o.trackServo=3840;Decision d;for(int i=0;i<5;++i)d=r.step(50);
        require(d.state=="cruise" && r.race.completedParking()==1,"stable main road did not complete maneuver");});
    test("parking travel timeout stops instead of completing",[]{Rig r;r.align();auto d=r.step(6001);
        require(d.state=="fault" && d.speed==0,"travel timeout advanced rather than stopped");});
    test("minimum lap distance rejects repeated same-line sightings",[]{
        auto j=Rig::config();j["parking"]["distance_control"]["enabled"]=false;j["course"]={{"min_lap_distance_m",2}};Rig r(j);
        auto cross=[&](){r.o.nowMs+=6000;++r.o.detectionSequence;r.o.detections={{Crosswalk,classNames[Crosswalk],.9f,90,180,140,40}};
            r.race.update(r.o);for(int i=0;i<3;++i)r.step(100);};
        cross();r.o.distanceM=1;cross();require(r.race.completedLaps()==0,"short repeated crossing counted as a full lap");
        r.o.distanceM=2.1;cross();require(r.race.completedLaps()==1,"valid measured lap was not counted");});
    return failures?1:0;
}
