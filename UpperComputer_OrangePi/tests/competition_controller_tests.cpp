#include "../include/competition_controller.hpp"
#include "../include/serial_config.hpp"
#include <cassert>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>

using namespace competition;
static PredictResult detection(int type, int x = 240, int y = 90, int w = 35, int h = 40) {
    return {type, classNames[type], .9f, x, y, w, h};
}
struct Rig {
    Settings settings;
    Controller controller;
    Observation observation;
    bool automaticBranchGeometry=true;
    explicit Rig(Settings s = {}) : settings(s), controller(s) {
        observation.trackValid = observation.roadVisible = true;
        observation.trackSpeed = 19; observation.trackServo = 3840;
        observation.laneLeft = 30; observation.laneRight = 290;
        observation.entryPath = {true,false,3840 + s.entrySide*s.entryTurnPwm};
        observation.branchPath = {true,false,3840+s.turnPwm}; observation.branchPathSide=1;
    }
    Decision step(int ms, std::vector<PredictResult> detections = {}, bool fresh = true) {
        observation.nowMs += ms;
        if (fresh) { ++observation.detectionSequence; observation.detections = std::move(detections); }
        if(automaticBranchGeometry) {
            observation.branchPathSide=controller.requestedRouteSide(observation);
            observation.branchPath.servo=3840+observation.branchPathSide*settings.turnPwm;
        }
        return controller.update(observation);
    }
    Decision confirm(int type) {
        Decision d;
        for (int i = 0; i < settings.confirm; ++i) d = step(100, {detection(type)});
        return d;
    }
    Decision acquireEntry() {
        for (int i = 0; i < 2; ++i) step(50);
        observation.entryPath = {true,true,3840};
        observation.trackServo = 3840;
        step(settings.entryTurnMs);
        Decision d;
        for (int i = 1; i < settings.entryConfirmFrames; ++i) d = step(50);
        assert(d.state == "parking_entry_handover");
        for (int i = 0; i < 20 && d.state != "parking_seek_bay"; ++i) d = step(50);
        assert(d.state == "parking_seek_bay");
        return d;
    }
};
int main() {
    // Confirmation counts inference batches, not camera refreshes of one result.
    Rig duplicate;
    duplicate.step(10, {detection(ParkingSign)});
    for (int i = 0; i < 20; ++i)
        assert(duplicate.step(10, {}, false).state == "cruise");
    assert(duplicate.confirm(ParkingSign).state == "parking_enter");
    // The P board can leave the image immediately after reaching the entry
    // distance. Confirm it on approach, but do not turn before that distance.
    Rig approaching;
    const auto distantP = detection(ParkingSign, 240, 60, 35, 40);
    for (int i = 0; i < approaching.settings.confirm + 2; ++i)
        assert(approaching.step(100, {distantP}).state == "cruise");
    auto nearP = distantP;
    nearP.y = approaching.settings.signNearY - nearP.height;
    auto approachDecision = approaching.step(100, {nearP});
    assert(approachDecision.state == "parking_enter" && approachDecision.servo > 3840);
    assert(approaching.step(100).state == "parking_enter"); // committed task survives the board leaving view
    Rig interruptedApproach;
    for (int i = 0; i < interruptedApproach.settings.confirm; ++i)
        assert(interruptedApproach.step(100, {distantP}).state == "cruise");
    interruptedApproach.step(100); // missing detection cancels confirmation, not a completed entry
    assert(interruptedApproach.step(100, {nearP}).state == "cruise");
    assert(interruptedApproach.step(100, {nearP}).state == "cruise");
    assert(interruptedApproach.step(100, {nearP}).state == "parking_enter");

    // Replay the actual failed moving run's inference batches. Geometry is
    // supplied as valid here: this checks the detection/entry decision only,
    // and cannot predict the trajectory after the newly chosen turn.
    const auto project = std::filesystem::path(__FILE__).parent_path().parent_path();
    std::ifstream traceFile(project / "tests/fixtures/parking_approach_20261018.json");
    nlohmann::json trace; traceFile >> trace;
    std::ifstream configFile(project / "param/config_competition_2026.json");
    nlohmann::json config; configFile >> config;
    Controller recorded(Settings::read(config.at("competition")));
    Observation observed;
    observed.trackValid = observed.roadVisible = true;
    observed.trackSpeed = 16; observed.trackServo = 3840;
    observed.laneLeft = 30; observed.laneRight = 290;
    observed.entryPath = {true,false,4490};
    bool recordedEntry = false;
    for (const auto &batch : trace.at("batches")) {
        observed.nowMs = static_cast<int64_t>(batch.at("time_s").get<double>() * 1000);
        observed.detectionSequence = batch.at("sequence").get<uint64_t>();
        observed.detectionAgeMs = batch.at("detection_age_ms").get<int64_t>();
        observed.detections.clear();
        for (const auto &object : batch.at("objects"))
            observed.detections.push_back({object.at("type").get<int>(),object.at("label").get<std::string>(),
                object.at("score").get<float>(),object.at("x").get<int>(),object.at("y").get<int>(),
                object.at("width").get<int>(),object.at("height").get<int>()});
        const auto replayed = recorded.update(observed);
        if (replayed.state == "parking_enter") {
            assert(observed.detectionSequence == trace.at("expected_entry_sequence").get<uint64_t>());
            assert(replayed.valid && replayed.servo > 3840);
            recordedEntry = true;
        } else assert(!recordedEntry && replayed.state == "cruise");
    }
    assert(recordedEntry);
    // Real 2026-10-20 failure: a P board beyond the preceding fork must not
    // authorize that fork. Later, current geometry may trigger on a reused,
    // already-confirmed inference batch without waiting for its bottom=115.
    const auto responseSettings=Settings::read(config.at("competition"));
    Rig geometry(responseSettings);
    geometry.observation.entryPath={true,false,4700,false,true,120};
    const auto farBoard=detection(ParkingSign,240,18,20,20); // bottom 38: preceding fork
    for(int i=0;i<6;++i)assert(geometry.step(100,{farBoard}).state=="cruise");
    const auto approachBoard=detection(ParkingSign,240,40,20,26); // bottom 66
    geometry.observation.entryPath.branchExitY=85;
    for(int i=0;i<3;++i)assert(geometry.step(100,{approachBoard}).state=="cruise");
    geometry.observation.entryPath.branchExitY=109;
    assert(geometry.step(50,{},false).state=="cruise");
    assert(geometry.step(50,{},false).state=="cruise");
    auto geometryEntry=geometry.step(50,{},false);
    assert(geometryEntry.state=="parking_enter" && geometryEntry.speed==12);
    assert(std::string(geometry.controller.entryTriggerName())=="confirmed_sign_and_branch");
    Rig duplicateGeometry(responseSettings);
    duplicateGeometry.observation.entryPath={true,false,4700,false,true,120};
    duplicateGeometry.step(100,{approachBoard});
    for(int i=0;i<10;++i)assert(duplicateGeometry.step(50,{},false).state=="cruise");
    Rig geometricGreen(responseSettings);
    geometricGreen.observation.entryPath={true,false,4700,false,true,120};
    for(int i=0;i<6;++i)assert(geometricGreen.step(100,{approachBoard,
        detection(StraightSign,240,40,20,26)}).state=="cruise");
    std::ifstream weakFile(project/"tests/fixtures/parking_weak_entry_20261020.json");
    nlohmann::json weak;weakFile>>weak;
    Controller corrected(responseSettings);
    SerialConfig responseSerial; responseSerial.motion_enabled=true; responseSerial.motor_reverse=true;
    int firstEntry=0,firstFullLeft=0;
    for(const auto &frame:weak.at("rows")) {
        Observation sample;
        sample.nowMs=std::llround(frame.at("time_s").get<double>()*1000);
        sample.detectionSequence=frame.at("detection_sequence");sample.detectionAgeMs=frame.at("detection_age_ms");
        sample.trackValid=frame.at("track_valid");sample.roadVisible=frame.at("road_visible");
        sample.trackServo=frame.at("track_servo");sample.trackSpeed=16;
        sample.entryPath={frame.at("entry_valid"),false,frame.at("entry_servo"),false,
                          frame.at("branch_visible"),frame.at("branch_exit_y")};
        for(const auto &object:frame.at("objects")) {
            const auto label=object.at("label").get<std::string>();
            const auto found=std::find(classNames.begin(),classNames.end(),label);
            if(found!=classNames.end())sample.detections.push_back({int(found-classNames.begin()),label,
                object.at("score"),object.at("x"),object.at("y"),object.at("width"),object.at("height")});
        }
        const auto decision=corrected.update(sample);
        const auto command=mapControl(decision.speed,decision.servo,responseSerial);
        const int n=frame.at("frame");
        if(n<=45)assert(decision.state=="cruise");
        if(decision.state=="parking_enter") {
            if(!firstEntry)firstEntry=n;
            if(command.servo==910 && !firstFullLeft)firstFullLeft=n;
            assert(decision.speed==12 && command.servo<=910);
        }
        if(n==84)assert(!decision.valid && decision.speed==0 && decision.error=="parking entry path unavailable");
    }
    assert(firstEntry>=60 && firstEntry<70);
    assert(firstFullLeft>firstEntry && firstFullLeft<76);
    // Faster entry steering reaches the same configured endpoint, without
    // granting ordinary tracking or hiding a missing current path.
    auto fastSettings=responseSettings;
    fastSettings.entrySlewPerSecond=6000;fastSettings.entryTurnPwm=860;
    Rig fast(fastSettings);fast.observation.entryPath.servo=4700;
    auto fastDecision=fast.confirm(ParkingSign);
    const int firstFast=fastDecision.servo;
    assert(firstFast>3840 && firstFast<=4700);
    fastDecision=fast.step(50);
    assert(fastDecision.servo==4700 && fastDecision.state=="parking_enter");
    assert(Settings::read({{"enabled",true},{"parking",{{"entrance_servo_slew_per_second",6000}}}}).entrySlewPerSecond==6000);
    bool excessiveSlew=false;
    try {Settings::read({{"enabled",true},{"parking",{{"entrance_servo_slew_per_second",6001}}}});}
    catch(const std::invalid_argument &) {excessiveSlew=true;}
    assert(excessiveSlew);
    // Actual run: stable alignment was confirmed at entry+2896 ms; the old
    // shared 3000 ms deadline interrupted a healthy 350 ms handover.
    auto startLateHandover=[&](Rig &rig) {
        assert(rig.confirm(ParkingSign).state=="parking_enter");
        const auto entered=rig.observation.nowMs;
        while(rig.observation.nowMs<entered+rig.settings.entryTimeoutMs-300)
            assert(rig.step(50).state=="parking_enter");
        rig.observation.entryPath={true,true,3840};rig.observation.trackServo=3840;
        for(int n=0;n<rig.settings.entryConfirmFrames;++n) {
            const auto next=rig.step(n?50:0);
            assert(next.valid);
        }
        assert(std::string(rig.controller.stateName())=="parking_entry_handover");
        assert(rig.observation.nowMs==entered+rig.settings.entryTimeoutMs-100);
    };
    Rig lateHandover(responseSettings);startLateHandover(lateHandover);
    const auto handoverStarted=lateHandover.observation.nowMs;
    Decision lateDecision;
    for(int n=1;n<=7;++n) {
        lateDecision=lateHandover.step(50);
        assert(lateDecision.valid);
        assert(lateDecision.state==(n<7?"parking_entry_handover":"parking_seek_bay"));
    }
    assert(lateHandover.observation.nowMs-handoverStarted==responseSettings.entryHandoverMs);
    // Both new real runs failed at path/PD differences of only 162..196.
    // Preserve strict acquisition, then retain genuine alignment while the
    // bounded handover converges; actual loss below still faults.
    Rig retained(responseSettings);startLateHandover(retained);
    retained.observation.entryPath.servo=3977;
    retained.observation.trackServo=3798;
    Decision retainedDecision;
    for(int n=0;n<7;++n)retainedDecision=retained.step(50);
    assert(retainedDecision.state=="parking_seek_bay" && retainedDecision.valid);
    // The seek timer starts at takeover, rather than inheriting entry time.
    lateHandover.observation.bayVisible=true;
    assert(lateHandover.step(responseSettings.seekBayMinMs-1).state=="parking_seek_bay");
    lateHandover.step(1);lateHandover.step(50);
    assert(lateHandover.step(50).state=="parking_align");
    Rig lostLate(responseSettings);startLateHandover(lostLate);
    lostLate.observation.entryPath.aligned=false;
    const auto lostDecision=lostLate.step(150);
    assert(!lostDecision.valid && lostDecision.speed==0 && lostDecision.error=="parking entry alignment timeout");
    Rig jitter(responseSettings);startLateHandover(jitter);
    Decision jitterDecision;
    for(int n=1;n<=responseSettings.entryHandoverMs+100;++n) {
        jitter.observation.trackServo=3840+(n%2?140:-140);
        jitterDecision=jitter.step(1);
    }
    assert(!jitterDecision.valid && jitterDecision.error=="parking entry handover timeout");
    Rig gate;
    for (int label : {GateClosed, GatePartial, GateOpen}) assert(gate.confirm(label).state == "cruise");

    // Complete a bay maneuver; the entry gate never holds motion. A real-time
    // stop lasts the configured duration regardless of camera/inference FPS.
    Rig parking;
    auto d = parking.confirm(ParkingSign);
    assert(d.state == "parking_enter" && d.speed > 0);
    d = parking.acquireEntry();
    assert(d.state == "parking_seek_bay");
    parking.observation.bayVisible = true;
    parking.step(parking.settings.seekBayMinMs);
    parking.step(20);
    d = parking.step(20);
    assert(d.state == "parking_align");
    d = parking.step(parking.settings.alignMs);
    assert(d.state == "parking_turn_in" && d.servo < 3840);
    d = parking.step(parking.settings.bayTurnMs);
    assert(d.state == "parking_drive_in" && d.servo == 3840);
    d = parking.step(parking.settings.bayStraightMs);
    assert(d.state == "parking_hold" && d.speed == 0 && d.valid);
    d = parking.step(parking.settings.holdMs - 1);
    assert(d.state == "parking_hold" && d.speed == 0);
    d = parking.step(1);
    assert(d.state == "parking_reverse_straight" && d.speed < 0);
    d = parking.step(parking.settings.bayStraightMs);
    assert(d.state == "parking_reverse_turn" && d.speed < 0 && d.servo < 3840);
    d = parking.step(parking.settings.bayTurnMs);
    assert(d.state == "parking_leave_aisle" && d.speed > 0);
    parking.observation.exitVisible = true;
    parking.step(parking.settings.exitMinMs); parking.step(20); d = parking.step(20);
    assert(d.state == "parking_exit");
    d = parking.step(parking.settings.exitTurnMs);
    assert(d.state == "cruise" && parking.controller.completedParking() == 1);
    assert(parking.confirm(ParkingSign).state == "cruise");
    parking.step(parking.settings.parkingCooldownMs); parking.step(10); parking.step(10);
    assert(parking.confirm(ParkingSign).state == "parking_enter");

    Rig green;
    for (int i = 0; i < 5; ++i)
        assert(green.step(100, {detection(ParkingSign), detection(StraightSign)}).state == "cruise");
    Rig separateSigns;
    for (int i = 0; i < 3; ++i)
        d = separateSigns.step(100, {detection(ParkingSign), detection(StraightSign, 10, 10)});
    assert(d.state == "parking_enter"); // a distant green board is a different task
    Rig limit;
    assert(limit.confirm(SpeedLimitSign).speed == limit.settings.slowPwm);
    assert(limit.step(500).speed == limit.settings.slowPwm);
    assert(limit.confirm(SpeedLimitEndSign).speed == 19);
    Rig left, right, construction;
    assert(left.confirm(KeepLeftSign).servo > 3840);
    assert(right.confirm(KeepRightSign).servo < 3840);
    assert(construction.confirm(ConstructionSign).state == "branch_turn");
    // Cruise follows the independently calculated continuation at a junction,
    // even when the legacy ordinary midpoint proposes a left turn.
    Rig junction;
    junction.observation.junctionVisible=true;
    junction.observation.straightPath={true,false,3840};
    junction.observation.trackServo=4700;
    assert(junction.step(100).servo==3840);
    junction.observation.straightPath.valid=false;
    assert(!junction.step(50).valid);
    // A sign selects the other route. Expiring the old fixed turn duration is
    // insufficient to hand back to ordinary tracking.
    Rig branch;
    assert(branch.confirm(ConstructionSign).state=="branch_turn");
    for(int i=0;i<12;++i) assert(branch.step(100).state=="branch_turn");
    branch.automaticBranchGeometry=false;
    branch.observation.branchPath={true,true,3840,true};
    branch.observation.trackServo=3840;
    for(int i=0;i<15;++i) d=branch.step(50);
    assert(d.state=="cruise" && d.valid);
    Rig missingBranch;
    missingBranch.observation.branchPath.valid=false;
    d=missingBranch.confirm(KeepLeftSign);
    assert(!d.valid && d.speed==0 && d.error=="requested branch path unavailable");
    Rig noVisibleExit;
    noVisibleExit.observation.entryPath={true,false,3840,true};
    d=noVisibleExit.confirm(ParkingSign);
    assert(!d.valid && d.speed==0 && d.error=="requested parking branch not visible");
    Settings differentSides; differentSides.entrySide=-1; differentSides.constructionSide=1;
    Rig simultaneous(differentSides);
    simultaneous.step(100,{detection(ConstructionSign)});
    simultaneous.step(100,{detection(ConstructionSign)});
    d=simultaneous.step(100,{detection(ConstructionSign),detection(ParkingSign)});
    assert(d.valid && d.state=="branch_turn" && d.servo>3840);

    // Sign decisions must override a contrary proposal from ordinary tracking,
    // including the final TC264 servo direction after serial mapping.
    SerialConfig serial;
    serial.motion_enabled = true;
    serial.servo_min = 750; serial.servo_mid = 830; serial.servo_max = 910;
    Rig parkingAgainstRight, leftAgainstRight, rightAgainstLeft;
    parkingAgainstRight.observation.trackServo = 3000;
    auto chosen = parkingAgainstRight.confirm(ParkingSign);
    assert(chosen.state == "parking_enter");
    assert(mapControl(chosen.speed, chosen.servo, serial).servo > serial.servo_mid);
    leftAgainstRight.observation.trackServo = 3000;
    chosen = leftAgainstRight.confirm(KeepLeftSign);
    assert(mapControl(chosen.speed, chosen.servo, serial).servo > serial.servo_mid);
    rightAgainstLeft.observation.trackServo = 4700;
    chosen = rightAgainstLeft.confirm(KeepRightSign);
    assert(mapControl(chosen.speed, chosen.servo, serial).servo < serial.servo_mid);

    // Entry calibration is independent of the bay/reverse/exit turn setting.
    const auto entrySettings = Settings::read({{"enabled",true},
        {"parking",{{"servo_offset",500},{"entrance_servo_offset",650}}}});
    Rig entryCalibration(entrySettings);
    chosen = entryCalibration.confirm(ParkingSign);
    assert(mapControl(chosen.speed, chosen.servo, serial).servo > 830);
    for (int i = 0; i < 6; ++i) chosen = entryCalibration.step(100);
    assert(mapControl(chosen.speed, chosen.servo, serial).servo == 890);
    entryCalibration.acquireEntry();
    entryCalibration.observation.bayVisible = true;
    entryCalibration.step(entrySettings.seekBayMinMs);
    entryCalibration.step(20); entryCalibration.step(20);
    chosen = entryCalibration.step(entrySettings.alignMs);
    assert(chosen.state == "parking_turn_in" && chosen.servo == 3340);
    const auto legacyParking = Settings::read({{"enabled",true},{"parking",{{"servo_offset",600}}}});
    Rig legacyEntry(legacyParking);
    chosen = legacyEntry.confirm(ParkingSign);
    for (int i = 0; i < 6; ++i) chosen = legacyEntry.step(100);
    assert(chosen.servo == 4440); // configurations without the new key retain their shared turn setting
    assert(legacyParking.entrySteeringGain == 1.0f);

    // Reproduce the real entry path's ~21 degree demand. The old 650 cap
    // limited the TC264 command to 890 even though its configured max is 910.
    auto authoritySettings = Settings::read({{"enabled",true}, {"parking",{
        {"entrance_servo_offset",860},{"entrance_steering_gain",1.3f}}}});
    Rig oldAuthority(entrySettings), fullAuthority(authoritySettings);
    oldAuthority.observation.entryPath.servo = fullAuthority.observation.entryPath.servo = 4534;
    oldAuthority.confirm(ParkingSign); fullAuthority.confirm(ParkingSign);
    for (int i = 0; i < 6; ++i) {
        chosen = oldAuthority.step(100);
        assert(mapControl(chosen.speed,chosen.servo,serial).servo <= 890);
        chosen = fullAuthority.step(100);
        assert(mapControl(chosen.speed,chosen.servo,serial).servo <= 910);
    }
    assert(chosen.servo == 4700 && mapControl(chosen.speed,chosen.servo,serial).servo == 910);
    fullAuthority.observation.entryPath.valid = false;
    chosen = fullAuthority.step(50);
    assert(!chosen.valid && chosen.speed == 0); // extra authority cannot mask loss of the road
    Rig corrective(authoritySettings), neutralEntry(authoritySettings);
    corrective.observation.entryPath.servo = 3640; // opposite correction is not boosted
    neutralEntry.observation.entryPath.servo = 3840;
    corrective.confirm(ParkingSign); neutralEntry.confirm(ParkingSign);
    for (int i = 0; i < 6; ++i) {
        chosen = corrective.step(100); neutralEntry.step(100);
    }
    assert(chosen.servo == 3640);
    assert(neutralEntry.step(50).servo == 3840);
    authoritySettings.entrySide = -1;
    Rig rightAuthority(authoritySettings);
    rightAuthority.observation.entryPath.servo = 3146;
    rightAuthority.confirm(ParkingSign);
    for (int i = 0; i < 6; ++i) chosen = rightAuthority.step(100);
    assert(chosen.servo == 3000 && mapControl(chosen.speed,chosen.servo,serial).servo == 750);
    for (float gain : {0.0f, 3.1f, std::numeric_limits<float>::infinity()}) {
        bool rejected = false;
        try { Settings::read({{"enabled",true},{"parking",{{"entrance_steering_gain",gain}}}}); }
        catch (const std::invalid_argument &) { rejected = true; }
        assert(rejected);
    }
    bool excessiveEntryOffset = false;
    try { Settings::read({{"enabled",true},{"parking",{{"entrance_servo_offset",861}}}}); }
    catch (const std::invalid_argument &) { excessiveEntryOffset = true; }
    assert(excessiveEntryOffset);

    Rig obstacles;
    d = obstacles.step(10, {detection(Cone, 130, 130, 55, 50)});
    assert(d.speed == obstacles.settings.obstaclePwm && d.servo < 3840);
    d = obstacles.step(10, {detection(Pedestrian, 30, 130, 260, 50)});
    assert(d.valid && d.speed == 0);
    assert(obstacles.step(10).speed == 19);
    // An obstacle must not let a timed parking turn run to completion in place.
    Rig paused;
    paused.confirm(ParkingSign);
    for (int i = 0; i < 20; ++i) {
        d = paused.step(100, {detection(Cone, 60, 130, 30, 50)});
        assert(d.speed == 0 && d.state == "parking_enter:obstacle_wait");
    }
    assert(paused.step(50).state == "parking_enter");
    assert(paused.acquireEntry().state == "parking_seek_bay");

    // Line passing requires a near crossing followed by independent missing
    // detections. The initial crossing starts lap timing; the next two finish.
    Rig laps;
    auto cross = [&](Rig &rig) {
        rig.step(6000, {detection(Crosswalk, 90, 180, 140, 40)});
        rig.step(100); rig.step(100); return rig.step(100);
    };
    assert(cross(laps).state == "cruise");
    assert(laps.controller.completedLaps() == 0);
    assert(cross(laps).state == "cruise");
    d = cross(laps);
    assert(d.state == "finished" && d.finished && d.speed == 0 && laps.controller.completedLaps() == 2);
    assert(laps.confirm(StraightSign).finished);
    Rig signal;
    signal.confirm(StopSign);
    assert(cross(signal).state == "signal_stop");
    assert(signal.step(2000).speed == 0);
    assert(signal.confirm(StraightSign).state == "cruise");
    Rig approachSignal;
    const auto distantRed=detection(StopSign,240,10,20,23);
    const auto distantGreen=detection(StraightSign,20,0,10,10);
    for(int n=0;n<3;++n)approachSignal.step(100,{distantRed,distantGreen});
    assert(approachSignal.controller.stopPending());
    approachSignal.step(100,{detection(StopSign),detection(Crosswalk,90,180,140,40),distantGreen});
    for(int n=0;n<3;++n)d=approachSignal.step(100,{distantGreen});
    assert(d.state=="signal_stop" && d.speed==0);
    for(int n=0;n<5;++n)assert(approachSignal.step(100,{distantGreen}).speed==0);
    assert(approachSignal.confirm(StraightSign).state=="cruise");
    Rig oneRed;
    oneRed.step(100,{distantRed});
    for(int n=0;n<10;++n)oneRed.step(10,{},false);
    assert(!oneRed.controller.stopPending());
    assert(cross(oneRed).state=="cruise");
    // Original red-board run: many reliable approach detections, only one near
    // detection, and an unrelated distant green board. Previously no stop.
    std::ifstream redFile(project/"tests/fixtures/red_crosswalk_20261020.json");
    nlohmann::json redTrace;redFile>>redTrace;
    Rig redRecorded(responseSettings);redRecorded.automaticBranchGeometry=false;
    int firstStop=0;
    for(const auto &sample:redTrace.at("rows")) {
        auto &o=redRecorded.observation;
        o.nowMs=std::llround(sample.at("time_s").get<double>()*1000);
        o.detectionSequence=sample.at("detection_sequence");o.detectionAgeMs=sample.at("detection_age_ms");
        o.detections.clear();
        for(const auto &object:sample.at("objects")) {
            auto label=object.at("label").get<std::string>();
            auto found=std::find(classNames.begin(),classNames.end(),label);
            assert(found!=classNames.end());
            o.detections.push_back({int(found-classNames.begin()),label,object.at("score"),
                object.at("x"),object.at("y"),object.at("width"),object.at("height")});
        }
        auto result=redRecorded.controller.update(o);
        const int frame=sample.at("frame");
        if(frame==14)assert(redRecorded.controller.stopPending());
        if(result.state=="signal_stop") { assert(result.speed==0); if(!firstStop)firstStop=frame; }
    }
    assert(firstStop==64);
    // Curve preview belongs to normal cruise; it cannot steer the other route
    // at a junction or modify a parking-entry command.
    Rig previewCruise;
    previewCruise.observation.curvePreviewValid=previewCruise.observation.curveApproach=true;
    previewCruise.observation.curvePreviewServo=4140;
    auto previewDecision=previewCruise.step(50);
    assert(previewDecision.speed==13 && previewDecision.servo==4140);
    previewCruise.observation.curvePreviewValid=previewCruise.observation.curveApproach=false;
    assert(previewCruise.step(50).speed==13); // short loss cannot make speed surge
    assert(previewCruise.step(300).speed==19);
    previewCruise.observation.curvePreviewValid=true;
    previewCruise.observation.junctionVisible=true;
    previewCruise.observation.straightPath={true,false,3840};
    assert(previewCruise.step(50).servo==3840);
    assert(previewCruise.confirm(ParkingSign).servo>3840);

    Rig timeout;
    timeout.confirm(ParkingSign); timeout.acquireEntry();
    d = timeout.step(timeout.settings.seekBayMaxMs + 1);
    assert(!d.valid && d.speed == 0 && d.error == "parking bay not found");
    assert(!timeout.confirm(ParkingSign).valid);
    Rig stale;
    stale.step(10);
    stale.observation.detectionAgeMs = stale.settings.detectionTimeoutMs + 1;
    assert(!stale.step(10).valid);
    Rig startup;
    startup.observation.nowMs = 1;
    assert(startup.controller.update(startup.observation).speed == 0);
    startup.observation.nowMs += startup.settings.startupTimeoutMs + 1;
    assert(!startup.controller.update(startup.observation).valid);
    Rig invalidRoad;
    invalidRoad.observation.trackValid = invalidRoad.observation.roadVisible = false;
    assert(!invalidRoad.confirm(ParkingSign).valid);
    bool invalid = false;
    try { Settings::read({{"enabled",true},{"laps",1}}); } catch (const std::invalid_argument &) { invalid = true; }
    assert(invalid);
    std::cout << "PASS: parking entry/hold/reverse/exit, gate bypass, fresh confirmations, green bypass, obstacles, laps, signal stop, timeouts\n";
}
