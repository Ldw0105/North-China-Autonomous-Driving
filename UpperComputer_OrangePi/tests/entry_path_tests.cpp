#include "../include/competition_entry_path.hpp"
#include "../include/serial_config.hpp"
#include <cassert>
#include <fstream>
#include <filesystem>
#include <iostream>
using namespace competition;
int main() {
    const auto project = std::filesystem::path(__FILE__).parent_path().parent_path();
    std::ifstream input(project / "param/config_competition_2026.json");
    nlohmann::json json; input >> json;
    Config config = json.get<Config>();
    config.enAI = config.track_prefer_right = false;
    std::vector<PredictResult> empty;
    // A fork with a broad connected opening must select opposite branches.
    cv::Mat fork(240,320,CV_8UC3,cv::Scalar(255,255,255));
    std::vector<cv::Point> polygon{{65,239},{255,239},{215,145},{319,90},{319,45},{0,45},{0,90},{105,145}};
    cv::fillPoly(fork,std::vector<std::vector<cv::Point>>{polygon},{0,0,0});
    Standard track(config);
    track.run(fork.clone(),empty,0);
    const auto left = planParkingEntry(fork,track,1), right = planParkingEntry(fork,track,-1);
    assert(left.observation.valid && right.observation.valid);
    assert(left.center.back().x < right.center.back().x);
    assert(left.observation.servo > 3840 && right.observation.servo < 3840);
    for (int value : {0,255})
        assert(!planParkingEntry(cv::Mat(240,320,CV_8UC3,cv::Scalar(value,value,value)),track,1).observation.valid);
    // A disconnected painted island cannot become a reachable goal.
    auto disconnected = fork.clone();
    cv::rectangle(disconnected,{0,145,320,15},{255,255,255},-1);
    assert(!planParkingEntry(disconnected,track,1).observation.valid);
    cv::Mat mirror; cv::flip(fork,mirror,1);
    const auto mirrored = planParkingEntry(mirror,track,-1);
    assert(mirrored.observation.valid && mirrored.observation.servo < 3840);
    assert(left.center.size() == mirrored.center.size());
    for (size_t i = 0; i < left.center.size(); ++i)
        assert(std::abs(left.center[i].x + mirrored.center[i].x - 319) <= 2);
    // Actual entry and old failed handover images must produce current paths,
    // while the one-border turning view must never authorize normal takeover.
    for (const char *name : {"parking_branch_start_20261018.jpg","parking_branch_handover_20261018.jpg"}) {
        auto actual = cv::imread((project / "tests/fixtures" / name).string());
        cv::resize(actual,actual,{320,240});
        Standard actualTrack(config); actualTrack.run(actual.clone(),empty,0);
        const auto actualPath = planParkingEntry(actual,actualTrack,1);
        assert(actualPath.observation.valid);
        if (std::string(name).find("handover") != std::string::npos)
            assert(!actualPath.observation.aligned);
        else assert(actualPath.observation.servo > 3840);
    }

    // User-annotated first frame: the left exit is horizontal and below the
    // island. The continuation goes above/right of it. They are distinct
    // destinations and must be planned in separately closed corridors.
    auto first=cv::imread((project/"tests/fixtures/parking_junction_choice_first_20261020.jpg").string());
    cv::resize(first,first,{320,240});
    Standard firstTrack(config); firstTrack.run(first.clone(),empty,0);
    const auto choices=planBranchRoutes(first,firstTrack,1);
    assert(choices.splitDetected && choices.lowerBoundaryVisible);
    assert(choices.turn.observation.valid && choices.straight.observation.valid);
    assert(choices.turn.center.back().x<=2 && choices.turn.center.back().y>choices.islandTip.y+20);
    assert(choices.straight.center.back().y<choices.islandTip.y);
    assert(choices.straight.center.back().x>choices.islandTip.x);
    assert(choices.turn.center.front()==choices.straight.center.front());
    assert(!choices.straightRoad.at<unsigned char>(choices.turnExit));
    assert(!choices.turnRoad.at<unsigned char>(choices.straightExit));
    Observation separateEvidence;
    observeBranchRoutes(choices,1,separateEvidence);
    assert(separateEvidence.roadVisible && !separateEvidence.trackValid);
    for(const auto &item:std::vector<std::pair<EntryPath,cv::Mat>>{{choices.turn,choices.turnRoad},{choices.straight,choices.straightRoad}}) {
        for(size_t i=1;i<item.first.center.size();++i) {
            assert(branch_detail::safeSegment(item.second,item.first.center[i-1],item.first.center[i]));
            assert(branch_detail::safeSegment(choices.road,item.first.center[i-1],item.first.center[i]));
        }
    }
    const auto turnEnd=choices.turn.center.back()-choices.turn.center[choices.turn.center.size()-4];
    assert(turnEnd.x<0 && std::abs(turnEnd.y)<6);
    // Changing the ordinary follower's scan row cannot change branch geometry.
    firstTrack.rowCutBottom=90; firstTrack.run(first.clone(),empty,0);
    assert(planBranchRoutes(first,firstTrack,1).turn.center==choices.turn.center);
    cv::Mat mirroredFirst; cv::flip(first,mirroredFirst,1);
    const auto rightChoices=planBranchRoutes(mirroredFirst,firstTrack,-1);
    assert(rightChoices.turn.observation.valid && rightChoices.straight.observation.valid);
    assert(rightChoices.turn.center.size()==choices.turn.center.size());
    for(size_t i=0;i<choices.turn.center.size();++i)
        assert(rightChoices.turn.center[i]==cv::Point(319-choices.turn.center[i].x,choices.turn.center[i].y));
    auto closed=first.clone(); cv::rectangle(closed,{0,25,22,195},{255,255,255},-1);
    const auto missingChoice=planBranchRoutes(closed,firstTrack,1);
    assert(missingChoice.turn.observation.singleCorridor);

    const auto settings = Settings::read(json.at("competition"));
    auto observation = [] {
        Observation o; o.detectionSequence = 1; o.trackValid = o.roadVisible = true;
        o.trackSpeed = 16; o.trackServo = 3840; o.entryPath = {true,false,4490};
        o.laneLeft = 30; o.laneRight = 290; return o;
    };
    auto start = [&](Controller &controller, Observation &o) {
        for (int i = 0; i < settings.confirm; ++i) {
            ++o.detectionSequence; o.nowMs += 100;
            o.detections = {{ParkingSign,classNames[ParkingSign],.95f,240,80,40,50}};
            controller.update(o);
        }
        o.detections.clear();
    };
    Controller pending(settings); auto o = observation(); start(pending,o);
    // The recorded failure's opposite ordinary proposal cannot take over just
    // because the previous fixed turn duration expired.
    o.trackServo = 3000;
    Decision d;
    int previous = 3840 + settings.entrySlewPerSecond/10;
    for (int i = 0; i < 25; ++i) {
        o.nowMs += 50; d = pending.update(o);
        assert(d.state == "parking_enter" && d.valid && d.servo > 3840);
        assert(std::abs(d.servo-previous) <= (settings.entrySlewPerSecond+19)/20); previous = d.servo;
    }
    // A single matching frame cannot hand off; a mismatch clears confirmation.
    o.entryPath = {true,true,3840}; o.trackServo = 3840;
    o.nowMs += 50; assert(pending.update(o).state == "parking_enter");
    o.entryPath.aligned = false; o.nowMs += 50; pending.update(o);
    assert(pending.entryAlignmentFrames() == 0);
    o.entryPath.aligned = true;
    for (int i = 0; i < settings.entryConfirmFrames; ++i) { o.nowMs += 50; d = pending.update(o); }
    assert(d.state == "parking_entry_handover");
    // An alignment loss during blending returns to entry, not ordinary tracking.
    o.entryPath.aligned = false; o.nowMs += 50;
    assert(pending.update(o).state == "parking_enter");
    o.nowMs = 300 + settings.entryTimeoutMs;
    d = pending.update(o);
    assert(!d.valid && d.speed == 0 && d.error == "parking entry alignment timeout");
    o.nowMs += 10; o.entryPath.aligned = true;
    assert(pending.update(o).state == "fault");
    Controller missing(settings); auto lost = observation(); start(missing,lost);
    lost.entryPath.valid = false; lost.nowMs += 50;
    d = missing.update(lost);
    assert(!d.valid && d.speed == 0 && d.error == "parking entry path unavailable");
    Controller noTurn(settings); auto straight = observation();
    straight.entryPath = {true,true,3840}; start(noTurn,straight);
    for (int i = 0; i < 35; ++i) {
        straight.nowMs += 50; d = noTurn.update(straight);
        assert(d.state == "parking_enter"); // a straight corridor never proves a completed left entry
    }
    // The real car has turned into the lot by F71, but has NOT aligned. Its
    // near border resembles another island; applying a new cap loses F74.
    // Keep the initial separate routes, then follow the selected corridor
    // only after a turn command and three direction-consistent current views.
    Standard progressTrack(config); Controller progress(settings);
    Observation progressObs;progressObs.detectionAgeMs=0;progressObs.trackSpeed=12;
    int step=0;
    for(int n:{53,53,53,66,69,71,72,73,74}) {
        auto im=cv::imread((project/"tests/fixtures"/
            ("parking_turn_progress_f"+std::to_string(n)+"_20261020.jpg")).string());
        assert(!im.empty());cv::resize(im,im,{320,240});
        const auto ordinary=progressTrack.run(im.clone(),empty,0);
        progressObs.nowMs=100*(++step);progressObs.detectionSequence=step;
        progressObs.trackValid=ordinary.track_valid;progressObs.trackServo=ordinary.pwm;
        progressObs.roadVisible=true;
        progressObs.detections=step<=3?std::vector<PredictResult>{{ParkingSign,classNames[ParkingSign],.95f,240,90,40,50}}:empty;
        const auto candidates=planTaskBranchRoutes(im,progressTrack,settings,progress,progressObs);
        if(n==66 || n==69) {
            assert(!candidates.turn.observation.acquiredCorridor);
            assert(candidates.turn.observation.servo>3840); // never follow the opposite main-road curve
        }
        if(n==71 || n==72)assert(!candidates.turn.observation.acquiredCorridor);
        if(n>=73) {
            assert(candidates.turn.observation.acquiredCorridor);
            assert(candidates.turn.observation.valid && candidates.turn.observation.servo>3840);
            assert(candidates.turnDivider.empty());
            for(size_t i=1;i<candidates.turn.center.size();++i)
                assert(branch_detail::safeSegment(candidates.road,candidates.turn.center[i-1],candidates.turn.center[i]));
        }
        const auto next=progress.update(progressObs);
        if(step>=3)assert(next.valid && next.state=="parking_enter");
        if(n==74)assert(progress.followingEntryCorridor() && !candidates.turn.observation.aligned);
    }
    // Even after acquiring the corridor, an actually missing road still stops.
    progressObs.nowMs+=50;progressObs.entryPath.valid=false;progressObs.roadVisible=false;
    assert(!progress.update(progressObs).valid);
    std::cout << "PASS: separate lateral/forward destinations, virtual corridor closures, in-road segments, mirrored choices, scan-row independence, disconnected/blank rejection, timed steering slew, stable handover and latched stop\n";
}
