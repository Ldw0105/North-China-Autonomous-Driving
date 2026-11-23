#include "../include/yolo_postprocess.hpp"
#include "../include/competition_vision.hpp"
#include "../include/competition_entry_path.hpp"
#include <cassert>
#include <filesystem>
#include <limits>

int main() {
    using namespace competition;
    cv::Mat image(480,640,CV_8UC3,cv::Scalar(10,20,30));
    Letterbox geometry{};
    const auto blob = makeYoloBlob(image, geometry);
    assert(geometry.width == 640 && geometry.height == 480 && geometry.left == 0 && geometry.top == 80);
    assert(std::abs(blob.ptr<float>()[100 * 640 + 10] - 30 / 255.0f) < 1e-6);
    assert(std::abs(blob.ptr<float>()[10] - 114 / 255.0f) < 1e-6);
    // A true mono camera must reuse the RGB model without changing its weights.
    cv::Mat gray(480,640,CV_8UC1,cv::Scalar(77));
    Letterbox grayGeometry{};
    const auto grayBlob = makeYoloBlob(gray, grayGeometry);
    assert(grayBlob.dims == 4 && grayBlob.size[1] == 3);
    for(int channel=0;channel<3;++channel) {
        const float *plane=grayBlob.ptr<float>()+channel*640*640;
        assert(std::abs(plane[100*640+10]-77/255.0f)<1e-6);
        assert(std::abs(plane[10]-114/255.0f)<1e-6);
    }
    constexpr size_t count = 8;
    std::vector<float> raw(18 * count, 0);
    auto box = [&](int index, int cls, float x, float y, float w, float h, float score) {
        raw[index]=x; raw[count+index]=y; raw[2*count+index]=w; raw[3*count+index]=h;
        raw[(4+cls)*count+index]=score;
    };
    box(0, ParkingSign, 320, 320, 100, 120, .9f);
    box(1, ParkingSign, 320, 320, 100, 120, .8f); // suppressed same class
    box(2, Pedestrian, 320, 320, 100, 120, .8f); // kept different class
    box(3, GateClosed, 200, 200, 100, 120, .99f); // unsupported
    box(4, GateOpen, 200, 200, 100, 120, .99f);
    box(5, GatePartial, 200, 200, 100, 120, .99f);
    box(6, Cone, std::numeric_limits<float>::quiet_NaN(), 200, 20, 30, .9f);
    box(7, Cone, 200, 200, -20, 30, .9f);
    const auto results = decodeYolo(raw.data(),count,geometry,image.size(),.25f,.45f);
    assert(results.size() == 2);
    assert(results[0].type == ParkingSign && results[0].x == 135 && results[0].y == 90);
    assert(results[0].width == 50 && results[0].height == 60);
    assert(results[1].type == Pedestrian);
    Standard track;
    Settings settings;
    Observation blank;
    observeGeometry(cv::Mat(240,320,CV_8UC3,cv::Scalar(0,0,0)),track,settings,blank);
    assert(!blank.roadVisible && !blank.bayVisible && !blank.exitVisible);
    cv::Mat bay(240,320,CV_8UC3,cv::Scalar(0,0,0));
    cv::line(bay,{190,110},{300,145},{255,255,255},5);
    cv::line(bay,{190,180},{300,215},{255,255,255},5);
    Observation arrow;
    observeGeometry(bay,track,settings,arrow);
    assert(!arrow.bayVisible); // parallel paint without an outer bay edge
    cv::line(bay,{300,90},{300,235},{255,255,255},5);
    Observation candidate;
    observeGeometry(bay,track,settings,candidate);
    assert(candidate.roadVisible && candidate.bayVisible);

    // Actual stationary parking-entry frame: the old Hough-only gate rejected
    // this image despite a complete right boundary and a valid tracking path.
    const auto project = std::filesystem::path(__FILE__).parent_path().parent_path();
    // Real side bay: its long border slopes ~1.8 and a divider slopes ~0.11.
    // The old image-vertical/0.15 gates rejected every frame of this run.
    auto realBay=cv::imread((project/"tests/fixtures/parking_bay_context_f145_20261020.jpg").string());
    assert(!realBay.empty());cv::resize(realBay,realBay,{320,240});
    Settings rightBay;rightBay.baySide=-1;
    Observation realBayEvidence;observeGeometry(realBay,track,rightBay,realBayEvidence);
    assert(realBayEvidence.bayVisible);
    cv::Mat leftBay;cv::flip(realBay,leftBay,1);
    Settings leftBaySettings;leftBaySettings.baySide=1;
    Observation leftBayEvidence;observeGeometry(leftBay,track,leftBaySettings,leftBayEvidence);
    assert(leftBayEvidence.bayVisible);
    for(int n:{1,35,105}) {
        auto ordinary=cv::imread((project/"tests/fixtures"/
            ("parking_bay_context_f"+std::to_string(n)+"_20261020.jpg")).string());
        assert(!ordinary.empty());cv::resize(ordinary,ordinary,{320,240});
        Observation noBay;observeGeometry(ordinary,track,rightBay,noBay);
        assert(!noBay.bayVisible);
    }
    std::ifstream configFile(project / "param/config_competition_2026.json");
    nlohmann::json configJson; configFile >> configJson;
    Config entryConfig = configJson.get<Config>();
    entryConfig.enAI = entryConfig.track_prefer_right = false;
    Standard entryTrack(entryConfig);
    const auto entryImage = cv::imread((project / "tests/fixtures/parking_entry_single_boundary_20261018.png").string());
    assert(!entryImage.empty());
    std::vector<PredictResult> noDetections;
    const auto entryResult = entryTrack.run(entryImage.clone(), noDetections, 0);
    assert(entryResult.track_valid && entryTrack.pointsEdgeLeft_size == 0);
    assert(entryTrack.pointsEdgeRight_size >= 60);
    Observation entry;
    entry.trackValid = entryResult.track_valid;
    entry.trackSpeed = entryResult.speed; entry.trackServo = entryResult.pwm;
    observeGeometry(entryImage, entryTrack, settings, entry);
    entry.entryPath = planParkingEntry(entryImage,entryTrack,settings.entrySide).observation;
    assert(entry.roadVisible);
    Controller entryController(settings);
    entry.detections = {{ParkingSign, classNames[ParkingSign], .95f, 287, 73, 33, 48}};
    Decision entryDecision;
    for (int i = 1; i <= settings.confirm; ++i) {
        entry.nowMs = i * 100; entry.detectionSequence = i;
        entryDecision = entryController.update(entry);
    }
    assert(entryDecision.state == "parking_enter" && entryDecision.valid && entryDecision.servo > 3840);
    Observation unsupported;
    observeGeometry(entryImage, entryTrack, settings, unsupported);
    assert(!unsupported.roadVisible); // same ambiguous image without a valid tracking path
    Observation blankAfterEntry;
    blankAfterEntry.trackValid = true;
    observeGeometry(cv::Mat(240,320,CV_8UC3,cv::Scalar(0,0,0)),entryTrack,settings,blankAfterEntry);
    assert(!blankAfterEntry.roadVisible); // old geometry cannot authorize a featureless new frame
    // A second actual camera frame reproduces the left-only rejection. Keep
    // obstacle-clearance bounds invalid while recognizing the visible border.
    const auto leftImage = cv::imread((project / "tests/fixtures/parking_entry_left_boundary_20261018.png").string());
    assert(!leftImage.empty());
    Standard leftTrack(entryConfig);
    const auto leftResult = leftTrack.run(leftImage.clone(), noDetections, 0);
    assert(leftResult.track_valid && leftTrack.pointsEdgeLeft_size >= 60 && leftTrack.pointsEdgeRight_size == 0);
    Observation leftObservation;
    leftObservation.trackValid = leftResult.track_valid;
    observeGeometry(leftImage, leftTrack, settings, leftObservation);
    assert(leftObservation.roadVisible);
    assert(leftObservation.laneLeft == -1 && leftObservation.laneRight == -1);
    // This actual frame has no raw borders despite the old tracker supplying
    // a center path. It must still be rejected by the maneuver road gate.
    const auto missingImage = cv::imread((project / "tests/fixtures/parking_entry_missing_boundaries_20261018.png").string());
    assert(!missingImage.empty());
    Standard missingTrack(entryConfig);
    const auto missingResult = missingTrack.run(missingImage.clone(), noDetections, 0);
    assert(missingTrack.pointsEdgeLeft_size == 0 && missingTrack.pointsEdgeRight_size == 0);
    Observation missingObservation;
    missingObservation.trackValid = missingResult.track_valid;
    observeGeometry(missingImage, missingTrack, settings, missingObservation);
    assert(!missingObservation.roadVisible);
    std::cout << "PASS: RGB/letterbox, raw YOLO decoding, class-aware NMS, gate filtering, blank/oblique bay geometry, real single-boundary parking entry\n";
}
