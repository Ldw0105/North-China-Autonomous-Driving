#include "../track/standard/standard.h"
#include "../include/track_guard.hpp"
#include "../include/competition_vision.hpp"
#include <filesystem>
#include <cassert>

static cv::Mat road(int shift, bool blue = true) {
    cv::Mat image(240, 320, CV_8UC3, cv::Scalar(245, 245, 245));
    const cv::Scalar boundary = blue ? cv::Scalar(85, 25, 10) : cv::Scalar(0, 0, 0);
    cv::line(image, {110 + shift, 40}, {35 + shift, 239}, boundary, 10);
    cv::line(image, {210 + shift, 40}, {285 + shift, 239}, boundary, 10);
    return image;
}

int main() {
    // Time-based steering: the same physical ramp must have the same damping
    // at 15 and 120 fps, and match the old filter at its reference cadence.
    General slow, fast, legacy, reference;
    slow.steeringReferenceFps=fast.steeringReferenceFps=reference.steeringReferenceFps=15;
    slow.frameIntervalSeconds=reference.frameIntervalSeconds=1.0f/15;
    fast.frameIntervalSeconds=1.0f/120;
    for(int i=1;i<=15;++i) {
        const float slowOut=slow.pid_realize_a(float(i),0,1.5f,.9f);
        float fastOut=0;
        for(int j=1;j<=8;++j)fastOut=fast.pid_realize_a(i-1+j/8.0f,0,1.5f,.9f);
        assert(std::abs(slowOut-fastOut)<1e-4);
        assert(std::abs(legacy.pid_realize_a(float(i),0,1.5f,.9f)-
                        reference.pid_realize_a(float(i),0,1.5f,.9f))<1e-5);
    }
    std::ifstream file("param/config_track.json");
    nlohmann::json json;
    file >> json;
    Config config = json.get<Config>();
    // Legacy configurations keep the original light road default.
    auto legacyJson = json;
    legacyJson.erase("track_dark_surface");
    legacyJson.erase("track_prefer_right");
    assert(!legacyJson.get<Config>().track_dark_surface);
    assert(!legacyJson.get<Config>().track_prefer_right);
    config.track_dark_surface = false;
    config.track_prefer_right = false;
    std::vector<PredictResult> predictions;
    Standard track(config);
    auto centered = track.run(road(0), predictions, 0);
    assert(centered.track_valid && centered.speed > 0);
    assert(!track.t_left_CenterEdge.empty() && !track.t_right_CenterEdge.empty());
    assert(std::abs(centered.pwm - PWMSERVOMID) < 150);
    assert(track.trackState == Standard::TRACK_BOTH);
    // Unequal boundary lengths and sampling still describe a known centered road.
    Standard unequal(config);
    for (int y = 210; y >= 40; y -= 2) unequal.t_pointsEdgeLeft.emplace_back(80, y);
    for (int y = 180; y >= 60; y -= 7) unequal.t_pointsEdgeRight.emplace_back(240, y);
    unequal.t_both_CenterEdge = General::bilateralCenter(unequal.t_pointsEdgeLeft, unequal.t_pointsEdgeRight, 240);
    assert(unequal.t_both_CenterEdge.size() >= 6);
    for (const auto &point : unequal.t_both_CenterEdge)
        assert(point.x == 160 && point.y >= 61 && point.y <= 180);
    unequal.t_pointsEdgeRight = {{240, 20}, {240, 30}};
    unequal.t_both_CenterEdge = General::bilateralCenter(unequal.t_pointsEdgeLeft, unequal.t_pointsEdgeRight, 240);
    assert(unequal.t_both_CenterEdge.empty()); // no shared distance interval
    unequal.t_pointsEdgeRight = {{70, 210}, {70, 40}};
    unequal.t_both_CenterEdge = General::bilateralCenter(unequal.t_pointsEdgeLeft, unequal.t_pointsEdgeRight, 240);
    assert(unequal.t_both_CenterEdge.empty()); // crossed boundaries
    General calibrated;
    const std::array<cv::Point2f, 4> cameraQuad{{{80,60}, {240,60}, {20,200}, {300,200}}};
    const std::array<cv::Point2f, 4> planeQuad{{{110,80}, {210,80}, {110,200}, {210,200}}};
    calibrated.setPerspective(cameraQuad, planeQuad);
    for (size_t i = 0; i < 4; ++i) {
        int x, y, rx, ry;
        assert(calibrated.transf(x, y, int(cameraQuad[i].x), int(cameraQuad[i].y)));
        assert(std::abs(x-planeQuad[i].x) <= 1 && std::abs(y-planeQuad[i].y) <= 1);
        assert(calibrated.Reverse_transf(rx, ry, int(planeQuad[i].x), int(planeQuad[i].y)));
        assert(std::abs(rx-cameraQuad[i].x) <= 1 && std::abs(ry-cameraQuad[i].y) <= 1);
    }
    bool rejectedCalibration = false;
    try { calibrated.setPerspective({{{20,20}, {40,40}, {60,60}, {80,80}}}, planeQuad); }
    catch (const std::invalid_argument &) { rejectedCalibration = true; }
    assert(rejectedCalibration);
    Standard left(config), right(config);
    auto leftResult = left.run(road(-25), predictions, 0);
    auto rightResult = right.run(road(25), predictions, 0);
    assert(leftResult.track_valid && rightResult.track_valid);
    assert(leftResult.pwm > PWMSERVOMID && rightResult.pwm < PWMSERVOMID);
    auto blank = track.run(cv::Mat(240, 320, CV_8UC3, cv::Scalar(255, 255, 255)), predictions, 0);
    assert(!blank.track_valid && blank.speed == 0);
    auto dark = track.run(cv::Mat(240, 320, CV_8UC3, cv::Scalar(0, 0, 0)), predictions, 0);
    assert(!dark.track_valid && dark.speed == 0);
    Standard black(config);
    assert(black.run(road(0, false), predictions, 0).track_valid);
    assert(!track.run(cv::Mat(), predictions, 0).track_valid);
    assert(!track.run(cv::Mat(480, 640, CV_8UC3), predictions, 0).track_valid);
    // Follow a curved corridor, rather than just a translated straight line.
    cv::Mat curved(240, 320, CV_8UC3, cv::Scalar(245, 245, 245));
    std::vector<cv::Point> curveLeft, curveRight;
    for (int y = 40; y < 240; ++y) {
        const double distance = (239.0 - y) / 199.0;
        const int bend = int(35 * distance * distance);
        curveLeft.emplace_back(int(35 + 75 * distance) + bend, y);
        curveRight.emplace_back(int(285 - 75 * distance) + bend, y);
    }
    cv::polylines(curved, curveLeft, false, {85, 25, 10}, 10);
    cv::polylines(curved, curveRight, false, {85, 25, 10}, 10);
    Standard curve(config);
    assert(curve.run(curved, predictions, 0).track_valid);
    // Black floor/white edges must preserve steering direction and stop on loss.
    Config darkConfig = config;
    darkConfig.track_dark_surface = true;
    assert(nlohmann::json(darkConfig).get<Config>().track_dark_surface);
    auto inverted = [](const cv::Mat &input) {
        cv::Mat output;
        cv::bitwise_not(input, output);
        return output;
    };
    Standard darkCentered(darkConfig), darkLeft(darkConfig), darkRight(darkConfig), darkCurve(darkConfig);
    const auto darkResult = darkCentered.run(inverted(road(0, false)), predictions, 0);
    assert(darkResult.track_valid && darkCentered.trackState == Standard::TRACK_BOTH);
    assert(darkCentered.pointsEdgeLeft_size > 0 && darkCentered.pointsEdgeRight_size > 0);
    assert(std::abs(darkResult.pwm - PWMSERVOMID) < 150);
    const auto darkLeftResult = darkLeft.run(inverted(road(-25, false)), predictions, 0);
    const auto darkRightResult = darkRight.run(inverted(road(25, false)), predictions, 0);
    assert(darkLeftResult.track_valid && darkRightResult.track_valid);
    assert(darkLeftResult.pwm > PWMSERVOMID && darkRightResult.pwm < PWMSERVOMID);
    assert(darkCurve.run(inverted(curved), predictions, 0).track_valid);
    Config rightConfig = darkConfig;
    rightConfig.track_prefer_right = true;
    assert(nlohmann::json(rightConfig).get<Config>().track_prefer_right);
    Standard preferRight(rightConfig);
    assert(preferRight.run(inverted(road(0, false)), predictions, 0).track_valid);
    assert(preferRight.trackState == Standard::TRACK_BOTH);
    cv::Mat opening(240,320,CV_8UC3,cv::Scalar(0,0,0));
    cv::line(opening,{60,239},{-30,80},{255,255,255},10);
    cv::line(opening,{285,239},{210,40},{255,255,255},10);
    assert(preferRight.run(opening, predictions, 0).track_valid);
    assert(preferRight.pointsEdgeLeft_size * 4 < preferRight.pointsEdgeRight_size * 3);
    assert(preferRight.trackState == Standard::TRACK_RIGHT);
    assert(preferRight.t_CenterEdge.size() >= 6);
    // Selected centers are resampled later; compare their geometry, not indices.
    for (const auto &point : preferRight.t_CenterEdge) {
        double nearest = 1e9;
        for (size_t i = 1; i < preferRight.t_right_CenterEdge.size(); ++i) {
            const auto &a = preferRight.t_right_CenterEdge[i-1];
            const auto &b = preferRight.t_right_CenterEdge[i];
            const double dx = b.x-a.x, dy = b.y-a.y;
            const double length2 = dx*dx + dy*dy;
            const double u = length2 ? std::clamp(((point.x-a.x)*dx+(point.y-a.y)*dy)/length2,0.0,1.0) : 0;
            nearest = std::min(nearest,std::hypot(point.x-a.x-u*dx,point.y-a.y-u*dy));
        }
        assert(nearest <= 2.5);
    }
    cv::Mat leftOnly = inverted(road(0, false));
    cv::line(leftOnly, {210,40}, {285,239}, {0,0,0}, 20);
    Standard rightMissing(rightConfig);
    assert(rightMissing.run(leftOnly, predictions, 0).track_valid);
    assert(rightMissing.trackState == Standard::TRACK_LEFT);
    const auto rightLost = preferRight.run(cv::Mat(240,320,CV_8UC3,cv::Scalar(0,0,0)), predictions, 0);
    assert(!rightLost.track_valid && rightLost.speed == 0);
    // Printed arrows and zebra stripes must not replace either road boundary,
    // including a stripe that covers the initial seed and exits at the bottom.
    for (int shift : {-20, 0, 20}) {
        for (int top : {140, 170, 200, 225}) {
            cv::Mat marked = inverted(road(shift, false));
            cv::arrowedLine(marked, {160 + shift, 125}, {160 + shift, 80},
                            {255, 255, 255}, 8, cv::LINE_8, 0, .35);
            for (int x = 100; x <= 220; x += 30)
                cv::rectangle(marked, {x + shift, top, 12, std::min(45, 240 - top)},
                              {255, 255, 255}, -1);
            Standard markedTrack(darkConfig);
            const auto result = markedTrack.run(marked, predictions, 0);
            assert(result.track_valid && markedTrack.trackState == Standard::TRACK_BOTH);
            assert(markedTrack.pointsEdgeLeft_size > 100 && markedTrack.pointsEdgeRight_size > 100);
            if (shift < 0) assert(result.pwm > PWMSERVOMID);
            if (shift > 0) assert(result.pwm < PWMSERVOMID);
        }
    }
    // Removing isolated paint must never invent a road when no borders exist.
    cv::Mat arrowOnly(240, 320, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::arrowedLine(arrowOnly, {160, 200}, {160, 140}, {255, 255, 255}, 10);
    Standard noBorders(darkConfig);
    const auto noRoad = noBorders.run(arrowOnly, predictions, 0);
    assert(!noRoad.track_valid && noRoad.speed == 0);
    for (int brightness : {0, 255}) {
        const auto lost = darkCentered.run(cv::Mat(240, 320, CV_8UC3,
            cv::Scalar(brightness, brightness, brightness)), predictions, 0);
        assert(!lost.track_valid && lost.speed == 0);
    }
    cv::RNG random(20261006);
    for (int i = 0; i < 100; ++i) {
        cv::Mat occluded = road(random.uniform(-30, 31));
        const int y = random.uniform(80, 220);
        cv::rectangle(occluded, {0, y, 320, random.uniform(1, 20)},
                      i % 2 ? cv::Scalar(255, 255, 255) : cv::Scalar(0, 0, 0), -1);
        const auto result = track.run(occluded, predictions, 0);
        assert(std::isfinite(result.speed));
        if (!result.track_valid) assert(result.speed == 0);
    }
    auto start = TrackGuard::Clock::now();
    TrackGuard guard;
    for (int i = 0; i < 4; ++i) assert(!guard.observe(true, start, start));
    assert(guard.observe(true, start, start));
    assert(!guard.observe(false, start, start) && guard.faulted());
    assert(!guard.observe(true, start, start));
    TrackGuard stale;
    assert(!stale.observe(true, start, start + std::chrono::milliseconds(151)));
    assert(stale.faulted());
    TrackGuard stalled;
    for (int i = 0; i < 5; ++i) stalled.observe(true, start, start);
    assert(!stalled.fresh(start + std::chrono::milliseconds(151)) && stalled.faulted());
    config.elem_order.clear();
    Standard empty(config);
    assert(!empty.run(road(0), predictions, 0).track_valid && empty.Stop_flag);
    const auto project=std::filesystem::path(__FILE__).parent_path().parent_path();
    std::ifstream competitionFile(project/"param/config_competition_2026.json");
    nlohmann::json competitionJson;competitionFile>>competitionJson;
    auto competitionConfig=competitionJson.get<Config>();
    competitionConfig.enAI=competitionConfig.debug=competitionConfig.saveImg=competitionConfig.en_show=false;
    const auto settings=competition::Settings::read(competitionJson.at("competition"));
    Standard recordedCurve(competitionConfig);
    for(int frame : {55,57,59,61,66}) {
        auto image=cv::imread((project/("tests/fixtures/first_curve_f"+std::to_string(frame)+"_20261020.jpg")).string());
        assert(!image.empty());cv::resize(image,image,{320,240});
        auto result=recordedCurve.run(image.clone(),predictions,0);
        assert(result.track_valid);
        competition::Observation o;o.trackValid=true;o.trackServo=result.pwm;
        competition::observeGeometry(image,recordedCurve,settings,o);
        if(frame==55 || frame==57) {
            assert(o.curvePreviewValid && o.curveApproach && o.curveLeadAngle>2);
            assert(o.curvePreviewServo>o.trackServo && o.curvePreviewServo<=4700);
        }
        if(frame==66)assert(o.curvePreviewValid && o.curveApproach); // one visible border is sufficient
        if(frame==61)assert(o.curveBoundaryConflict && o.curvePreviewServo>3840);
    }
    float unseenAngle=0;cv::Point unseenTarget;
    recordedCurve.t_CenterEdge={{160,228},{160,220},{160,210}};
    assert(!recordedCurve.previewSteering(.85,unseenAngle,unseenTarget));
    std::cout << "PASS: light/dark roads, arrows/zebra stripes, bilateral centers, left/right response, blank frames, stale/blocked camera and latched stop\n";
}
