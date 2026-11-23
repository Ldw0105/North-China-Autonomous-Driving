#include "../include/runtime_config.hpp"
#include "../include/run_diagnostics.hpp"
#include "../include/competition_controller.hpp"
#include "../include/capture_time.hpp"
#include "../include/track_guard.hpp"
#include <cassert>
#include <fstream>
#include <iostream>
#include <filesystem>

int main() {
    using nlohmann::json;
    using Clock=icar_runtime::CaptureTime::Clock;
    const auto at=[](int ms){return Clock::time_point(std::chrono::milliseconds(ms));};
    icar_runtime::CaptureTime captureTime(2);
    assert(captureTime.observe(1000,at(990),at(1020))==at(1000));
    // Queued stale data cannot become fresh merely because read() returned now.
    const auto staleCapture=captureTime.observe(1008,at(1180),at(1185));
    TrackGuard cameraGuard(1,150);
    assert(!cameraGuard.observe(true,staleCapture,at(1185)) && cameraGuard.faulted());
    bool backwards=false;
    try {captureTime.observe(1007,at(1190),at(1195));}
    catch(const std::runtime_error &){backwards=true;}
    assert(backwards);
    icar_runtime::CaptureTime fallback(2);
    assert(fallback.observe(0,at(1000),at(1010))==at(1000));
    assert(fallback.observe(0,at(1060),at(1065))==at(1000));
    assert(fallback.observe(0,at(1120),at(1125))==at(1000));
    assert(fallback.observe(0,at(1180),at(1185))==at(1060));
    // Removing default expansion or silently accepting misspelled keys breaks this contract.
    const json raw={{"camera",{{"fps",30},{"fpps",10}}},{"competition",{{"enabled",false}}}};
    const json expanded={{"camera",{{"fps",30},{"width",640}}},{"competition",{{"enabled",false},{"laps",2}}}};
    auto checked=icar_runtime::inspectConfiguration(raw,expanded);
    assert(checked.at("effective_config").at("camera").at("width")==640);
    assert(checked.at("unknown_keys")==json::array({"camera.fpps"}));
    assert(checked.at("inactive_sections")==json::array({"competition","detector"}));
    assert(checked.at("valid")==false);
    const json oldBranch={{"competition",{{"enabled",true},{"branch_servo_offset",350}}}};
    const json effectiveBranch={{"competition",competition::Settings::read(oldBranch.at("competition")).toJson()}};
    const auto branchCheck=icar_runtime::inspectConfiguration(oldBranch,effectiveBranch);
    assert(branchCheck.at("valid")==true);
    assert(!branchCheck.at("effective_config").at("competition").contains("branch_servo_offset"));
    assert(branchCheck.at("inactive_keys")==json::array({"competition.branch_servo_offset (deprecated; use competition.branch.max_servo_offset)"}));
    const auto geometryCheck=icar_runtime::inspectConfiguration(
        {{"track_geometry",{{"pixels_per_metre",100}}}},
        {{"track_geometry",{{"pixels_per_metre",100}}}});
    assert(geometryCheck.at("unknown_keys")==json::array({"track_geometry.pixels_per_metre"}));
    const auto evidenceCheck=icar_runtime::inspectConfiguration(
        {{"track_geometry",{{"pixels_per_meter",100},{"evidence",{{"vehicle_centered",true},{"road_width_cm",45}}}}}},
        {{"track_geometry",{{"pixels_per_meter",100},{"evidence",{{"vehicle_centered",true},{"road_width_cm",45}}}}}});
    assert(evidenceCheck.at("valid")==true);
    const auto runtime=icar_runtime::RuntimeSettings::read(json::object());
    assert(runtime.camera.at("width")==640 && runtime.camera.at("rotate180")==false);
    assert(runtime.safety.at("frame_timeout_ms")==150);
    assert(runtime.detector.at("nms_iou")==.45f && runtime.detector.at("threads")==2);
    bool invalidCamera=false;
    try { icar_runtime::RuntimeSettings::read({{"camera",{{"width",640},{"height",640}}}}); }
    catch(const std::invalid_argument &) { invalidCamera=true; }
    assert(invalidCamera);
    // Motor-oriented feedback must be converted once into vehicle-forward units.
    MotionControlSettings settings;
    settings.encoderCountsPerMeter=1000; settings.calibrated=true;
    icar_serial::OdometrySnapshot telemetry;
    telemetry.received=true; telemetry.ageMs=150;
    telemetry.value.status=0x13; telemetry.value.countsPerMeter=1000;
    telemetry.value.distanceM=-1.25f; telemetry.value.speedMps=-.4f;
    auto motion=icar_runtime::vehicleMotion(telemetry,settings,true);
    assert(motion.valid && motion.ageMs==150 && motion.distanceM==1.25);
    assert(std::abs(motion.speedMps-.4f)<1e-6f);
    telemetry.ageMs=151;
    assert(!icar_runtime::vehicleMotion(telemetry,settings,true).valid);
    telemetry.ageMs=0; telemetry.value.status=0x17;
    assert(!icar_runtime::vehicleMotion(telemetry,settings,true).valid);
    telemetry.value.status=0x1b;
    assert(!icar_runtime::vehicleMotion(telemetry,settings,true).valid);
    telemetry.value.status=0x13; telemetry.value.countsPerMeter=500;
    assert(!icar_runtime::vehicleMotion(telemetry,settings,true).valid);
    telemetry.value.countsPerMeter=1000; settings.calibrated=false;
    assert(!icar_runtime::vehicleMotion(telemetry,settings,true).valid);
    SerialConfig mapping;
    mapping.motion_enabled=true; mapping.speed_scale=2; mapping.speed_limit_percent=20; mapping.motor_reverse=true;
    settings.mode="speed_mps";
    auto command=icar_runtime::mapRuntimeDemand(30,3840,mapping,settings);
    assert(command.speed==-30 && command.servo==830);
    settings.mode="pwm_percent";
    assert(icar_runtime::mapRuntimeDemand(30,3840,mapping,settings).speed==-20);
    const auto directory=std::filesystem::temp_directory_path()/"icar-runtime-diagnostics-tests";
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);
    icar_runtime::RunDiagnostics run;
    run.reportPath=(directory/"summary.json").string();
    run.tracePath=(directory/"trace.csv").string();
    run.detectionsPath=(directory/"missing"/"detections.jsonl").string();
    run.traceRows << "frame,valid\n1,1\n";
    run.summary["failure"]="inference failed";
    bool stopped=false, artifactSaved=false;
    const auto result=run.finalize([&]{stopped=true;},[&]{
        assert(stopped); artifactSaved=true;
        return json{{"status","saved"}};
    });
    assert(result==1 && stopped && artifactSaved);
    std::ifstream trace(run.tracePath); std::string rows((std::istreambuf_iterator<char>(trace)),{});
    assert(rows=="frame,valid\n1,1\n");
    std::ifstream report(run.reportPath); json summary; report>>summary;
    assert(summary.at("failure")=="inference failed");
    assert(summary.at("camera_recording").at("status")=="saved");
    assert(summary.at("diagnostic_errors").size()==1);
    assert(summary.at("diagnostic_errors")[0].at("artifact")=="detections_trace");
    std::filesystem::remove_all(directory);
    std::cout << "runtime_config_tests passed\n";
}
