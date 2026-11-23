#include "param/param.hpp"
#include "track/standard/standard.h"
#include "include/competition_entry_path.hpp"
#include "include/drive_session.hpp"
#include "include/serial_device.hpp"
#include "include/track_guard.hpp"
#include "include/track_output.hpp"
#include "include/competition_vision.hpp"
#include "include/camera_recording.hpp"
#include "include/live_preview.hpp"
#include "include/camera_image.hpp"
#include "include/capture_time.hpp"
#include "include/runtime_config.hpp"
#include "include/run_diagnostics.hpp"
#ifdef ICAR_ENABLE_YOLO
#include "include/yolo_detector.hpp"
#endif
#include <atomic>
#include <csignal>
#include <filesystem>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <thread>

using Clock = std::chrono::steady_clock;
namespace fs = std::filesystem;
static std::atomic<bool> interrupted{false};
static_assert(std::atomic<bool>::is_always_lock_free, "Signal flag must be lock-free");
static void onSignal(int) { interrupted.store(true); }

static std::string autoCamera() {
    std::vector<std::string> devices;
    const fs::path directory("/dev/v4l/by-id");
    if (fs::exists(directory)) {
        for (const auto &entry : fs::directory_iterator(directory)) {
            if (entry.path().filename().string().find("video-index0") != std::string::npos)
                devices.push_back(entry.path().string());
        }
    }
    if (devices.size() != 1)
        throw std::runtime_error("Need exactly one USB camera, or set camera.device explicitly");
    return devices.front();
}

static void validateCourse(const Config &config, bool competitionMode) {
    const auto size = config.elem_order.size();
    if (!size || config.speed_order.size() != size || config.aim_dis_n_order.size() != size ||
        config.aim_angle_p_order.size() != size || config.aim_angle_d_order.size() != size)
        throw std::invalid_argument("Course tables must be nonempty and have equal lengths");
    if (config.enAI != competitionMode)
        throw std::invalid_argument("Set enAI=true with competition.enabled=true, otherwise enAI=false");
    for (int element : config.elem_order)
        if (competitionMode ? element != -1 : element != -1 && element != 5 && element != 6)
            throw std::invalid_argument("Camera-only course elements: -1 ordinary, 5 ring, 6 cross");
    auto finiteRange = [](double value, double lower, double upper) {
        if (!std::isfinite(value) || value < lower || value > upper)
            throw std::invalid_argument("Invalid speed, gain or lookahead parameter");
    };
    for (double value : {double(config.speedHigh), double(config.speedLow),
                        double(config.speedRing), double(config.speedCross)})
        finiteRange(value, 0, 70);
    for (int speed : config.speed_order) finiteRange(speed, 0, 70);
    for (float distance : config.aim_dis_n_order) finiteRange(distance, 0.05, 2);
    finiteRange(config.aim_distance_far, 0.05, 2);
    finiteRange(config.aim_distance_ring, 0.05, 2);
    for (float gain : config.aim_angle_p_order) finiteRange(gain, 0, 10);
    for (float gain : config.aim_angle_d_order) finiteRange(gain, 0, 10);
}

static cv::Mat overlay(const cv::Mat &image, Standard &standard, bool valid,
                       const Tc264Command &command, const std::string &mode,bool speedMode=false) {
    cv::Mat drawn = image.clone();
    if (valid) {
        for (const auto &point : standard.pointsEdgeLeft)
            cv::circle(drawn, {point.x, point.y}, 1, {0, 0, 255}, -1);
        for (const auto &point : standard.pointsEdgeRight)
            cv::circle(drawn, {point.x, point.y}, 1, {255, 255, 0}, -1);
        for (const auto &point : standard.t_CenterEdge) {
            int x, y;
            if (standard.general.Reverse_transf(x, y, point.x, point.y))
                cv::circle(drawn, {x, y}, 1, {0, 255, 0}, -1);
        }
    }
    cv::putText(drawn, mode + (valid ? " TRACK" : " NO TRACK"), {4, 18},
                cv::FONT_HERSHEY_SIMPLEX, 0.45, valid ? cv::Scalar(0, 170, 0) : cv::Scalar(0, 0, 255));
    cv::putText(drawn, (speedMode?"DEMAND ":"PWM ") + std::to_string(command.speed) + " servo " +
                std::to_string(command.servo), {4, 36}, cv::FONT_HERSHEY_SIMPLEX, 0.4, {0, 120, 255});
    return drawn;
}

int main(int argc, char **argv) {
    icar_runtime::RunDiagnostics diagnostics;
    std::unique_ptr<OutputController> output;
    std::unique_ptr<CameraRecording> recording;
    icar_runtime::LivePreview preview;
    nlohmann::json competitionReportMetadata=nlohmann::json::object();
    unsigned frames=0, validFrames=0;
    const auto runStarted=Clock::now();
    // Preserve a requested report even if argument/config parsing fails first.
    for(int i=1;i+1<argc;++i)
        if(std::string(argv[i])=="--report")diagnostics.reportPath=argv[i+1];
    const auto recordRawMotion=[&](const icar_serial::OdometrySnapshot &telemetry) {
        auto &motion=diagnostics.summary["motion"];
        motion["raw_available"]=telemetry.received && (telemetry.value.status&1)!=0;
        motion["encoder_total_counts"]=telemetry.received?nlohmann::json(telemetry.value.totalCounts):nlohmann::json(nullptr);
        motion["encoder_sample_sequence"]=telemetry.received?nlohmann::json(telemetry.value.sampleSequence):nlohmann::json(nullptr);
        motion["encoder_uptime_ms"]=telemetry.received?nlohmann::json(telemetry.value.uptimeMs):nlohmann::json(nullptr);
        // Firmware appliedDuty is percent * 100 in motor orientation. Raw
        // telemetry remains useful for calibration even without valid m/s.
        motion["applied_pwm_percent_motor"]=telemetry.received?nlohmann::json(telemetry.value.appliedDuty/100.0):nlohmann::json(nullptr);
        motion["applied_pwm_orientation"]="motor";
    };
    auto finalize=[&](int status) {
        if(!competitionReportMetadata.empty())
            diagnostics.summary["competition"].update(competitionReportMetadata);
        diagnostics.summary["frames"]=frames;
        diagnostics.summary["valid_frames"]=validFrames;
        diagnostics.summary["run_elapsed_s"]=std::chrono::duration<double>(Clock::now()-runStarted).count();
        return diagnostics.finalize([&] {
            if(output)output->stop();
            preview.stop();
            diagnostics.summary["live_preview"]=preview.summary();
            if(!output)return;
            recordRawMotion(output->telemetry());
            diagnostics.summary["acks"]=output->ackCount();
            diagnostics.summary["stop_confirmed"]=output->stopped();
            const auto outputFailure=output->failure();
            if(!outputFailure.empty() && diagnostics.summary.value("failure",std::string{}).find(outputFailure)==std::string::npos)
                diagnostics.failure(outputFailure);
            else if(!output->stopped())diagnostics.failure("final stop was not acknowledged");
        },recording && recording->enabled()?std::function<nlohmann::json()>([&]{return recording->save();}):
            std::function<nlohmann::json()>{},status);
    };
    try {
        fs::path configPath = fs::read_symlink("/proc/self/exe").parent_path() / "../param/config_track.json";
        std::string cameraOverride, video, snapshot, rawSnapshot, report, tracePath, detectionsTracePath, recordingPath;
        std::string previewJpeg, previewRecording;
        bool drive = false, steeringOnly = false, noSerial = false, show = false, recordingTail = false, checkConfig=false;
        std::string dumpEffective;
        int durationMs = 0;
        for (int i = 1; i < argc; ++i) {
            const std::string option = argv[i];
            auto value = [&]() {
                if (++i == argc) throw std::invalid_argument("Missing argument for " + option);
                return std::string(argv[i]);
            };
            if (option == "--config") configPath = value();
            else if(option=="--check-config")checkConfig=true;
            else if(option=="--dump-effective-config")dumpEffective=value();
            else if (option == "--camera") cameraOverride = value();
            else if (option == "--video") video = value();
            else if (option == "--snapshot") snapshot = value();
            else if (option == "--raw-snapshot") rawSnapshot = value();
            else if (option == "--preview-jpeg") previewJpeg = value();
            else if (option == "--preview-record") previewRecording = value();
            else if (option == "--report") diagnostics.reportPath = report = value();
            else if (option == "--trace") diagnostics.tracePath = tracePath = value();
            else if (option == "--detections-trace") diagnostics.detectionsPath = detectionsTracePath = value();
            else if (option == "--record-camera" || option == "--record-camera-tail") {
                if(!recordingPath.empty())throw std::invalid_argument("Choose one camera recording mode");
                recordingPath=value(); recordingTail=option=="--record-camera-tail";
            }
            else if (option == "--duration-ms") durationMs = std::stoi(value());
            else if (option == "--drive") drive = true;
            else if (option == "--steering-only") steeringOnly = true;
            else if (option == "--no-serial") noSerial = true;
            else if (option == "--show") show = true;
            else if (option == "--help") {
                std::cout << "icar [--config FILE] [--camera auto|/dev/v4l/by-id/...]\n"
                             "  [--check-config] [--dump-effective-config FILE|-] (no devices/models opened)\n"
                             "  [--duration-ms N] [--snapshot FILE.jpg] [--raw-snapshot FILE.jpg]\n"
                             "  [--report FILE.json] [--trace FILE.csv] [--show]\n"
                             "  [--detections-trace FILE.jsonl]\n"
                             "  [--preview-jpeg FILE.jpg] (asynchronous overlay, at most 5 fps)\n"
                             "  [--preview-record NEW_DIRECTORY] (async raw/overlay MJPG, at most 10 fps, 256 MiB)\n"
                             "  [--record-camera NEW_DIRECTORY]\n"
                             "  [--record-camera-tail NEW_DIRECTORY] (bounded most recent frames)\n"
                             "  [--drive | --steering-only] [--video FILE --no-serial]\n"
                             "Default PREVIEW confirms serial stops; no actuator output.\n"
                             "--drive enables PWM/steering. --steering-only holds motor at zero.\n"
                             "Video replay is preview only. Any motion fault requires a new run.\n";
                std::cout << "YOLO11 competition: --config ../param/config_competition_2026.json\n";
                return 0;
            } else throw std::invalid_argument("Unknown option: " + option);
        }
        if (durationMs < 0 || (drive && steeringOnly) ||
            ((drive || steeringOnly) && (noSerial || !video.empty())))
            throw std::invalid_argument("Invalid run mode; video/no-serial cannot enable motion");
        diagnostics.summary["config_file"]=configPath.string();
        diagnostics.summary["mode"]=drive?"DRIVE":steeringOnly?"STEERING":"PREVIEW";
        diagnostics.summary["serial_enabled"]=!noSerial;
        std::ifstream input(configPath);
        if (!input) throw std::runtime_error("Cannot open config: " + configPath.string());
        nlohmann::json json;
        input >> json;
        diagnostics.summary["config_file"]=configPath.string();
        diagnostics.summary["raw_input_config"]=json;
        Config config = json.get<Config>();
        const auto competitionSettings = competition::Settings::read(
            json.value("competition", nlohmann::json::object()));
        if(competitionSettings.enabled)competitionReportMetadata={
            {"entry_handover_timeout_ms",competitionSettings.entryHandoverMs+competitionSettings.alignment.handoverGraceMs},
            {"entry_servo_agreement_acquire_retain",{competitionSettings.alignment.acquireServoDelta,
                                                     competitionSettings.alignment.retainServoDelta}}};
        const auto motionSettings=MotionControlSettings::read(json.value("motion",nlohmann::json::object()));
        const bool speedMode=motionSettings.mode=="speed_mps";
        const auto runtimeSettings=icar_runtime::RuntimeSettings::read(json);
        config.en_show = false;
        config.saveImg = false;
        // Motion is always an explicit command-line action, never a config-only start.
        config.serial.motion_enabled = true; // map proposed controls even during preview
        validateSerialMapping(config.serial);
        validateCourse(config, competitionSettings.enabled);
        if(speedMode && motionSettings.maxPwmPercent>config.serial.speed_limit_percent)
            throw std::invalid_argument("motion.max_pwm_percent must not exceed serial.speed_limit_percent in speed_mps mode");
        if((competitionSettings.distanceControl.enabled || competitionSettings.minLapDistanceM>0) &&
           (!motionSettings.calibrated || motionSettings.encoderCountsPerMeter<=0))
            throw std::invalid_argument("Distance control/lap distance requires calibrated motion encoder counts/m");
        Config trackConfig = config;
        trackConfig.enAI = false;
        if(competitionSettings.enabled)trackConfig.track_prefer_right=false;
        // Validate the same geometry and crop used at runtime without opening devices.
        Standard standard(trackConfig);
        const auto cameraSettings=runtimeSettings.camera;
        std::string camera=cameraOverride.empty()?cameraSettings.at("device").get<std::string>():cameraOverride;
        const int fps=cameraSettings.at("fps"),cameraWidth=cameraSettings.at("width"),cameraHeight=cameraSettings.at("height");
        const bool rotate180=cameraSettings.at("rotate180");
        const int freshnessMs=runtimeSettings.safety.at("frame_timeout_ms");
        const int outputHz=runtimeSettings.control.at("output_hz");
        standard.general.steeringReferenceFps=runtimeSettings.control.at("steering_reference_fps");
        nlohmann::json expanded=config;
        expanded["track_prefer_right"]=trackConfig.track_prefer_right;
        if(!expanded.contains("track_geometry"))expanded["track_geometry"]=nlohmann::json::object();
        expanded["competition"].merge_patch(competitionSettings.toJson());
        expanded["competition"].erase("branch_servo_offset");
        expanded["competition"]["vision"]=config.competitionVision.toJson();
        expanded["competition"]["vehicle_clearance"]=config.vehicleClearance.toJson();
        expanded["motion"]=motionSettings.toJson();
        expanded["camera"]=cameraSettings;
        expanded["camera"]["device"]=camera;
        expanded["safety"]=runtimeSettings.safety;
        expanded["detector"]=runtimeSettings.detector;
        expanded["control"]=runtimeSettings.control;
        if(json.contains("record"))expanded["record"]=json.at("record");
        const auto configInspection=icar_runtime::inspectConfiguration(json,expanded);
        diagnostics.summary["configuration"]=configInspection;
        diagnostics.summary["motion"]={{"settings",motionSettings.toJson()},
            {"feedback_ready",false},{"feedback_received",false},{"feedback_age_ms",-1},
            {"raw_available",false},{"encoder_total_counts",nullptr},{"encoder_sample_sequence",nullptr},
            {"encoder_uptime_ms",nullptr},{"applied_pwm_percent_motor",nullptr},{"applied_pwm_orientation","motor"},
            {"calibration_status",motionSettings.calibrated && motionSettings.encoderCountsPerMeter>0?"configured_not_verified":"not_calibrated"},
            {"units","vehicle_forward_m_and_mps"},{"address_3_units","pwm_percent"}};
        diagnostics.summary["gate_status"]="not_implemented";
        diagnostics.summary["gate_enabled"]=false;
        diagnostics.summary["parking_rule_verified"]=false;
        diagnostics.summary["parking_maneuvers_completed"]=0;
        diagnostics.summary["parking_control_mode"]=competitionSettings.distanceControl.enabled?"distance_feedback":"timed_calibration";
        diagnostics.summary["clearance_verified"]=false;
        diagnostics.summary["clearance_check_enabled"]=config.vehicleClearance.enabled;
        if(!configInspection.at("valid").get<bool>())
            throw std::invalid_argument("Unknown configuration keys: "+configInspection.at("unknown_keys").dump());
        if(checkConfig || !dumpEffective.empty()) {
            if(!dumpEffective.empty()) {
                if(dumpEffective=="-")std::cout << expanded.dump(2) << '\n';
                else {
                    std::ofstream dump(dumpEffective); dump << expanded.dump(2) << '\n'; dump.flush();
                    if(!dump)throw std::runtime_error("Effective configuration write failed: "+dumpEffective);
                }
            }
            if(checkConfig) {
                auto checked=configInspection; checked.erase("effective_config");
                std::cout << "[Config] " << checked.dump() << '\n';
            }
            diagnostics.summary["mode"]="CONFIG_CHECK";
            // No runtime objects exist here; optional report still records the check.
            if(!report.empty())return finalize(0);
            return 0;
        }
#ifdef ICAR_ENABLE_YOLO
        std::unique_ptr<competition::AsyncYolo> detector;
        if (competitionSettings.enabled) {
            const auto detectorSettings = runtimeSettings.detector;
            if (detectorSettings.value("backend", std::string("onnxruntime_cpu")) != "onnxruntime_cpu")
                throw std::invalid_argument("This build supports detector.backend=onnxruntime_cpu");
            fs::path modelPath = config.model;
            if (modelPath.is_relative()) modelPath = configPath.parent_path() / modelPath;
            detector = std::make_unique<competition::AsyncYolo>(modelPath, competitionSettings.score,
                detectorSettings.value("nms_iou", .45f), detectorSettings.value("threads", 2));
            std::cout << "[Competition] YOLO11 loaded; gate interface disabled (not implemented).\n";
            if (!competitionSettings.calibrated)
                std::cout << "[Competition] Parking timings are initial values; four-wheel bay placement needs real-car calibration.\n";
        }
#else
        if (competitionSettings.enabled)
            throw std::invalid_argument("Rebuild with -DICAR_ENABLE_YOLO=ON and ONNXRUNTIME_ROOT");
#endif
        competition::Controller race(competitionSettings);
        std::string raceState = "tracking", previousRaceState;
        int64_t detectionAgeMs = -1;
        uint64_t detectionSequence = 0;
        // Buffer frame diagnostics in RAM; write rows only after actuator output
        // has stopped so filesystem delays cannot stall the control loop.
        diagnostics.tracePath=tracePath;
        diagnostics.detectionsPath=detectionsTracePath;
        auto &traceRows=diagnostics.traceRows;
        auto &detectionsTraceRows=diagnostics.detectionsRows;
        traceRows << std::setprecision(9);
        if (!tracePath.empty()) {
            traceRows << "time_s,frame,capture_gap_ms,valid,left_raw_points,right_raw_points,"
                         "left_ground_points,right_ground_points,center_source,center_points,"
                         "aim_angle_deg,controller_error,d_term,proposed_pwm_percent,proposed_servo,"
                         "servo_at_limit,processing_ms,raw_track_valid,road_visible,race_state,"
                         "entry_path_valid,entry_path_angle_deg,entry_path_servo,entry_path_aligned,entry_alignment_frames,"
                         "entry_trigger,entry_geometry_frames,entry_branch_exit_y,entry_corridor_candidate,entry_acquired_corridor,"
                         "bay_visible,exit_visible,lane_left,lane_right,raw_servo,near_angle_deg,far_angle_deg,curve_preview_valid,curve_preview_angle_deg,curve_lead_angle_deg,stop_pending,"
                         "motion_valid,motion_age_ms,distance_m,measured_speed_mps,motion_mode,algorithm_demand,target_speed_mps,"
                         "raw_available,encoder_total_counts,encoder_sample_sequence,encoder_uptime_ms,applied_pwm_percent_motor\n";
        }
        uint64_t lastTracedDetection = 0;
        recording=std::make_unique<CameraRecording>(recordingPath,recordingTail);
        preview.start(previewJpeg,previewRecording);
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);
        cv::VideoCapture capture;
        if (!video.empty()) capture.open(video);
        else {
            if (camera == "auto") camera = autoCamera();
            capture.open(camera, cv::CAP_V4L2);
            if (capture.isOpened()) {
                capture.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
                // Match the angle-adjustment viewer; some cameras change field
                // of view in their native 320x240 mode. Resize in software below.
                capture.set(cv::CAP_PROP_FRAME_WIDTH, cameraWidth);
                capture.set(cv::CAP_PROP_FRAME_HEIGHT, cameraHeight);
                capture.set(cv::CAP_PROP_FPS, fps);
                // One UVC buffer cannot capture the next frame while the current
                // frame is decoded; two avoids halving the delivered frame rate.
                capture.set(cv::CAP_PROP_BUFFERSIZE, cameraSettings.at("buffers").get<int>());
                // CAP_V4L2 uses the driver's menu values: 3 aperture priority,
                // 1 manual. Verify readback instead of assuming the setting worked.
                const bool autoExposure = cameraSettings.value("auto_exposure", true);
                const double exposureMode = autoExposure ? 3.0 : 1.0;
                if (!capture.set(cv::CAP_PROP_AUTO_EXPOSURE, exposureMode) ||
                    std::abs(capture.get(cv::CAP_PROP_AUTO_EXPOSURE) - exposureMode) > 0.01)
                    throw std::runtime_error("V4L2 exposure mode setting/readback failed");
                if (!autoExposure) capture.set(cv::CAP_PROP_EXPOSURE, cameraSettings.at("exposure").get<double>());
            }
        }
        if (!capture.isOpened()) throw std::runtime_error("Camera/video open failed: " + camera + video);
        std::cout << "[Camera] " << (video.empty() ? camera : video) << " actual "
                  << capture.get(cv::CAP_PROP_FRAME_WIDTH) << 'x' << capture.get(cv::CAP_PROP_FRAME_HEIGHT)
                  << " negotiated_fps=" << capture.get(cv::CAP_PROP_FPS)
                  << " buffers=" << capture.get(cv::CAP_PROP_BUFFERSIZE) << '\n';
        if (video.empty()) std::cout << "[Camera] exposure_mode="
                                    << capture.get(cv::CAP_PROP_AUTO_EXPOSURE) << '\n';
        icar_runtime::CaptureTime captureTime(video.empty()?int(capture.get(cv::CAP_PROP_BUFFERSIZE)):1);
        const std::string mode = drive ? "DRIVE" : steeringOnly ? "STEERING" : "PREVIEW";
        std::cout << "[Mode] " << mode << "; PWM cap=" << config.serial.speed_limit_percent
                  << "%; frame timeout=" << freshnessMs << "ms; output=" << outputHz << "Hz\n";
        if (!noSerial) output = std::make_unique<OutputController>(
            icar_serial::resolveDevice(config.serial.device, config.ttyUsb), drive || steeringOnly,
            steeringOnly, durationMs, freshnessMs, interrupted,motionSettings,outputHz);
        // The old AI scenes use incompatible class IDs and old race elements.
        // Keep their ordinary tracking backend, then apply the 2026 controller.
        if (competitionSettings.enabled) {
            // Competition signs decide the branch. A legacy tracking-only
            // preference must not force the right-hand path at openings.
            trackConfig.track_prefer_right = false;
            std::cout << "[Competition] Fixed right preference disabled; routing follows task decisions.\n";
        }
        std::vector<PredictResult> predictions;
        std::vector<PredictResult> noLegacyPredictions;
        const auto started = Clock::now();
        const double playbackFps = video.empty() ? 0 : capture.get(cv::CAP_PROP_FPS);
        Tc264Command proposed{0, uint16_t(config.serial.servo_mid)};
        bool valid = false;
        std::string failure;
        double maxProcessingMs = 0;
        float lastAlgorithmDemand=0,lastTargetSpeedMps=0;
        auto previousCapture = Clock::time_point{};
        auto firstCapture = Clock::time_point{},lastCapture = Clock::time_point{};
        auto previousImageTime=Clock::time_point{};
        double maxImageAgeMs=0;
        int inputChannels=0;
        diagnostics.summary["mode"]=mode;
        diagnostics.summary["serial_enabled"]=!noSerial;
        try {
        while (!interrupted.load() && (!output || output->alive()) &&
               (durationMs == 0 || Clock::now() - started < std::chrono::milliseconds(durationMs))) {
            const auto cycle = Clock::now();
            cv::Mat frame;
            if (!capture.read(frame) || frame.empty()) {
                // A user stop can interrupt the blocking V4L2 read. Preserve
                // normal shutdown instead of reporting a camera fault for it.
                if (video.empty() && !interrupted.load()) {
                    failure = "camera read failed";
                    if (output) output->fault(failure);
                }
                break;
            }
            const auto captured = Clock::now();
            const auto imageTime=video.empty()?captureTime.observe(capture.get(cv::CAP_PROP_POS_MSEC),cycle,captured):captured;
            const double gapMs = previousCapture == Clock::time_point{} ? 0 :
                std::chrono::duration<double,std::milli>(captured-previousCapture).count();
            previousCapture=captured;
            if(firstCapture==Clock::time_point{})firstCapture=captured;
            lastCapture=captured;
            inputChannels=frame.channels();
            if (std::abs(double(frame.cols) / frame.rows - 4.0 / 3.0) > 0.02) {
                failure = "camera requires a 4:3 image";
                if (output) output->fault(failure);
                break;
            }
            frame=icar_runtime::cameraBgr(frame);
            if (rotate180) cv::rotate(frame, frame, cv::ROTATE_180);
            auto previewRaw=preview.copyRaw(frame,captured);
            auto recordedRaw = recording->copyRaw(frame);
#ifdef ICAR_ENABLE_YOLO
            if (detector) {
                detector->submit(frame, imageTime);
                const auto batch = detector->snapshot();
                if (!batch.error.empty()) throw std::runtime_error("YOLO inference failed: " + batch.error);
                predictions = batch.results;
                detectionSequence = batch.sequence;
                detectionAgeMs = batch.sequence ? std::chrono::duration_cast<std::chrono::milliseconds>(
                    Clock::now() - batch.captured).count() : -1;
            }
#endif
            // Standard may draw into its shallow Mat argument; save before run().
            if (!rawSnapshot.empty() && !cv::imwrite(rawSnapshot, frame))
                throw std::runtime_error("Raw snapshot write failed");
            if (frame.size() != cv::Size(320, 240)) cv::resize(frame, frame, {320, 240});
            const auto planningFrame = competitionSettings.enabled ? frame.clone() : cv::Mat{};
            competition::EntryPath entryPath;
            competition::BranchRoutes branchRoutes;
            standard.general.frameIntervalSeconds=previousImageTime==Clock::time_point{}?0:
                std::chrono::duration<float>(imageTime-previousImageTime).count();
            previousImageTime=imageTime;
            TaskData result = standard.run(frame, noLegacyPredictions, 0);
            valid = result.track_valid && !standard.Stop_flag && std::isfinite(result.speed);
            const bool rawTrackValid = valid;
            const int rawTrackServo=result.pwm;
            bool roadVisible = false;
            bool raceFinished = false;
            competition::Observation observation;
            const auto telemetry=output?output->telemetry():icar_serial::OdometrySnapshot{};
            const auto motion=icar_runtime::vehicleMotion(telemetry,motionSettings,config.serial.motor_reverse);
            observation.motionValid=motion.valid;
            observation.motionAgeMs=motion.ageMs;
            observation.distanceM=motion.distanceM;
            observation.measuredSpeedMps=motion.speedMps;
            diagnostics.summary["motion"]["feedback_ready"]=motion.valid;
            diagnostics.summary["motion"]["feedback_received"]=telemetry.received;
            diagnostics.summary["motion"]["feedback_age_ms"]=motion.ageMs;
            const bool rawAvailable=telemetry.received && (telemetry.value.status&1)!=0;
            recordRawMotion(telemetry);
            diagnostics.summary["motion"]["status"]=telemetry.received?nlohmann::json(telemetry.value.status):nlohmann::json(nullptr);
            diagnostics.summary["motion"]["distance_m"]=motion.valid?nlohmann::json(motion.distanceM):nlohmann::json(nullptr);
            diagnostics.summary["motion"]["measured_speed_mps"]=motion.valid?nlohmann::json(motion.speedMps):nlohmann::json(nullptr);
            if (competitionSettings.enabled) {
                observation.nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(captured - started).count();
                observation.detectionSequence = detectionSequence;
                observation.detectionAgeMs = detectionAgeMs;
                observation.detections = predictions;
                observation.trackValid = valid;
                observation.trackSpeed = rawTrackValid ? result.speed : config.speedLow;
                observation.trackServo = result.pwm;
                competition::observeGeometry(planningFrame, standard, competitionSettings, observation);
                branchRoutes=competition::planTaskBranchRoutes(planningFrame,standard,competitionSettings,race,observation);
                entryPath=branchRoutes.turn;
                if(standard.Stop_flag) {
                    observation.entryPath.valid=observation.branchPath.valid=observation.straightPath.valid=false;
                }
                roadVisible = observation.roadVisible;
                const auto decision = race.update(observation);
                valid = decision.valid;
                result.speed = decision.speed; result.pwm = decision.servo;
                raceState = decision.state; raceFinished = decision.finished;
                if (!decision.error.empty()) { failure = decision.error; if (output) output->fault(failure); }
                if (raceState != previousRaceState) {
                    std::cout << "[Competition] " << raceState << " laps=" << race.completedLaps()
                              << " parked=" << race.completedParking() << '\n';
                    previousRaceState = raceState;
                }
            }
            proposed = valid ? icar_runtime::mapRuntimeDemand(result.speed, result.pwm, config.serial,motionSettings)
                             : Tc264Command{0, uint16_t(config.serial.servo_mid)};
            lastAlgorithmDemand=valid?float(result.speed):0;
            lastTargetSpeedMps=std::clamp(lastAlgorithmDemand*motionSettings.algorithmUnitToMps,
                -motionSettings.maxSpeedMps,motionSettings.maxSpeedMps);
            const auto proposedPwm=speedMode?nlohmann::json(nullptr):nlohmann::json(proposed.speed);
            const auto processed = Clock::now();
            const double processingMs = std::chrono::duration<double, std::milli>(processed - captured).count();
            const double imageAgeMs=std::chrono::duration<double,std::milli>(processed-imageTime).count();
            maxImageAgeMs=std::max(maxImageAgeMs,imageAgeMs);
            maxProcessingMs = std::max(maxProcessingMs, processingMs);
            if (processingMs > freshnessMs) { valid = false; failure = "image processing too slow"; }
            if(imageAgeMs>freshnessMs) { valid=false; failure="stale camera frame"; }
            if (output) output->publish(valid, imageTime, proposed);
            ++frames;
            if (valid) ++validFrames;
            if (!tracePath.empty()) {
                const char *source = standard.trackState == Standard::TRACK_BOTH ? "both" :
                    standard.trackState == Standard::TRACK_LEFT ? "left" :
                    standard.trackState == Standard::TRACK_RIGHT ? "right" : "ai";
                traceRows << std::chrono::duration<double>(captured-started).count() << ','
                          << frames << ',' << gapMs << ',' << valid << ','
                          << standard.pointsEdgeLeft_size << ',' << standard.pointsEdgeRight_size << ','
                          << standard.t_pointsEdgeLeft_size << ',' << standard.t_pointsEdgeRight_size << ','
                          << source << ',' << standard.t_CenterEdge_size << ',';
                if (valid) traceRows << standard.aim_angle << ','
                    << standard.general.last_error << ','
                    << standard.general.last_out_d;
                else traceRows << ",,";
                traceRows << ',';
                if(!speedMode)traceRows << proposed.speed;
                traceRows << ',' << proposed.servo << ','
                          << (valid && (proposed.servo == config.serial.servo_min ||
                                        proposed.servo == config.serial.servo_max)) << ','
                          << processingMs << ',' << rawTrackValid << ',' << roadVisible << ',' << raceState << ','
                          << entryPath.observation.valid << ',' << entryPath.angleDeg << ','
                          << entryPath.observation.servo << ',' << entryPath.observation.aligned << ','
                          << race.entryAlignmentFrames() << ',' << race.entryTriggerName() << ','
                          << race.entryGeometryFrames() << ',' << entryPath.observation.branchExitY << ','
                          << entryPath.observation.corridorCandidate << ','
                          << entryPath.observation.acquiredCorridor << ','
                          << observation.bayVisible << ',' << observation.exitVisible << ','
                          << observation.laneLeft << ',' << observation.laneRight << ',' << rawTrackServo << ','
                          << standard.near_angle << ',' << standard.far_angle << ',' << observation.curvePreviewValid << ','
                          << observation.curvePreviewAngle << ',' << observation.curveLeadAngle << ',' << race.stopPending() << ','
                          << motion.valid << ',' << motion.ageMs << ',';
                if(motion.valid)traceRows << motion.distanceM;
                traceRows << ',';
                if(motion.valid)traceRows << motion.speedMps;
                traceRows << ',' << motionSettings.mode << ',' << lastAlgorithmDemand << ',';
                if(speedMode)traceRows << lastTargetSpeedMps;
                traceRows << ',' << rawAvailable << ',';
                if(telemetry.received)traceRows << telemetry.value.totalCounts;
                traceRows << ',';
                if(telemetry.received)traceRows << telemetry.value.sampleSequence;
                traceRows << ',';
                if(telemetry.received)traceRows << telemetry.value.uptimeMs;
                traceRows << ',';
                if(telemetry.received)traceRows << telemetry.value.appliedDuty/100.0;
                traceRows << '\n';
            }
            // Record each independent inference once. Buffer until output has
            // stopped; this diagnostic does not modify detections or decisions.
            if (!detectionsTracePath.empty() && detectionSequence &&
                detectionSequence != lastTracedDetection) {
                nlohmann::json objects = nlohmann::json::array();
                for (const auto &d : predictions)
                    objects.push_back({{"label",d.label},{"type",d.type},{"score",d.score},
                        {"x",d.x},{"y",d.y},{"width",d.width},{"height",d.height},
                        {"bottom_y",d.y + d.height}});
                nlohmann::json batch = {
                    {"time_s",std::chrono::duration<double>(captured-started).count()},
                    {"frame",frames},{"sequence",detectionSequence},{"detection_age_ms",detectionAgeMs},
                    {"state",raceState},{"parking_confirmations",race.parkingConfirmations()},
                    {"raw_track_valid",rawTrackValid},{"road_visible",roadVisible},
                    {"required_confirmations",competitionSettings.confirm},
                    {"parking_armed",race.parkingReady()},{"sign_trigger_y",competitionSettings.signNearY},
                    {"stop_pending",race.stopPending()},
                    {"proposed_pwm_percent",proposedPwm},{"proposed_servo",proposed.servo},
                    {"algorithm_demand",lastAlgorithmDemand},{"motion_mode",motionSettings.mode},
                    {"target_speed_mps",speedMode?nlohmann::json(lastTargetSpeedMps):nlohmann::json(nullptr)},
                    {"motion_valid",motion.valid},{"motion_age_ms",motion.ageMs},
                    {"distance_m",motion.valid?nlohmann::json(motion.distanceM):nlohmann::json(nullptr)},
                    {"measured_speed_mps",motion.valid?nlohmann::json(motion.speedMps):nlohmann::json(nullptr)},
                    {"objects",std::move(objects)}};
                detectionsTraceRows << batch.dump() << '\n';
                lastTracedDetection = detectionSequence;
            }
            if (frames == 1 || frames % 30 == 0)
                std::cout << "[Track] frames=" << frames << " valid=" << valid
                          << " left=" << standard.pointsEdgeLeft_size << " right=" << standard.pointsEdgeRight_size
                          << " proposed=" << proposed.speed << (speedMode?" algorithm_units/":"%/") << proposed.servo
                          << " processing_ms=" << processingMs << '\n';
            const auto drawOverlay=[&](const cv::Mat &image) {
                cv::Mat scaled=image;
                if(image.size()!=cv::Size(320,240))cv::resize(image,scaled,{320,240});
                auto drawn = overlay(scaled, standard, valid, proposed, mode,speedMode);
                if (competitionSettings.enabled) {
                    competition::drawDetections(drawn, predictions);
                    if(branchRoutes.splitDetected && branchRoutes.straight.observation.valid && branchRoutes.straight.center.size()>1)
                        cv::polylines(drawn,branchRoutes.straight.center,false,{255,180,0},1);
                    if (race.enteringParking() && entryPath.center.size() > 1)
                        cv::polylines(drawn, entryPath.center, false, {255,0,255}, 2);
                    cv::putText(drawn, raceState, {4,54}, cv::FONT_HERSHEY_SIMPLEX, .4, {0,180,255});
                }
                return drawn;
            };
            preview.submit(previewRaw,drawOverlay,frames,std::chrono::duration<double>(captured-started).count());
            if (!snapshot.empty() || show || !recordedRaw.empty()) {
                auto drawn=drawOverlay(frame);
                if (!snapshot.empty() && !cv::imwrite(snapshot, drawn)) throw std::runtime_error("Snapshot write failed");
                if (!recordedRaw.empty()) {
                    nlohmann::json objects = nlohmann::json::array();
                    for (const auto &d : predictions)
                        objects.push_back({{"label",d.label},{"score",d.score},
                            {"x",d.x},{"y",d.y},{"width",d.width},{"height",d.height}});
                    recording->append(std::move(recordedRaw),drawn,{
                        {"frame",frames},{"time_s",std::chrono::duration<double>(captured-started).count()},
                        {"state",raceState},{"valid",valid},{"raw_track_valid",rawTrackValid},
                        {"road_visible",roadVisible},{"entry_path_valid",entryPath.observation.valid},
                        {"entry_path_angle_deg",entryPath.angleDeg},{"entry_path_servo",entryPath.observation.servo},
                        {"entry_path_aligned",entryPath.observation.aligned},
                        {"entry_trigger",race.entryTriggerName()},{"entry_branch_visible",entryPath.observation.branchVisible},
                        {"entry_branch_exit_y",entryPath.observation.branchExitY},
                        {"entry_alignment_frames",race.entryAlignmentFrames()},{"proposed_pwm_percent",proposedPwm},
                        {"algorithm_demand",lastAlgorithmDemand},{"motion_mode",motionSettings.mode},
                        {"target_speed_mps",speedMode?nlohmann::json(lastTargetSpeedMps):nlohmann::json(nullptr)},
                        {"entry_corridor_candidate",entryPath.observation.corridorCandidate},
                        {"entry_acquired_corridor",entryPath.observation.acquiredCorridor},
                        {"bay_visible",observation.bayVisible},{"exit_visible",observation.exitVisible},
                        {"lane_left",observation.laneLeft},{"lane_right",observation.laneRight},
                        {"raw_servo",rawTrackServo},
                        {"near_angle_deg",standard.near_angle},{"far_angle_deg",standard.far_angle},
                        {"curve_preview_valid",observation.curvePreviewValid},{"curve_preview_angle_deg",observation.curvePreviewAngle},
                        {"curve_lead_angle_deg",observation.curveLeadAngle},{"stop_pending",race.stopPending()},
                        {"proposed_servo",proposed.servo},{"left_raw_points",standard.pointsEdgeLeft_size},
                        {"right_raw_points",standard.pointsEdgeRight_size},{"center_points",standard.t_CenterEdge_size},
                        {"detection_sequence",detectionSequence},{"detection_age_ms",detectionAgeMs},
                        {"motion_valid",motion.valid},{"motion_age_ms",motion.ageMs},
                        {"distance_m",motion.valid?nlohmann::json(motion.distanceM):nlohmann::json(nullptr)},
                        {"measured_speed_mps",motion.valid?nlohmann::json(motion.speedMps):nlohmann::json(nullptr)},
                        {"objects",std::move(objects)}});
                }
                if (show) { cv::imshow("Tracking", drawn); if ((cv::waitKey(1) & 255) == 27) break; }
            }
            if (!video.empty() && playbackFps > 0)
                std::this_thread::sleep_until(cycle + std::chrono::microseconds(int(1000000 / playbackFps)));
            if (raceFinished || !failure.empty()) break;
        }
        } catch(const std::exception &error) { failure=error.what(); }
          catch(...) { failure="unknown runtime exception"; }
        if (output) {
            output->stop();
            if (!output->failure().empty() && failure.find(output->failure())==std::string::npos)
                failure=failure.empty()?output->failure():failure+"; "+output->failure();
            if (!output->stopped() && failure.empty()) failure = "final stop was not acknowledged";
        }
        const double elapsed = std::chrono::duration<double>(Clock::now() - started).count();
        nlohmann::json summary = {{"mode", mode}, {"frames", frames}, {"valid_frames", validFrames},
            {"elapsed_s", elapsed}, {"fps", frames / std::max(0.001, elapsed)},
            {"last_track_valid", valid}, {"proposed_pwm_percent", speedMode?nlohmann::json(nullptr):nlohmann::json(proposed.speed)},
            {"algorithm_demand",lastAlgorithmDemand},{"motion_mode",motionSettings.mode},
            {"target_speed_mps",speedMode?nlohmann::json(lastTargetSpeedMps):nlohmann::json(nullptr)},
            {"proposed_servo", proposed.servo}, {"max_processing_ms", maxProcessingMs},
            {"left_edge_points", standard.pointsEdgeLeft_size},
            {"right_edge_points", standard.pointsEdgeRight_size},
            {"camera_exposure_mode", video.empty() ? capture.get(cv::CAP_PROP_AUTO_EXPOSURE) : -1},
            {"serial_enabled", !noSerial}, {"acks", output ? output->ackCount() : 0},
            {"stop_confirmed", output && output->stopped()}, {"failure", failure}};
        summary["trace_file"] = tracePath;
        summary["camera_capture"]={{"requested_fps",fps},{"negotiated_fps",capture.get(cv::CAP_PROP_FPS)},
            {"processed_fps",frames>1?(frames-1)/std::chrono::duration<double>(lastCapture-firstCapture).count():0},
            {"buffers",capture.get(cv::CAP_PROP_BUFFERSIZE)},{"input_channels",inputChannels},
            {"yolo_input_channels",3},{"rotate180",rotate180},
            {"timestamp_source",video.empty()?captureTime.source():"video_delivery"},
            {"max_image_age_ms",maxImageAgeMs}};
        summary["control"]={{"output_hz_requested",outputHz},{"output_hz_measured",output?output->measuredHz():0},
            {"commands_sent",output?output->sentCount():0},
            {"steering_reference_fps",standard.general.steeringReferenceFps}};
        summary["detections_trace_file"] = detectionsTracePath;
        if (competitionSettings.enabled) summary["competition"] = {
            {"state",raceState}, {"completed_laps",race.completedLaps()},
            {"completed_parking",race.completedParking()}, {"speed_limited",race.limited()},
            {"detection_sequence",detectionSequence}, {"detection_age_ms",detectionAgeMs},
            {"entry_gate_wait_bypassed",true}, {"parking_calibrated",competitionSettings.calibrated},
            {"parking_maneuvers_completed",race.completedParking()},{"parking_rule_verified",false},
            {"parking_control_mode",competitionSettings.distanceControl.enabled?"distance_feedback":"timed_calibration"},
            {"gate_status","not_implemented"},{"gate_enabled",false},
            {"entry_control","connected_branch_path_with_confirmed_handover"},
            {"entry_min_ms",competitionSettings.entryTurnMs},{"entry_timeout_ms",competitionSettings.entryTimeoutMs},
            {"entry_steering_gain",competitionSettings.entrySteeringGain},
            {"entry_trigger",race.entryTriggerName()},{"entry_pwm_percent",competitionSettings.entryPwm},
            {"entry_approach_sign_y",competitionSettings.entryApproachSignY},
            {"entry_branch_trigger_y",competitionSettings.entryBranchY},
            {"entry_servo_slew_per_second",competitionSettings.entrySlewPerSecond},
            {"entry_servo_offset_limit",competitionSettings.entryTurnPwm},
            {"entry_confirm_frames",competitionSettings.entryConfirmFrames},
            {"entry_handover_ms",competitionSettings.entryHandoverMs}};
        if(competitionSettings.enabled) {
            summary["competition"]["entry_timeout_scope"]="alignment_acquisition";
            summary["competition"]["algorithm_revision"]="course-functions-20261020";
            summary["competition"]["stop_pending"]=race.stopPending();
            summary["competition"]["curve_preview"]={{"enabled",competitionSettings.curvePreviewEnabled},
                {"lookahead_m",competitionSettings.curvePreviewMetres},{"weight",competitionSettings.curvePreviewWeight},
                {"max_lead_deg",competitionSettings.curvePreviewMaxLead},{"pwm_percent",competitionSettings.curvePwm}};
        }
        if(competitionSettings.enabled)summary["competition"]["entry_corridor_acquired"]=race.followingEntryCorridor();
        summary["settings"] = {{"speed_order",config.speed_order},
            {"p_order",config.aim_angle_p_order}, {"d_order",config.aim_angle_d_order},
            {"near_order",config.aim_dis_n_order}, {"prefer_right",trackConfig.track_prefer_right}};
        diagnostics.summary.update(summary);
        diagnostics.summary["parking_maneuvers_completed"]=race.completedParking();
        return finalize(interrupted.load()?130:frames?0:1);
    } catch (const std::exception &error) {
        std::cerr << "[Track error] " << error.what() << '\n';
        diagnostics.failure(error.what());
        return finalize(1);
    } catch(...) {
        diagnostics.failure("unknown startup/runtime exception");
        return finalize(1);
    }
}
