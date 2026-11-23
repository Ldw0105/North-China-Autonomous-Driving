#pragma once
#include "json.hpp"
#include "motion_control.hpp"
#include "serial_config.hpp"
#include <string>
namespace icar_runtime {
inline Tc264Command mapRuntimeDemand(float demand,int servo,const SerialConfig &mapping,
                                    const MotionControlSettings &motion) {
    if(motion.mode!="speed_mps")return mapControl(demand,servo,mapping);
    auto command=mapControl(0,servo,mapping);
    if(!std::isfinite(demand))throw std::invalid_argument("Non-finite algorithm motion demand");
    if(mapping.motion_enabled)command.speed=demand*(mapping.motor_reverse?-1:1);
    return command;
}
struct RuntimeSettings {
    nlohmann::json camera=nlohmann::json::object(),safety=nlohmann::json::object(),detector=nlohmann::json::object();
    nlohmann::json control=nlohmann::json::object();
    static RuntimeSettings read(const nlohmann::json &raw) {
        RuntimeSettings result;
        const auto camera=raw.value("camera",nlohmann::json::object());
        const auto safety=raw.value("safety",nlohmann::json::object());
        const auto detector=raw.value("detector",nlohmann::json::object());
        const auto control=raw.value("control",nlohmann::json::object());
        if(!camera.is_object() || !safety.is_object() || !detector.is_object() || !control.is_object())
            throw std::invalid_argument("camera, safety, detector and control must be objects");
        const int fps=camera.value("fps",30),width=camera.value("width",640),height=camera.value("height",480);
        const int buffers=camera.value("buffers",2),outputHz=control.value("output_hz",50);
        const double referenceFps=control.value("steering_reference_fps",0.0);
        const int timeout=safety.value("frame_timeout_ms",150);
        const bool autoExposure=camera.value("auto_exposure",true);
        const double exposure=camera.contains("exposure") && !camera.at("exposure").is_null()
            ?camera.at("exposure").get<double>():0.0;
        const float nms=detector.value("nms_iou",.45f);
        const int threads=detector.value("threads",2);
        const auto backend=detector.value("backend",std::string("onnxruntime_cpu"));
        if(fps<10 || fps>120 || timeout<50 || timeout>200)
            throw std::invalid_argument("Camera fps must be 10..120 and frame timeout 50..200 ms");
        if(buffers<1 || buffers>3 || outputHz<10 || outputHz>100 ||
           !std::isfinite(referenceFps) || (referenceFps!=0 && (referenceFps<10 || referenceFps>120)))
            throw std::invalid_argument("camera.buffers must be 1..3; control.output_hz 10..100; steering_reference_fps 0 or 10..120");
        if(width<320 || width>1920 || height<240 || height>1440 ||
            std::abs(double(width)/height-4.0/3.0)>.02)
            throw std::invalid_argument("Camera capture size must be 4:3 and within 320x240..1920x1440");
        if(!autoExposure && (!camera.contains("exposure") || !std::isfinite(exposure) || exposure<=0))
            throw std::invalid_argument("Manual camera exposure requires an explicit positive exposure");
        if(backend!="onnxruntime_cpu" || !std::isfinite(nms) || nms<=0 || nms>=1 || threads<1 || threads>64)
            throw std::invalid_argument("Invalid detector backend, nms_iou or threads");
        result.camera={{"device",camera.value("device",std::string("auto"))},{"fps",fps},
            {"width",width},{"height",height},{"buffers",buffers},{"rotate180",camera.value("rotate180",false)},
            {"auto_exposure",autoExposure},{"exposure",camera.contains("exposure")?camera.at("exposure"):nlohmann::json(nullptr)}};
        result.safety={{"frame_timeout_ms",timeout}};
        result.detector={{"backend",backend},{"nms_iou",nms},{"threads",threads}};
        result.control={{"output_hz",outputHz},{"steering_reference_fps",referenceFps}};
        return result;
    }
};
struct VehicleMotion {
    bool valid=false;
    int64_t ageMs=-1;
    double distanceM=0;
    float speedMps=0;
};
inline VehicleMotion vehicleMotion(const icar_serial::OdometrySnapshot &snapshot,
                                  const MotionControlSettings &settings,bool motorReverse) {
    VehicleMotion result;
    result.ageMs=snapshot.received?snapshot.ageMs:-1;
    const auto &o=snapshot.value;
    result.valid=snapshot.received && settings.calibrated && settings.encoderCountsPerMeter>0 &&
        snapshot.ageMs>=0 && snapshot.ageMs<=settings.feedbackTimeoutMs &&
        (o.status&0x1f)==0x13 && ((o.status&32)!=0)==(settings.encoderSign<0) &&
        std::isfinite(o.speedMps) && std::isfinite(o.distanceM) && std::isfinite(o.countsPerMeter) &&
        std::fabs(o.countsPerMeter-settings.encoderCountsPerMeter)<=settings.encoderCountsPerMeter*.0001f;
    if(result.valid) {
        const int direction=motorReverse?-1:1;
        result.distanceM=double(o.distanceM)*direction;
        result.speedMps=o.speedMps*direction;
    }
    return result;
}
inline void findUnknownKeys(const nlohmann::json &raw, const nlohmann::json &schema,
                            const std::string &prefix, nlohmann::json &unknown) {
    if (!raw.is_object() || !schema.is_object()) return;
    static const nlohmann::json geometrySchema={{"pixels_per_meter",0},{"road_width_m",0},
        {"vehicle_origin_x",0},{"vehicle_origin_y",0},{"image_points",nlohmann::json::array()},
        {"ground_points",nlohmann::json::array()}};
    const auto &known=prefix=="track_geometry"?geometrySchema:schema;
    for (auto item=raw.begin();item!=raw.end();++item) {
        const auto path=prefix.empty()?item.key():prefix+"."+item.key();
        if(prefix=="track_geometry" && item.key()=="evidence") {
            if(!item.value().is_object())unknown.push_back(path+" (expected object metadata)");
            continue;
        }
        // Legacy annotation is retained; it has no executable settings.
        if (prefix.empty() && item.key()=="record") continue;
        // Accepted for old files, excluded from effective controller settings.
        if(prefix=="competition" && item.key()=="branch_servo_offset")continue;
        if (!known.contains(item.key())) unknown.push_back(path);
        else findUnknownKeys(item.value(),known.at(item.key()),path,unknown);
    }
}
inline nlohmann::json inspectConfiguration(const nlohmann::json &raw, const nlohmann::json &expanded) {
    nlohmann::json unknown=nlohmann::json::array(), inactive=nlohmann::json::array();
    findUnknownKeys(raw,expanded,"",unknown);
    const bool competition=expanded.value("competition",nlohmann::json::object()).value("enabled",false);
    if (!competition) { inactive.push_back("competition"); inactive.push_back("detector"); }
    nlohmann::json inactiveKeys=nlohmann::json::array();
    for (const char *key:{"jsonPth","wifi_start","en_show","en_AI_show","saveImg","video","record","exposure","temprature","brightness","score"})
        if(raw.contains(key)) inactiveKeys.push_back(key);
    if(!competition)for(const char *key:{"model"})
        if(raw.contains(key))inactiveKeys.push_back(key);
    if(raw.value("serial",nlohmann::json::object()).contains("motion_enabled"))inactiveKeys.push_back("serial.motion_enabled");
    if(competition && raw.contains("track_prefer_right"))inactiveKeys.push_back("track_prefer_right");
    if(raw.value("competition",nlohmann::json::object()).contains("branch_servo_offset"))
        inactiveKeys.push_back("competition.branch_servo_offset (deprecated; use competition.branch.max_servo_offset)");
    if(raw.value("camera",nlohmann::json::object()).value("auto_exposure",true) &&
       raw.value("camera",nlohmann::json::object()).contains("exposure"))inactiveKeys.push_back("camera.exposure");
    return {{"valid",unknown.empty()},{"effective_config",expanded},{"unknown_keys",unknown},
            {"inactive_sections",inactive},{"inactive_keys",inactiveKeys}};
}
}
