#pragma once

#include <string>
#include "../include/json.hpp"
#include "../include/serial_config.hpp"
#include "../include/competition_vision_settings.hpp"
#define ICAR_CONFIG_FIELDS \
    jsonPth, wifi_start, ttyUsb, en_show, en_AI_show, speedLow, speedHigh, \
    speedBridge, speedRing, speedCross, speedDown, aim_distance_far, aim_distance_near, aim_distance_ring, \
    ring_entering_p_k, ring_p_k, steering_p, steering_d, curve_p, curve_d, ring_d, \
    exposure, temprature, brightness, debug, saveImg, enAI, elem_order, \
    speed_order, aim_dis_n_order, aim_angle_p_order, aim_angle_d_order, obstacle_order_index, model, video, \
    score, CATERING_STOP_TIMESTAMP, CHARGING_LEFT_FIRST_GOIN_TIME, CHARGING_LEFT_SECOND_GOIN_TIME, CHARGING_RIGHT_FIRST_GOIN_TIME, CHARGING_RIGHT_SECOND_GOIN_TIME, CHARGING_LEFT_FIRST_OUT_TIME_ADD, \
    CHARGING_LEFT_SECOND_OUT_TIME_ADD, CHARGING_RIGHT_FIRST_OUT_TIME_ADD, CHARGING_RIGHT_SECOND_OUT_TIME_ADD, CHARGING_GOIN_AIM_SPEED, STOP_EXPECT_Y, LAYBY_SHIFT_LEFT, LAYBY_SHIFT_RIGHT, \
    LAYBY_PARKING_TIMER, LAYBY_AIM_SPEED, OBSTACLE_width_conical, OBSTACLE_width_pedestrian, OBSTACLE_width_block, block_aim_speed, cone_aim_speed, \
    cone_p, cone_d, pe_p, pe_d, block_p, block_d

struct Config
{
    int schemaVersion = 1;
    std::string jsonPth;

    int wifi_start = 0; //1为无线发车 0为网线发车
    int ttyUsb = 0; // Legacy fallback when serial.device is empty
    SerialConfig serial;
    int rowCutUp = 20, rowCutBottom = 170;
    competition::VisionSettings competitionVision;
    competition::VehicleClearanceSettings vehicleClearance;
    void validateVision() const {
        if(rowCutUp < 1 || rowCutBottom > 234 || rowCutUp >= rowCutBottom)
            throw std::invalid_argument("Require 1 <= rowCutUp < rowCutBottom <= 234 internal image rows");
        (void)competition::VisionSettings::read(competitionVision.toJson());
        const auto checked = competition::VehicleClearanceSettings::read(vehicleClearance.toJson());
        checked.validateGeometry(track_geometry);
    }
    nlohmann::json track_geometry = nlohmann::json::object();
    bool track_dark_surface = false; // Black road between white boundary lines.
    bool track_prefer_right = false; // Ordinary tracking uses the right boundary when available.
    bool en_show = 0; // 控制窗口显示
    bool en_AI_show = false;

    float speedLow = 0.8;    // 智能车最低速
    float speedHigh = 0.8;   // 智能车最高速
    float speedBridge = 0.6; // 坡道速度
    float speedRing = 0.2;  //圆环速度
    float speedCross = 0.2; // 十字速度
    float speedDown = 0.5;   // 特殊区域降速速度

    float aim_distance_far = 0.70;
    float aim_distance_near = 0.30;
    float aim_distance_ring = 0.60;

    float ring_entering_p_k = 0.01;
    float ring_p_k = 0.05;
    float steering_p = 1.555;
    float steering_d = 6.666;
    float curve_p = 0;
    float curve_d = 0;
    float ring_d = 1.18;


    double exposure = 0.0125;
    int temprature = 4600;
    double brightness = 0.5;

    bool debug = false;         // 调试模式使能
    bool saveImg = false;       // 存图使能
    bool enAI = false;
    // uint16_t rowCutUp = 10;     // 图像顶部切行
    // uint16_t rowCutBottom = 10; // 图像顶部切行

    std::vector<int> elem_order; // 元素顺序表
    std::vector<int> speed_order;
    std::vector<float> aim_dis_n_order;
    std::vector<float> aim_angle_p_order;
    std::vector<float> aim_angle_d_order;
    std::vector<int> obstacle_order_index;


    // string video = "../res/samples/output_video.mp4";          // 视频路径
    std::string video = "../output.mp4";                     // 视频路径（相对工作目录）
    std::string model = "../model/yolov3_mobilenet_v1";      // 模型目录（相对工作目录）
    float score = 0.4;

    

    int CATERING_STOP_TIMESTAMP = 0;



    int CHARGING_LEFT_FIRST_GOIN_TIME = 0; //左一车库进库时间
    int CHARGING_LEFT_SECOND_GOIN_TIME; //左二车库进库时间
    int CHARGING_RIGHT_FIRST_GOIN_TIME; //右一车库进库时间
    int CHARGING_RIGHT_SECOND_GOIN_TIME; //右二车库进库时间
    int CHARGING_LEFT_FIRST_OUT_TIME_ADD; //左一车库进库时间
    int CHARGING_LEFT_SECOND_OUT_TIME_ADD; //
    int CHARGING_RIGHT_FIRST_OUT_TIME_ADD; 
    int CHARGING_RIGHT_SECOND_OUT_TIME_ADD; 
    int CHARGING_GOIN_AIM_SPEED;

    int STOP_EXPECT_Y;

    int LAYBY_SHIFT_LEFT=10;//左边线偏移量
    int LAYBY_SHIFT_RIGHT=20;//右边线偏移量
    int LAYBY_PARKING_TIMER=70;//停车时间
    int LAYBY_AIM_SPEED = 50;

    int OBSTACLE_width_conical;
    int OBSTACLE_width_pedestrian; 
    int OBSTACLE_width_block;
    int block_aim_speed;
    int cone_aim_speed;

    float cone_p = 0;
    float cone_d = 0;
    float pe_p = 0;
    float pe_d = 0;
    float block_p = 0;
    float block_d = 0;


    // Keep legacy fields required, while allowing older JSON files to omit serial.
    friend void to_json(nlohmann::json &nlohmann_json_j, const Config &nlohmann_json_t) {
        nlohmann_json_j["schema_version"]=nlohmann_json_t.schemaVersion;
        NLOHMANN_JSON_EXPAND(NLOHMANN_JSON_PASTE(NLOHMANN_JSON_TO, ICAR_CONFIG_FIELDS))
        nlohmann_json_j["serial"] = nlohmann_json_t.serial;
        nlohmann_json_j["rowCutUp"] = nlohmann_json_t.rowCutUp;
        nlohmann_json_j["rowCutBottom"] = nlohmann_json_t.rowCutBottom;
        nlohmann_json_j["competition"]["vision"] = nlohmann_json_t.competitionVision.toJson();
        nlohmann_json_j["competition"]["vehicle_clearance"] = nlohmann_json_t.vehicleClearance.toJson();
        nlohmann_json_j["track_dark_surface"] = nlohmann_json_t.track_dark_surface;
        nlohmann_json_j["track_prefer_right"] = nlohmann_json_t.track_prefer_right;
        if (!nlohmann_json_t.track_geometry.empty())
            nlohmann_json_j["track_geometry"] = nlohmann_json_t.track_geometry;
    }
    friend void from_json(const nlohmann::json &nlohmann_json_j, Config &nlohmann_json_t) {
        if(nlohmann_json_j.contains("schema_version") &&
            (!nlohmann_json_j.at("schema_version").is_number_integer() || nlohmann_json_j.at("schema_version")!=1))
            throw std::invalid_argument("Unsupported schema_version; this build accepts version 1");
        nlohmann_json_t.schemaVersion=1;
        NLOHMANN_JSON_EXPAND(NLOHMANN_JSON_PASTE(NLOHMANN_JSON_FROM, ICAR_CONFIG_FIELDS))
        nlohmann_json_t.serial = nlohmann_json_j.value("serial", SerialConfig{});
        nlohmann_json_t.track_dark_surface = nlohmann_json_j.value("track_dark_surface", false);
        nlohmann_json_t.track_prefer_right = nlohmann_json_j.value("track_prefer_right", false);
        nlohmann_json_t.track_geometry = nlohmann_json_j.value("track_geometry", nlohmann::json::object());
        competition::vision_config_detail::number(nlohmann_json_j,"rowCutUp",nlohmann_json_t.rowCutUp,1,233);
        competition::vision_config_detail::number(nlohmann_json_j,"rowCutBottom",nlohmann_json_t.rowCutBottom,2,234);
        const auto c = nlohmann_json_j.value("competition", nlohmann::json::object());
        if(!c.is_object()) throw std::invalid_argument("competition must be an object");
        nlohmann_json_t.competitionVision = competition::VisionSettings::read(c.value("vision",nlohmann::json::object()));
        nlohmann_json_t.vehicleClearance = competition::VehicleClearanceSettings::read(c.value("vehicle_clearance",nlohmann::json::object()));
        nlohmann_json_t.validateVision();
    }

    
};
#undef ICAR_CONFIG_FIELDS


