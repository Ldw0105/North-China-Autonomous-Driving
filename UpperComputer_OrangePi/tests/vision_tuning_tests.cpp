#include "../param/param.hpp"
#ifndef VISION_CONFIG_ONLY
#include "../include/competition_vision.hpp"
#include "../include/competition_entry_path.hpp"
#endif
#include <cassert>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#ifndef VISION_CONFIG_ONLY
using namespace competition;
#endif
static nlohmann::json configJson() {
    std::ifstream input(std::filesystem::path(__FILE__).parent_path().parent_path()/"param/config_competition_2026.json");
    nlohmann::json j; input>>j; return j;
}
static nlohmann::json identityGeometry() {
    return {{"pixels_per_meter",100},{"road_width_m",.45},{"vehicle_origin_x",160},{"vehicle_origin_y",220},
        {"image_points",{{0,0},{319,0},{0,239},{319,239}}},
        {"ground_points",{{0,0},{319,0},{0,239},{319,239}}}};
}
#ifndef VISION_CONFIG_ONLY
static void originClearanceRegression(nlohmann::json j) {
    cv::Mat image(240,320,CV_8UC3,cv::Scalar(255,255,255));
    cv::rectangle(image,{70,0,180,240},{0,0,0},-1);
    j["track_geometry"]=identityGeometry();j["track_geometry"]["vehicle_origin_x"]=135;
    j["competition"]["vehicle_clearance"]={{"enabled",true},{"width_m",1.4},{"length_m",.04},{"margin_m",.01},{"reference_from_rear_m",.02}};
    Standard track(j.get<Config>());
    // At the actual reference, the left side reaches x=64, outside road x>=70.
    assert(!planBranchRoutes(image,track,1).straight.observation.valid);
    j["track_geometry"]["vehicle_origin_x"]=160;Standard centered(j.get<Config>());
    assert(planBranchRoutes(image,centered,1).straight.observation.valid);
}
static void connectorClearanceRegression(nlohmann::json j) {
    j["track_geometry"]=identityGeometry();j["track_geometry"]["vehicle_origin_x"]=90;
    j["competition"]["vehicle_clearance"]={{"enabled",true},{"width_m",.1},{"length_m",.04},{"margin_m",.01},{"reference_from_rear_m",.02}};
    auto c=j.get<Config>();
    cv::Mat road=cv::Mat::zeros(240,320,CV_8U);cv::rectangle(road,{70,0,180,240},255,-1);
    cv::rectangle(road,{120,0,10,240},0,-1);
    // Actual pose and proposed path fit separately; their connector crosses a gap.
    assert(footprint_detail::poseFits(road,{90,220},-CV_PI/2,3,3,6));
    assert(!vehicleFitsGroundPath(road,{{160,220},{160,50}},c));
    cv::rectangle(road,{120,0,10,240},255,-1);
    assert(vehicleFitsGroundPath(road,{{160,220},{160,50}},c));
}
static void headingClearanceRegression(nlohmann::json j) {
    j["track_geometry"]=identityGeometry();j["track_geometry"]["vehicle_origin_x"]=90;j["track_geometry"]["vehicle_origin_y"]=120;
    j["competition"]["vehicle_clearance"]={{"enabled",true},{"width_m",.1},{"length_m",.4},{"margin_m",.01},{"reference_from_rear_m",.2}};
    auto c=j.get<Config>();
    cv::Mat road=cv::Mat::zeros(240,320,CV_8U);cv::rectangle(road,{50,110,220,21},255,-1);
    // The first path segment points right, but the actual vehicle points forward (-Y).
    assert(!footprint_detail::poseFits(road,{90,120},-CV_PI/2,21,21,6));
    assert(!vehicleFitsGroundPath(road,{{90,120},{220,120}},c));
    road.setTo(255);assert(vehicleFitsGroundPath(road,{{90,120},{220,120}},c));
}
static void headingRotationRegression(nlohmann::json j) {
    j["track_geometry"]=identityGeometry();j["track_geometry"]["vehicle_origin_x"]=90;j["track_geometry"]["vehicle_origin_y"]=120;
    j["competition"]["vehicle_clearance"]={{"enabled",true},{"width_m",.1},{"length_m",.4},{"margin_m",.01},{"reference_from_rear_m",.2}};
    auto c=j.get<Config>();
    cv::Mat road(240,320,CV_8U,cv::Scalar(255));cv::rectangle(road,{103,103,3,3},0,-1);
    assert(footprint_detail::poseFits(road,{90,120},-CV_PI/2,21,21,6));
    assert(footprint_detail::poseFits(road,{90,120},0,21,21,6));
    // Only the intermediate diagonal body orientation intersects this obstacle.
    assert(!vehicleFitsGroundPath(road,{{90,120},{220,120}},c));
    road.setTo(255);assert(vehicleFitsGroundPath(road,{{90,120},{220,120}},c));
}
static void smallIslandCompatibilityRegression(nlohmann::json j) {
    auto &branch=j["competition"]["vision"]["branch"];
    for(const char *key:{"island_min_width_px","island_min_height_px","island_min_area_px"})branch.erase(key);
    cv::Mat image(240,320,CV_8UC3,cv::Scalar(0,0,0));
    cv::rectangle(image,{0,70,20,10},{255,255,255},-1);
    Standard baseline(j.get<Config>());
    assert(planBranchRoutes(image,baseline,1).splitDetected);
    for(const auto &threshold:std::vector<std::pair<const char*,int>>{
        {"island_min_width_px",21},{"island_min_height_px",11},{"island_min_area_px",201}}) {
        auto tuned=j;tuned["competition"]["vision"]["branch"][threshold.first]=threshold.second;
        Standard track(tuned.get<Config>());
        assert(!planBranchRoutes(image,track,1).splitDetected);
    }
}
static void islandThresholdRegression(nlohmann::json j) {
    const auto project=std::filesystem::path(__FILE__).parent_path().parent_path();
    auto image=cv::imread((project/"tests/fixtures/parking_junction_choice_first_20261020.jpg").string());
    assert(!image.empty());cv::resize(image,image,{320,240});
    Standard baseline(j.get<Config>());assert(planBranchRoutes(image,baseline,1).splitDetected);
    for(const auto &threshold:std::vector<std::pair<const char*,int>>{
        {"island_min_width_px",279},{"island_min_height_px",214},{"island_min_area_px",76800}}) {
        auto tuned=j;tuned["competition"]["vision"]["branch"][threshold.first]=threshold.second;
        Standard track(tuned.get<Config>());
        assert(!planBranchRoutes(image,track,1).splitDetected);
    }
}
#endif
int main(int argc,char**argv) {
    const std::string mode=argc>1?argv[1]:"config";
    const std::vector<std::string> modes={"config"
#ifndef VISION_CONFIG_ONLY
        ,"crop","vision","ordinary_clearance","clearance","origin_clearance","connector_clearance",
        "heading_clearance","heading_rotation","island_thresholds","small_island"
#endif
    };
    if(std::find(modes.begin(),modes.end(),mode)==modes.end()) {
        std::cerr<<"Unknown vision test mode: "<<mode<<"\n";return 2;
    }
    auto j=configJson(); j["enAI"]=false; j["track_prefer_right"]=false;
    if(mode=="config") {
        auto future=j;future["schema_version"]=2;bool futureRejected=false;
        try{(void)future.get<Config>();}catch(const std::exception&){futureRejected=true;}
        assert(futureRejected);
        // The calibration tool preserves original measurements as evidence.
        auto calibrated=j; calibrated["track_geometry"]=identityGeometry();
        calibrated["track_geometry"]["evidence"]={{"image_size",{320,240}},{"vehicle_centered",true},{"road_width_cm",45}};
        calibrated["competition"]["vehicle_clearance"]={{"enabled",true},{"width_m",.2},{"length_m",.4},{"margin_m",.01},{"reference_from_rear_m",.2}};
        bool evidenceAccepted=false;
        try {
            const auto loaded=calibrated.get<Config>();
            evidenceAccepted=loaded.vehicleClearance.enabled && loaded.track_geometry.at("evidence").is_object();
        } catch(const std::exception &error) { std::cerr<<error.what()<<"\n"; }
        assert(evidenceAccepted);
        for(const auto &badEvidence:std::vector<nlohmann::json>{nullptr,12,"measured",nlohmann::json::array()}) {
            auto bad=calibrated;bad["track_geometry"]["evidence"]=badEvidence;bool evidenceRejected=false;
            try {(void)bad.get<Config>();}catch(const std::exception&){evidenceRejected=true;}
            assert(evidenceRejected);
        }
        auto unknownGeometry=calibrated;unknownGeometry["track_geometry"]["pixels_per_metre"]=100;
        bool unknownGeometryRejected=false;
        try {(void)unknownGeometry.get<Config>();}catch(const std::exception&){unknownGeometryRejected=true;}
        assert(unknownGeometryRejected);
        j["rowCutUp"]=70; j["rowCutBottom"]=130;
        auto encoded=nlohmann::json(j.get<Config>());
        assert(encoded.contains("rowCutUp") && encoded.at("rowCutUp")==70);
        for(const auto &bad:std::vector<nlohmann::json>{
            {{"vision",{{"bay",{{"unknown",1}}}}}},
            {{"vision",{{"branch",{{"unknown",1}}}}}},
            {{"vision",{{"edges",{{"canny_low",200},{"canny_high",100}}}}}},
            {{"vision",{{"exit",{{"missing_boundary_ratio",1}}}}}},
            {{"vision",{{"branch",{{"port_min_height_px",1.5}}}}}},
            {{"vehicle_clearance",{{"enabled","true"}}}},
            {{"vehicle_clearance",{{"length_m",-1}}}},
            {{"vision",{{"exit",{{"minimum_boundary_points",0}}}}}},
            {{"vehicle_clearance",{{"enabled",true}}}}}) {
            auto invalid=j; invalid["competition"].update(bad); bool rejected=false;
            try { (void)invalid.get<Config>(); } catch(const std::exception&) {rejected=true;}
            assert(rejected);
        }
        auto unanchored=j; unanchored["track_geometry"]=identityGeometry();
        unanchored["competition"]["vehicle_clearance"]={{"enabled",true},{"width_m",.2},{"length_m",.4}};
        bool unanchoredRejected=false;
        try {(void)unanchored.get<Config>();}catch(const std::exception&){unanchoredRejected=true;}
        assert(unanchoredRejected);
        auto invalid=j; invalid["rowCutUp"]=150; bool rejected=false;
        try {(void)invalid.get<Config>();}catch(const std::exception&){rejected=true;}
        assert(rejected);
        Config direct=j.get<Config>(); direct.track_geometry=identityGeometry();
        direct.vehicleClearance.enabled=true; bool directRejected=false;
        try {direct.validateVision();}catch(const std::exception&){directRejected=true;}
        assert(directRejected);
    }
#ifndef VISION_CONFIG_ONLY
else if(mode=="crop") {
        cv::Mat road(240,320,CV_8UC3,cv::Scalar(255,255,255));
        cv::rectangle(road,{70,0,180,240},{0,0,0},-1);
        std::vector<PredictResult> detections;
        Standard baseline(j.get<Config>()); baseline.run(road.clone(),detections,0);
        assert(!baseline.pointsEdgeRight.empty());
        j["rowCutUp"]=90; j["rowCutBottom"]=130;
        Standard cropped(j.get<Config>()); cropped.run(road.clone(),detections,0);
        assert(!cropped.pointsEdgeRight.empty());
        assert(cropped.pointsEdgeRight.front().y<=130);
        for(const auto &p:cropped.pointsEdgeRight)assert(p.y>=90);
        assert(cropped.pointsEdgeRight.size()<baseline.pointsEdgeRight.size());
    } else if(mode=="vision") {
        Settings settings; settings.baySide=-1;
        cv::Mat bay(240,320,CV_8UC3,cv::Scalar(0,0,0));
        cv::line(bay,{190,110},{300,145},{255,255,255},5);
        cv::line(bay,{190,180},{300,215},{255,255,255},5);
        cv::line(bay,{300,90},{300,235},{255,255,255},5);
        Standard base(j.get<Config>()); Observation first; observeGeometry(bay,base,settings,first);
        assert(first.bayVisible);
        j["competition"]["vision"]["bay"]["divider_spacing_min_px"]=110;
        j["competition"]["vision"]["exit"]["minimum_boundary_points"]=100;
        Standard tuned(j.get<Config>()); Observation second;
        tuned.pointsEdgeLeft.assign(80,POINT(70,170));
        second.trackValid=true; settings.exitSide=-1;
        observeGeometry(bay,tuned,settings,second);
        assert(!second.bayVisible && !second.exitVisible);
        base.pointsEdgeLeft.assign(80,POINT(70,170)); Observation exit; exit.trackValid=true;
        observeGeometry(bay,base,settings,exit); assert(exit.exitVisible);
        cv::Mat fork(240,320,CV_8UC3,cv::Scalar(255,255,255));
        std::vector<cv::Point> polygon{{65,239},{255,239},{215,145},{319,90},{319,45},{0,45},{0,90},{105,145}};
        cv::fillPoly(fork,std::vector<std::vector<cv::Point>>{polygon},{0,0,0});
        const auto project=std::filesystem::path(__FILE__).parent_path().parent_path();
        auto junction=cv::imread((project/"tests/fixtures/parking_junction_choice_first_20261020.jpg").string());
        assert(!junction.empty()); cv::resize(junction,junction,{320,240});
        assert(planBranchRoutes(junction,base,1).splitDetected);
        j["competition"]["vision"]["branch"]["port_min_height_px"]=210;
        Standard noPort(j.get<Config>()); assert(!planBranchRoutes(junction,noPort,1).splitDetected);
        islandThresholdRegression(configJson());smallIslandCompatibilityRegression(configJson());
    } else if(mode=="origin_clearance") {originClearanceRegression(j);
    } else if(mode=="connector_clearance") {connectorClearanceRegression(j);
    } else if(mode=="heading_clearance") {headingClearanceRegression(j);
    } else if(mode=="heading_rotation") {headingRotationRegression(j);
    } else if(mode=="small_island") {smallIslandCompatibilityRegression(j);
    } else if(mode=="island_thresholds") {islandThresholdRegression(j);
    } else if(mode=="ordinary_clearance") {
        cv::Mat road(240,320,CV_8UC3,cv::Scalar(255,255,255));
        cv::rectangle(road,{70,0,180,240},{0,0,0},-1);
        j["track_geometry"]=identityGeometry(); j["elem_order"]={-1};
        std::vector<PredictResult> none;
        Standard baseline(j.get<Config>()); assert(baseline.run(road.clone(),none,0).track_valid);
        j["competition"]["vehicle_clearance"]={{"enabled",true},{"width_m",2.5},{"length_m",.1},{"margin_m",.01},{"reference_from_rear_m",.05}};
        Standard wide(j.get<Config>()); const auto rejected=wide.run(road.clone(),none,0);
        assert(!rejected.track_valid && rejected.speed==0);
        j["competition"]["vehicle_clearance"]["width_m"]=.2;
        Standard small(j.get<Config>()); assert(small.run(road.clone(),none,0).track_valid);
    } else if(mode=="clearance") {
        cv::Mat fork(240,320,CV_8UC3,cv::Scalar(255,255,255));
        std::vector<cv::Point> polygon{{65,239},{255,239},{215,145},{319,90},{319,45},{0,45},{0,90},{105,145}};
        cv::fillPoly(fork,std::vector<std::vector<cv::Point>>{polygon},{0,0,0});
        Standard legacy(j.get<Config>()); const auto before=planBranchRoutes(fork,legacy,1);
        assert(before.turn.observation.valid);
        j["track_geometry"]=identityGeometry(); j["elem_order"]={-1};
        // Synthetic dimensions are a test fixture, not a measurement of the car.
        j["competition"]["vehicle_clearance"]={{"enabled",true},{"width_m",2.5},{"length_m",.4},{"margin_m",.02},{"reference_from_rear_m",.2}};
        Standard wide(j.get<Config>()); const auto after=planBranchRoutes(fork,wide,1);
        assert(!after.turn.observation.valid && !after.straight.observation.valid);
        cv::Mat straightRoad(240,320,CV_8UC3,cv::Scalar(255,255,255));
        cv::rectangle(straightRoad,{70,0,180,240},{0,0,0},-1);
        j["competition"]["vehicle_clearance"]={{"enabled",true},{"width_m",.2},{"length_m",.04},{"margin_m",.01},{"reference_from_rear_m",.02}};
        Standard small(j.get<Config>());
        assert(planBranchRoutes(straightRoad,small,1).straight.observation.valid);
        auto roadMask=branch_detail::roadMask(straightRoad,true);
        const std::vector<cv::Point> segment{{160,210},{160,50}};
        assert(vehicleFitsImagePath(roadMask,segment,small._config));
        // An interior obstacle misses the path center and the body's corners.
        // Full-area sweep must still reject it between the two path samples.
        cv::rectangle(roadMask,{164,120,3,3},0,-1);
        assert(roadMask.at<unsigned char>(120,160));
        assert(!vehicleFitsImagePath(roadMask,segment,small._config));
        j["competition"]["vehicle_clearance"]["length_m"]=.8;
        j["competition"]["vehicle_clearance"]["reference_from_rear_m"]=.4;
        Standard tooLong(j.get<Config>());
        assert(!planBranchRoutes(straightRoad,tooLong,1).straight.observation.valid);
        originClearanceRegression(j);connectorClearanceRegression(j);headingClearanceRegression(j);headingRotationRegression(j);
    }
#endif
    std::cout<<"PASS: vision tuning "<<mode<<"\n";
}















