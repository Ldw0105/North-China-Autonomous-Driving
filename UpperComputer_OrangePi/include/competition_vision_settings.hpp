#pragma once
#include "json.hpp"
#include <cmath>
#include <stdexcept>
#include <string>
namespace competition {
namespace vision_config_detail {
inline void keys(const nlohmann::json &j,const nlohmann::json &defaults,const std::string &path) {
    if(!j.is_object())throw std::invalid_argument(path+" must be an object");
    for(auto it=j.begin();it!=j.end();++it)if(!defaults.contains(it.key()))
        throw std::invalid_argument("Unknown "+path+" key: "+it.key());
}
template<class T> inline void number(const nlohmann::json &j,const char *key,T &v,double lo,double hi) {
    if(!j.contains(key))return;
    const auto &x=j.at(key);
    if(!x.is_number() || (std::is_integral<T>::value && !x.is_number_integer()))throw std::invalid_argument(std::string("Invalid ")+key);
    const double n=x.get<double>();
    if(!std::isfinite(n)||n<lo||n>hi)throw std::invalid_argument(std::string("Invalid ")+key);
    v=x.get<T>();
}
}
struct VisionSettings {
    int contrastMin=35, nearRow=170, minimumLaneWidth=50;
    int cannyLow=50,cannyHigh=150,houghVotes=25,houghMinLength=40,houghMaxGap=12;
    int bayMinY=80,baySideMinX=180,bayOuterMinDy=60,bayDividerMinDx=40,baySampleX=230;
    double bayOuterMaxSlope=.7,bayDividerMinSlope=.05,bayDividerMaxSlope=1.5,bayParallelTolerance=.2;
    int baySpacingMin=25,baySpacingMax=130,bayNearMinY=145;
    int exitMinBoundaryPoints=60; double exitMissingRatio=.5;
    int branchContrastMin=35,branchPortMinHeight=14,branchPortMaxTop=185,branchIslandMinWidth=1,branchIslandMinHeight=1,branchIslandMinArea=80;
    nlohmann::json toJson()const {
        return {{"contrast_min",contrastMin},{"near_row",nearRow},{"minimum_lane_width_px",minimumLaneWidth},
            {"edges",{{"canny_low",cannyLow},{"canny_high",cannyHigh},{"hough_votes",houghVotes},{"hough_min_length_px",houghMinLength},{"hough_max_gap_px",houghMaxGap}}},
            {"bay",{{"minimum_y",bayMinY},{"side_min_x",baySideMinX},{"outer_min_dy_px",bayOuterMinDy},{"outer_max_dx_dy",bayOuterMaxSlope},{"divider_min_dx_px",bayDividerMinDx},{"divider_min_abs_slope",bayDividerMinSlope},{"divider_max_abs_slope",bayDividerMaxSlope},{"parallel_tolerance",bayParallelTolerance},{"sample_x",baySampleX},{"divider_spacing_min_px",baySpacingMin},{"divider_spacing_max_px",baySpacingMax},{"near_min_y",bayNearMinY}}},
            {"exit",{{"minimum_boundary_points",exitMinBoundaryPoints},{"missing_boundary_ratio",exitMissingRatio}}},
            {"branch",{{"contrast_min",branchContrastMin},{"port_min_height_px",branchPortMinHeight},{"port_max_top_y",branchPortMaxTop},{"island_min_width_px",branchIslandMinWidth},{"island_min_height_px",branchIslandMinHeight},{"island_min_area_px",branchIslandMinArea}}}};
    }
    static VisionSettings read(const nlohmann::json &j) {
        VisionSettings s; const auto d=s.toJson(); using namespace vision_config_detail;
        keys(j,d,"competition.vision");
        number(j,"contrast_min",s.contrastMin,1,255);number(j,"near_row",s.nearRow,0,239);number(j,"minimum_lane_width_px",s.minimumLaneWidth,1,319);
        for(const char *group:{"edges","bay","exit","branch"})if(j.contains(group))keys(j.at(group),d.at(group),std::string("competition.vision.")+group);
        if(j.contains("edges")) {const auto &v=j.at("edges");
            number(v,"canny_low",s.cannyLow,0,255);number(v,"canny_high",s.cannyHigh,1,255);number(v,"hough_votes",s.houghVotes,1,1000);number(v,"hough_min_length_px",s.houghMinLength,1,400);number(v,"hough_max_gap_px",s.houghMaxGap,0,100);
        }
        if(j.contains("bay")) {const auto &v=j.at("bay");
            number(v,"minimum_y",s.bayMinY,0,239);number(v,"side_min_x",s.baySideMinX,0,318);number(v,"outer_min_dy_px",s.bayOuterMinDy,1,239);number(v,"outer_max_dx_dy",s.bayOuterMaxSlope,.001,10);number(v,"divider_min_dx_px",s.bayDividerMinDx,1,319);number(v,"divider_min_abs_slope",s.bayDividerMinSlope,0,10);number(v,"divider_max_abs_slope",s.bayDividerMaxSlope,.001,10);number(v,"parallel_tolerance",s.bayParallelTolerance,.001,10);number(v,"sample_x",s.baySampleX,0,319);number(v,"divider_spacing_min_px",s.baySpacingMin,1,239);number(v,"divider_spacing_max_px",s.baySpacingMax,1,239);number(v,"near_min_y",s.bayNearMinY,0,239);
        }
        if(j.contains("exit")) {const auto &v=j.at("exit");number(v,"minimum_boundary_points",s.exitMinBoundaryPoints,1,2000);number(v,"missing_boundary_ratio",s.exitMissingRatio,.001,.999);}
        if(j.contains("branch")) {const auto &v=j.at("branch");number(v,"contrast_min",s.branchContrastMin,1,255);number(v,"port_min_height_px",s.branchPortMinHeight,1,210);number(v,"port_max_top_y",s.branchPortMaxTop,30,239);number(v,"island_min_width_px",s.branchIslandMinWidth,1,279);number(v,"island_min_height_px",s.branchIslandMinHeight,1,214);number(v,"island_min_area_px",s.branchIslandMinArea,1,76800);}
        if(s.cannyLow>=s.cannyHigh || s.baySpacingMin>s.baySpacingMax || s.bayDividerMinSlope>=s.bayDividerMaxSlope)
            throw std::invalid_argument("Inverted competition.vision thresholds");
        return s;
    }
};
struct VehicleClearanceSettings {
    bool enabled=false;
    // Zero means unmeasured; no physical vehicle dimensions are assumed.
    double widthM=0,lengthM=0,marginM=0,referenceFromRearM=-1;
    nlohmann::json toJson()const{return {{"enabled",enabled},{"width_m",widthM},{"length_m",lengthM},{"margin_m",marginM},{"reference_from_rear_m",referenceFromRearM}};}
    static VehicleClearanceSettings read(const nlohmann::json &j) {
        VehicleClearanceSettings s;using namespace vision_config_detail;keys(j,s.toJson(),"competition.vehicle_clearance");
        if(j.contains("enabled")) {if(!j.at("enabled").is_boolean())throw std::invalid_argument("vehicle_clearance.enabled must be boolean");s.enabled=j.at("enabled").get<bool>();}
        number(j,"width_m",s.widthM,0,10);number(j,"length_m",s.lengthM,0,10);number(j,"margin_m",s.marginM,0,2);
        number(j,"reference_from_rear_m",s.referenceFromRearM,-1,10);
        if(s.enabled && (s.referenceFromRearM<0 || s.referenceFromRearM>s.lengthM))throw std::invalid_argument("Enabled vehicle_clearance needs reference_from_rear_m within the measured body");
        if(s.enabled && (s.widthM<=0 || s.lengthM<=0))throw std::invalid_argument("Enabled vehicle_clearance needs measured positive width_m and length_m");
        return s;
    }
    void validateGeometry(const nlohmann::json &g)const {
        if(!enabled)return;
        const nlohmann::json required={{"pixels_per_meter",0},{"road_width_m",0},{"vehicle_origin_x",0},{"vehicle_origin_y",0},{"image_points",{}},{"ground_points",{}},{"evidence",nlohmann::json::object()}};
        vision_config_detail::keys(g,required,"track_geometry");
        if(g.contains("evidence") && !g.at("evidence").is_object())
            throw std::invalid_argument("track_geometry.evidence must be an object");
        auto scalar=[&](const char *key,double low,double high) {double value=0;if(!g.contains(key))throw std::invalid_argument(std::string("Missing track_geometry.")+key);vision_config_detail::number(g,key,value,low,high);};
        scalar("pixels_per_meter",50,500);scalar("road_width_m",.1,2);scalar("vehicle_origin_x",0,319);scalar("vehicle_origin_y",0,239);
        for(const char *key:{"image_points","ground_points"}) {
            if(!g.contains(key)||!g.at(key).is_array()||g.at(key).size()!=4)throw std::invalid_argument("Clearance needs four calibration points");
            const auto &q=g.at(key);double x[4],y[4]; const int order[4]={0,1,3,2};
            for(int i=0;i<4;++i){const auto&p=q.at(order[i]);if(!p.is_array()||p.size()!=2||!p[0].is_number()||!p[1].is_number())throw std::invalid_argument("Calibration point must be numeric [x,y]");x[i]=p[0].get<double>();y[i]=p[1].get<double>();if(!std::isfinite(x[i])||!std::isfinite(y[i])||x[i]<0||x[i]>319||y[i]<0||y[i]>239)throw std::invalid_argument("Calibration point out of frame");}
            double sign=0,area=0;for(int i=0;i<4;++i){int b=(i+1)%4,c=(i+2)%4;const double cross=(x[b]-x[i])*(y[c]-y[b])-(y[b]-y[i])*(x[c]-x[b]);if(std::abs(cross)<1e-8 || (sign && sign*cross<0))throw std::invalid_argument("Calibration quad must be convex");sign=cross;area+=x[i]*y[b]-x[b]*y[i];}
            if(std::abs(area)<50)throw std::invalid_argument("Calibration quad too small");
        }
    }
};
}



