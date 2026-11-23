#pragma once
#include "../param/param.hpp"
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <vector>
namespace competition {
namespace footprint_detail {
inline cv::Mat transform(const Config &config) {
    const auto &g=config.track_geometry;
    std::array<cv::Point2f,4> image,ground;
    for(int i=0;i<4;++i) {
        image[i]={g.at("image_points")[i][0].get<float>(),g.at("image_points")[i][1].get<float>()};
        ground[i]={g.at("ground_points")[i][0].get<float>(),g.at("ground_points")[i][1].get<float>()};
    }
    return cv::getPerspectiveTransform(image.data(),ground.data());
}
// One extra raster cell covers rounding, polygon rasterization and subpixel
// sweep sampling. Unknown/out-of-frame ground is never treated as free road.
inline bool poseFits(const cv::Mat &ground,cv::Point2d anchor,double heading,
                     double front,double rear,double halfWidth) {
    const cv::Point2d forward(std::cos(heading),std::sin(heading)),side(-forward.y,forward.x);
    const std::array<cv::Point2d,4> corners={anchor+forward*front+side*halfWidth,
        anchor+forward*front-side*halfWidth,anchor-forward*rear-side*halfWidth,anchor-forward*rear+side*halfWidth};
    double minX=1e9,minY=1e9,maxX=-1e9,maxY=-1e9;
    for(const auto &p:corners) {
        if(!std::isfinite(p.x)||!std::isfinite(p.y))return false;
        minX=std::min(minX,p.x);minY=std::min(minY,p.y);maxX=std::max(maxX,p.x);maxY=std::max(maxY,p.y);
    }
    if(minX<1 || minY<1 || maxX>ground.cols-2 || maxY>ground.rows-2)return false;
    const cv::Rect roi(int(std::floor(minX))-1,int(std::floor(minY))-1,
        int(std::ceil(maxX))-int(std::floor(minX))+3,int(std::ceil(maxY))-int(std::floor(minY))+3);
    cv::Mat body=cv::Mat::zeros(roi.size(),CV_8U);
    std::vector<cv::Point> raster;
    for(const auto &p:corners)raster.emplace_back(cvRound(p.x)-roi.x,cvRound(p.y)-roi.y);
    cv::fillConvexPoly(body,raster,255,cv::LINE_8);
    cv::dilate(body,body,cv::Mat::ones(3,3,CV_8U));
    cv::Mat blocked;cv::bitwise_not(ground(roi),blocked);cv::bitwise_and(blocked,body,blocked);
    return cv::countNonZero(blocked)==0;
}
}
// Path anchors refer to the measured reference_from_rear_m point, not to a
// guessed body center. Includes the full longitudinal body and safety margin.
// Calibration point order defines the current forward axis: far-row midpoint
// minus near-row midpoint (the supplied calibration tool uses ground -Y).
// Every proposed route is connected to the calibrated current vehicle reference;
// current pose and rotation into its first segment are checked, not assumed.
inline bool vehicleFitsGroundPath(const cv::Mat &road,const std::vector<cv::Point2d> &path,const Config &config) {
    const auto &s=config.vehicleClearance;
    if(!s.enabled)return true; // Legacy pixel-center checks make no vehicle-clearance claim.
    config.validateVision();
    if(road.size()!=cv::Size(320,240)||road.type()!=CV_8U||path.size()<2)return false;
    cv::Mat ground;
    cv::warpPerspective(road,ground,footprint_detail::transform(config),{320,240},cv::INTER_NEAREST,cv::BORDER_CONSTANT,0);
    const double ppm=config.track_geometry.at("pixels_per_meter").get<double>();
    const double front=(s.lengthM-s.referenceFromRearM+s.marginM)*ppm;
    const double rear=(s.referenceFromRearM+s.marginM)*ppm;
    const double halfWidth=(s.widthM/2+s.marginM)*ppm;
    const double radius=std::hypot(std::max(front,rear),halfWidth);
    const auto &geometry=config.track_geometry;
    const cv::Point2d origin(geometry.at("vehicle_origin_x").get<double>(),geometry.at("vehicle_origin_y").get<double>());
    const auto &quad=geometry.at("ground_points");
    const double forwardX=quad[0][0].get<double>()+quad[1][0].get<double>()-quad[2][0].get<double>()-quad[3][0].get<double>();
    const double forwardY=quad[0][1].get<double>()+quad[1][1].get<double>()-quad[2][1].get<double>()-quad[3][1].get<double>();
    if(std::hypot(forwardX,forwardY)<1e-8)return false;
    double lastHeading=std::atan2(forwardY,forwardX);
    if(!footprint_detail::poseFits(ground,origin,lastHeading,front,rear,halfWidth))return false;
    std::vector<cv::Point2d> connected{origin};
    connected.insert(connected.end(),path.begin(),path.end());
    bool haveSegment=false;
    for(size_t i=1;i<connected.size();++i) {
        const auto delta=connected[i]-connected[i-1]; const double distance=cv::norm(delta);
        if(!std::isfinite(distance))return false;
        if(distance<1e-8)continue;
        const double heading=std::atan2(delta.y,delta.x);
        {
            const double turn=std::remainder(heading-lastHeading,2*CV_PI);
            const int turns=std::max(1,int(std::ceil(std::abs(turn)*radius/.5)));
            for(int k=0;k<=turns;++k)
                if(!footprint_detail::poseFits(ground,connected[i-1],lastHeading+turn*k/turns,front,rear,halfWidth))return false;
        }
        const int steps=std::max(1,int(std::ceil(distance/.5)));
        for(int k=0;k<=steps;++k)
            if(!footprint_detail::poseFits(ground,connected[i-1]+delta*(double(k)/steps),heading,front,rear,halfWidth))return false;
        haveSegment=true;lastHeading=heading;
    }
    return haveSegment;
}
inline bool vehicleFitsImagePath(const cv::Mat &road,const std::vector<cv::Point> &path,const Config &config) {
    if(!config.vehicleClearance.enabled)return true;
    config.validateVision();
    if(path.size()<2)return false;
    std::vector<cv::Point2d> image,ground;
    for(const auto &p:path)image.emplace_back(p.x,p.y);
    cv::perspectiveTransform(image,ground,footprint_detail::transform(config));
    return vehicleFitsGroundPath(road,ground,config);
}
}


