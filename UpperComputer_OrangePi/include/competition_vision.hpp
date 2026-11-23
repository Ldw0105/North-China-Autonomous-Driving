#pragma once
#include "competition_controller.hpp"
#include "../track/standard/standard.h"

namespace competition {
inline int edgeAtRow(const std::vector<POINT> &edge, int row) {
    int value = -1, difference = 16;
    for (const auto &point : edge) {
        const int d = std::abs(point.y - row);
        if (d < difference) { difference = d; value = point.x; }
    }
    return value;
}
inline void observeGeometry(const cv::Mat &frame, const Standard &track, const Settings &settings,
                            Observation &o) {
    const auto &v = track._config.competitionVision;
    if(frame.size()!=cv::Size(320,240) || frame.type()!=CV_8UC3) return;
    // Preserve each border before validating a pair for obstacle clearance.
    const int leftNear = edgeAtRow(track.pointsEdgeLeft, v.nearRow);
    const int rightNear = edgeAtRow(track.pointsEdgeRight, v.nearRow);
    o.laneLeft = leftNear;
    o.laneRight = rightNear;
    if (o.laneRight - o.laneLeft < v.minimumLaneWidth) o.laneLeft = o.laneRight = -1;
    cv::Mat gray, mask, edges;
    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    double low, high;
    cv::minMaxLoc(gray(cv::Rect(0,80,320,160)), &low, &high);
    if (high - low < v.contrastMin) return;
    cv::threshold(gray, mask, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    // Normalize the selected bay to the right before Canny/Hough, whose
    // segment selection otherwise differs between reflected images.
    if(settings.baySide>0)cv::flip(mask,mask,1);
    cv::Canny(mask, edges, v.cannyLow, v.cannyHigh);
    std::vector<cv::Vec4i> lines, bayLines;
    cv::HoughLinesP(edges, lines, 1, CV_PI / 180, v.houghVotes, v.houghMinLength, v.houghMaxGap);
    int roadLines = 0;
    bool outerBorder = false;
    for (const auto &line : lines) {
        const double x = (line[0] + line[2]) / 2.0, y = (line[1] + line[3]) / 2.0;
        const double dx = line[2] - line[0], dy = line[3] - line[1];
        if (y < v.bayMinY) continue;
        const double roadX=settings.baySide>0?319-x:x;
        if ((roadX < 120 || roadX > 200) && std::hypot(dx, dy) >= 45) ++roadLines;
        const bool selectedSide = x > v.baySideMinX;
        if (!selectedSide) continue;
        // Perspective makes the long bay border slanted, while distant
        // dividers can appear almost horizontal. Keep the three-line evidence
        // requirement without assuming image-vertical or steep dividers.
        if (std::abs(dy) >= v.bayOuterMinDy && std::abs(dx / dy) <= v.bayOuterMaxSlope) outerBorder = true;
        if (std::abs(dx) >= v.bayDividerMinDx && std::abs(dy / dx) >= v.bayDividerMinSlope && std::abs(dy / dx) <= v.bayDividerMaxSlope)
            bayLines.push_back(line);
    }
    // A junction can legitimately expose only one long boundary. Requiring
    // two Hough segments intermittently rejected that same stationary view,
    // even while the unchanged tracker retained a valid center path. Accept
    // its evidence only with a long boundary at the near observation row;
    // short/absent boundaries and low-contrast frames remain insufficient.
    const bool trackedBoundary = o.trackValid && track.t_CenterEdge_size >= 6 &&
        ((leftNear >= 0 && track.pointsEdgeLeft_size >= 60) ||
         (rightNear >= 0 && track.pointsEdgeRight_size >= 60));
    o.roadVisible = roadLines >= 2 || trackedBoundary;
    // Two separate parallel oblique dividers and an outer border describe a
    // candidate bay. A lone stripe/arrow cannot start a parking maneuver.
    const double sampleX = v.baySampleX;
    for (size_t a = 0; outerBorder && a < bayLines.size(); ++a) {
        const auto &u = bayLines[a];
        const double slopeU = double(u[3] - u[1]) / (u[2] - u[0]);
        const double yU = u[1] + slopeU * (sampleX - u[0]);
        for (size_t b = a + 1; b < bayLines.size(); ++b) {
            const auto &segment = bayLines[b];
            const double slopeV = double(segment[3] - segment[1]) / (segment[2] - segment[0]);
            const double yV = segment[1] + slopeV * (sampleX - segment[0]);
            if (std::abs(slopeU - slopeV) < v.bayParallelTolerance && std::abs(yU - yV) >= v.baySpacingMin &&
                std::abs(yU - yV) <= v.baySpacingMax && std::max(yU, yV) >= v.bayNearMinY)
                o.bayVisible = true;
        }
    }
    // A sustained opening on the configured exit side, with the opposite aisle
    // boundary still visible. Controller also enforces minimum travel and timeout.
    const auto left = track.pointsEdgeLeft.size(), right = track.pointsEdgeRight.size();
    o.exitVisible = o.trackValid && (settings.exitSide > 0
        ? right >= size_t(v.exitMinBoundaryPoints) && left < right*v.exitMissingRatio :
          left >= size_t(v.exitMinBoundaryPoints) && right < left*v.exitMissingRatio);
    // Ordinary bend anticipation uses the tracker's already selected corridor.
    // A junction's independent continuation overrides it in Controller::Cruise;
    // parking/branch maneuvers never use this steering correction.
    cv::Point previewTarget;
    o.curvePreviewValid=settings.curvePreviewEnabled && o.trackValid && o.roadVisible &&
        track.scene==Standard::NormalScene && std::max(left,right)>=60 &&
        track.previewSteering(settings.curvePreviewMetres,o.curvePreviewAngle,previewTarget);
    o.curvePreviewServo=o.trackServo;
    if(o.curvePreviewValid) {
        const float near=track.near_angle, far=o.curvePreviewAngle;
        // Do not weaken the current correction, or let a distant opposite bend
        // reverse a near correction. Tiny near angles may precede the curve.
        if(std::abs(far)>=2 && std::abs(far)>std::abs(near) && (far*near>=0 || std::abs(near)<3))
            o.curveLeadAngle=std::clamp((far-near)*settings.curvePreviewWeight,
                -settings.curvePreviewMaxLead,settings.curvePreviewMaxLead);
        o.curvePreviewServo=std::clamp(int(std::lround(o.trackServo+
            30*track._config.steering_p*o.curveLeadAngle)),3000,4700);
        // At the first real bend the inner border leaves view. The newly
        // selected one-border center briefly asks to turn OUT of the bend
        // (F61), while its farther part still clearly turns into it. Only
        // small near errors with a long surviving border get this fallback.
        o.curveBoundaryConflict=std::min(left,right)<60 && std::max(left,right)>=100 &&
            std::abs(near)<=8 && std::abs(far)>=2 && near*far<0;
        if(o.curveBoundaryConflict) {
            const float lead=std::clamp(far*settings.curvePreviewWeight,
                -settings.curvePreviewMaxLead,settings.curvePreviewMaxLead);
            const int forward=std::clamp(int(std::lround(3840+30*track._config.steering_p*lead)),3000,4700);
            o.curvePreviewServo=far>0?std::max(o.curvePreviewServo,forward):std::min(o.curvePreviewServo,forward);
        }
        o.curveApproach=std::abs(far)>=2 || std::abs(near)>=8;
    }
}
inline void drawDetections(cv::Mat &frame, const std::vector<PredictResult> &results) {
    for (const auto &d : results) {
        cv::rectangle(frame, {d.x,d.y,d.width,d.height}, {0,160,255}, 1);
        cv::putText(frame, d.label, {d.x,std::max(12,d.y)}, cv::FONT_HERSHEY_SIMPLEX, .32, {0,160,255});
    }
}
}


