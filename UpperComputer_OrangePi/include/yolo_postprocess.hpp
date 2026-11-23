#pragma once
#include "competition_labels.hpp"
#include "camera_image.hpp"
#include <opencv2/opencv.hpp>
#include <cmath>
#include <stdexcept>

namespace competition {
struct Letterbox {
    double scale;
    int left, top, width, height;
};
inline Letterbox letterboxSize(cv::Size source) {
    if (source.width <= 0 || source.height <= 0) throw std::invalid_argument("Empty YOLO image");
    const double scale = std::min(640.0 / source.width, 640.0 / source.height);
    const int w = int(std::round(source.width * scale));
    const int h = int(std::round(source.height * scale));
    return {scale, (640 - w) / 2, (640 - h) / 2, w, h};
}
inline cv::Mat makeYoloBlob(const cv::Mat &image, Letterbox &geometry) {
    const auto bgr=icar_runtime::cameraBgr(image);
    geometry = letterboxSize(bgr.size());
    cv::Mat padded(640, 640, CV_8UC3, cv::Scalar(114, 114, 114)), resized;
    cv::resize(bgr, resized, {geometry.width, geometry.height});
    resized.copyTo(padded(cv::Rect(geometry.left, geometry.top, geometry.width, geometry.height)));
    // RGB, float32, NCHW, [0,1]; no ImageNet mean/std normalization.
    return cv::dnn::blobFromImage(padded, 1.0 / 255.0, {640, 640}, {}, true, false, CV_32F);
}
inline std::vector<PredictResult> decodeYolo(const float *data, size_t candidates,
        const Letterbox &geometry, cv::Size source, float confidence, float iou) {
    std::array<std::vector<cv::Rect>, 14> boxes;
    std::array<std::vector<float>, 14> scores;
    for (size_t i = 0; i < candidates; ++i) {
        int type = -1;
        float probability = confidence;
        for (int cls = 0; cls < 14; ++cls) {
            const float p = data[(4 + cls) * candidates + i];
            if (std::isfinite(p) && p >= probability) { type = cls; probability = p; }
        }
        // There are no training samples for these three output channels.
        if (type < 0 || unsupportedGate(type)) continue;
        const float cx = data[i], cy = data[candidates + i];
        const float w = data[2 * candidates + i], h = data[3 * candidates + i];
        if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(w) ||
            !std::isfinite(h) || w <= 0 || h <= 0) continue;
        const double sx = 320.0 / source.width, sy = 240.0 / source.height;
        auto x = [&](double value) { return std::clamp((value - geometry.left) / geometry.scale * sx, 0.0, 320.0); };
        auto y = [&](double value) { return std::clamp((value - geometry.top) / geometry.scale * sy, 0.0, 240.0); };
        const int left = int(std::floor(x(cx - w / 2))), top = int(std::floor(y(cy - h / 2)));
        const int right = int(std::ceil(x(cx + w / 2))), bottom = int(std::ceil(y(cy + h / 2)));
        if (right <= left || bottom <= top) continue;
        boxes[type].emplace_back(left, top, right - left, bottom - top);
        scores[type].push_back(probability);
    }
    std::vector<PredictResult> results;
    // Suppression is per class: adjacent people and different sign types must
    // not suppress one another just because their boxes overlap.
    for (int cls = 0; cls < 14; ++cls) {
        std::vector<int> selected;
        cv::dnn::NMSBoxes(boxes[cls], scores[cls], confidence, iou, selected);
        for (int index : selected) {
            const auto &box = boxes[cls][index];
            results.push_back({cls, classNames[cls], scores[cls][index],
                               box.x, box.y, box.width, box.height});
        }
    }
    return results;
}
}
