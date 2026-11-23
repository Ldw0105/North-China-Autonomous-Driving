#pragma once
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace icar_runtime {
// Keep color input unchanged; mono becomes three identical channels so existing
// tracking, overlays and the RGB-trained ONNX model share one image contract.
inline cv::Mat cameraBgr(const cv::Mat &image) {
    if(image.empty() || (image.type()!=CV_8UC1 && image.type()!=CV_8UC3))
        throw std::invalid_argument("Camera/YOLO expects uint8 grayscale or BGR");
    if(image.type()==CV_8UC3)return image;
    cv::Mat bgr;
    cv::cvtColor(image,bgr,cv::COLOR_GRAY2BGR);
    return bgr;
}
}
