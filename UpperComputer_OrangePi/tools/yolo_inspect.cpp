#include "../include/yolo_detector.hpp"
#include "../include/json.hpp"
#include <iostream>

// Local model verification only: never opens a camera or serial device.
int main(int argc, char **argv) {
    try {
        if (argc != 3) throw std::invalid_argument("yolo_inspect MODEL.onnx IMAGE");
        competition::YoloDetector detector(argv[1]);
        const auto image = cv::imread(argv[2]);
        auto results = detector.infer(image);
        nlohmann::json output = nlohmann::json::array();
        for (const auto &d : results) output.push_back({{"type",d.type},{"label",d.label},
            {"score",d.score},{"x",d.x},{"y",d.y},{"width",d.width},{"height",d.height}});
        std::cout << output.dump(2) << '\n';
        return 0;
    } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
