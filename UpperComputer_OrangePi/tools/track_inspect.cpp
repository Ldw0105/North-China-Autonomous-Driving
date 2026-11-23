// Offline geometry diagnostics only: opens an image, never a serial port.
#include "../track/standard/standard.h"

static nlohmann::json points(const std::vector<POINT> &values) {
    auto output = nlohmann::json::array();
    for (const auto &point : values) output.push_back({point.x, point.y});
    return output;
}

int main(int argc, char **argv) {
    try {
        if (argc != 5) throw std::invalid_argument("track_inspect CONFIG IMAGE REPORT OVERLAY");
        std::ifstream file(argv[1]);
        if (!file) throw std::runtime_error("Config open failed");
        nlohmann::json json;
        file >> json;
        Config config = json.get<Config>();
        config.debug = config.saveImg = config.en_show = false;
        cv::Mat image = cv::imread(argv[2]);
        if (image.empty()) throw std::runtime_error("Image open failed");
        if (std::abs(double(image.cols) / image.rows - 4.0/3.0) > .02)
            throw std::runtime_error("Image must be 4:3");
        cv::resize(image, image, {320, 240});
        Standard track(config);
        std::vector<PredictResult> predictions;
        auto result = track.run(image.clone(), predictions, 0);
        nlohmann::json report = {
            {"track_valid", result.track_valid}, {"selected_side", int(track.trackState)},
            {"center_source", track.trackState == Standard::TRACK_BOTH ? "both" :
                              track.trackState == Standard::TRACK_LEFT ? "left" : "right"},
            {"track_geometry", config.track_geometry},
            {"aim_angle_deg", track.aim_angle}, {"legacy_pwm", result.pwm},
            {"left_raw", points(track.pointsEdgeLeft)},
            {"right_raw", points(track.pointsEdgeRight)},
            {"left_ipm", points(track.t_pointsEdgeLeft)},
            {"right_ipm", points(track.t_pointsEdgeRight)},
            {"left_center_ipm", points(track.t_left_CenterEdge)},
            {"right_center_ipm", points(track.t_right_CenterEdge)},
            {"both_center_ipm", points(track.t_both_CenterEdge)},
            {"selected_center_ipm", points(track.t_CenterEdge)}
        };
        cv::Mat drawn = image.clone();
        auto draw = [&](const std::vector<POINT> &values, cv::Scalar color, bool ipm) {
            for (const auto &point : values) {
                int x = point.x, y = point.y;
                if (ipm && !track.general.Reverse_transf(x, y, point.x, point.y)) continue;
                cv::circle(drawn, {x, y}, 1, color, -1);
            }
        };
        draw(track.pointsEdgeLeft, {0,0,255}, false);
        draw(track.pointsEdgeRight, {255,255,0}, false);
        draw(track.t_left_CenterEdge, {0,165,255}, true);
        draw(track.t_right_CenterEdge, {255,0,255}, true);
        draw(track.t_both_CenterEdge, {255,255,255}, true);
        draw(track.t_CenterEdge, {0,255,0}, true);
        cv::line(drawn, {160,0}, {160,239}, {90,90,90}, 1);
        std::ofstream output(argv[3]);
        if (!output) throw std::runtime_error("Report open failed");
        output << report.dump(2) << '\n';
        if (!cv::imwrite(argv[4], drawn)) throw std::runtime_error("Overlay write failed");
        std::cout << "valid=" << result.track_valid << " side=" << int(track.trackState)
                  << " angle=" << track.aim_angle << '\n';
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
