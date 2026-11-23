// Offline camera/edge-seeding diagnostic. No camera, serial or actuator access.
#include "../track/standard/standard.h"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>

static nlohmann::json edgePoints(const std::vector<POINT> &points, int count) {
    auto out = nlohmann::json::array();
    for (int i = 0; i < std::min(count,int(points.size())); ++i) out.push_back({points[i].x,points[i].y});
    return out;
}
int main(int argc, char **argv) {
    try {
        if (argc != 4) throw std::runtime_error("CONFIG RECORDING_DIRECTORY REPORT.json");
        std::ifstream input(argv[1]); nlohmann::json json; input >> json;
        Config config = json.get<Config>();
        config.enAI = config.debug = config.saveImg = config.en_show = config.track_prefer_right = false;
        const std::vector<int> rows{90,110,130,150,170};
        std::vector<std::unique_ptr<Standard>> trackers;
        for (int row : rows) {
            auto track = std::make_unique<Standard>(config);
            track->rowCutBottom = row; // Diagnostic only; each independent tracker retains its own history.
            trackers.push_back(std::move(track));
        }
        const std::filesystem::path directory(argv[2]);
        std::ifstream index(directory / "index.jsonl");
        if (!index) throw std::runtime_error("Recording index unavailable");
        nlohmann::json frames = nlohmann::json::array();
        std::vector<PredictResult> empty;
        std::string line;
        while (std::getline(index,line)) {
            const auto saved = nlohmann::json::parse(line);
            cv::Mat image = cv::imread((directory / saved.at("raw_file").get<std::string>()).string());
            if (image.empty()) throw std::runtime_error("Raw image unavailable");
            const cv::Size originalSize = image.size();
            cv::resize(image,image,{320,240});
            auto variants = nlohmann::json::array();
            for (size_t i = 0; i < rows.size(); ++i) {
                auto &track = *trackers[i];
                track.x0 = track.x1 = track.y0 = track.y1 = -1;
                const auto result = track.run(image.clone(),empty,0);
                variants.push_back({{"search_row",rows[i]},{"left_count",track.pointsEdgeLeft_size},
                    {"right_count",track.pointsEdgeRight_size},{"left_seed",{track.x0,track.y0}},
                    {"right_seed",{track.x1,track.y1}},{"track_valid",result.track_valid},
                    {"left",edgePoints(track.pointsEdgeLeft,track.pointsEdgeLeft_size)},
                    {"right",edgePoints(track.pointsEdgeRight,track.pointsEdgeRight_size)}});
            }
            frames.push_back({{"frame",saved.at("frame")},{"time_s",saved.at("time_s")},
                {"raw_file",saved.at("raw_file")},{"original_size",{originalSize.width,originalSize.height}},
                {"variants",variants}});
        }
        std::ofstream output(argv[3]);
        output << nlohmann::json({{"serial_enabled",false},{"live_camera_opened",false},
            {"image_processing","full-frame 4:3 resize only; no additional crop"},
            {"interpretation","Alternate seeds locate visible edge candidates; their presence does not establish the identity of the intended branch or recreate an out-of-frame boundary."},
            {"frames",frames}}).dump(2) << '\n';
        std::cout << "frames=" << frames.size() << " search_rows=90,110,130,150,170 no_serial=true\n";
    } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
