#include "../include/camera_recording.hpp"
#include <cassert>
#include <iostream>

int main() {
    namespace fs=std::filesystem;
    const auto root=fs::temp_directory_path()/
        ("icar-camera-recording-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const cv::Mat image(480,640,CV_8UC3,cv::Scalar(50,60,70));
    const cv::Mat overlay(240,320,CV_8UC3,cv::Scalar(20,30,40));
    const size_t frameBytes=image.total()*image.elemSize()+overlay.total()*overlay.elemSize();
    for(bool tail:{false,true}) {
        const auto dir=root/(tail?"tail":"initial");
        CameraRecording recording(dir.string(),tail,3*frameBytes);
        for(unsigned n=1;n<=8;++n) {
            auto raw=recording.copyRaw(image);
            recording.append(std::move(raw),overlay.clone(),{{"frame",n},{"time_s",n*.05},
                {"raw_track_valid",true},{"road_visible",true}});
        }
        const auto report=recording.save();
        assert(report.at("frame_count")==3);
        assert(report.at("buffer_bytes")==3*frameBytes);
        assert(report.at("dropped_frames")== (tail?0:5));
        assert(report.at("evicted_earlier_frames")== (tail?5:0));
        assert(std::abs(report.at("first_frame_time_s").get<double>()-(tail?.3:.05))<1e-9);
        assert(std::abs(report.at("last_frame_time_s").get<double>()-(tail?.4:.15))<1e-9);
        std::ifstream index(dir/"index.jsonl");std::string line;
        for(unsigned expected=(tail?6:1);expected<=(tail?8:3);++expected) {
            assert(std::getline(index,line));const auto row=nlohmann::json::parse(line);
            assert(row.at("frame")==expected);
            assert(fs::is_regular_file(dir/row.at("raw_file").get<std::string>()));
        }
        assert(!std::getline(index,line));
    }
    fs::remove_all(root);
    std::cout<<"PASS: camera tail retains final frames within RAM limit; initial recording unchanged\n";
}
