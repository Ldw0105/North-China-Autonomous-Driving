#pragma once
#include "json.hpp"
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

// Capture only copies images into bounded RAM. Encoding and disk writes are
// explicitly invoked by main after actuator output has stopped.
class CameraRecording {
    struct Frame { cv::Mat raw, overlay; nlohmann::json metadata; };
    std::filesystem::path directory;
    std::deque<Frame> frames;
    size_t bytes = 0, dropped = 0, evicted = 0;
    const size_t byteLimit;
    bool rolling;
    void makeRoom(size_t required) {
        while(rolling && !frames.empty() && (bytes>=byteLimit || required>byteLimit-bytes)) {
            bytes-=frames.front().raw.total()*frames.front().raw.elemSize()+
                   frames.front().overlay.total()*frames.front().overlay.elemSize();
            frames.pop_front(); ++evicted;
        }
    }
public:
    explicit CameraRecording(const std::string &path,bool tail=false,size_t limit=192*1024*1024)
        : byteLimit(limit),rolling(tail) {
        if(!limit || limit>192*1024*1024)throw std::invalid_argument("Invalid camera buffer limit");
        if (path.empty()) return;
        directory = std::filesystem::absolute(path);
        if (std::filesystem::exists(directory))
            throw std::runtime_error("Camera recording directory already exists");
        std::filesystem::create_directories(directory / "raw");
        std::filesystem::create_directories(directory / "overlay");
        std::ofstream pending(directory / "recording.json");
        if (!pending) throw std::runtime_error("Camera recording directory is not writable");
        pending << "{\"status\":\"buffering\"}\n";
    }
    bool enabled() const { return !directory.empty(); }
    cv::Mat copyRaw(const cv::Mat &image) {
        if (!enabled()) return {};
        const size_t required = image.total() * image.elemSize() + 320 * 240 * 3;
        makeRoom(required);
        if (bytes >= byteLimit || required > byteLimit - bytes) { ++dropped; return {}; }
        return image.clone();
    }
    void append(cv::Mat raw, cv::Mat overlay, nlohmann::json metadata) {
        if (raw.empty()) return;
        const size_t required=raw.total()*raw.elemSize()+overlay.total()*overlay.elemSize();
        makeRoom(required);
        if(bytes>=byteLimit || required>byteLimit-bytes) {++dropped;return;}
        bytes += required;
        frames.push_back({std::move(raw),std::move(overlay),std::move(metadata)});
    }
    nlohmann::json save() {
        using Clock = std::chrono::steady_clock;
        const auto started = Clock::now();
        nlohmann::json result = {{"directory",directory.string()},{"frame_count",frames.size()},
            {"dropped_frames",dropped},{"buffer_bytes",bytes},{"byte_limit",byteLimit},
            {"mode",rolling?"rolling_tail":"initial_frames"},{"evicted_earlier_frames",evicted},
            {"status",frames.empty() ? "empty" : "saved"}};
        if (!frames.empty()) {
            const double first = frames.front().metadata.at("time_s").get<double>();
            const double last = frames.back().metadata.at("time_s").get<double>();
            const double fps = frames.size() > 1 && last > first
                ? std::clamp((frames.size()-1)/(last-first),1.0,120.0) : 20.0;
            const auto size = frames.front().raw.size();
            const auto rawVideo = directory / "camera_raw.avi";
            const auto overlayVideo = directory / "camera_overlay.avi";
            cv::VideoWriter rawWriter(rawVideo.string(),cv::VideoWriter::fourcc('M','J','P','G'),fps,size);
            cv::VideoWriter overlayWriter(overlayVideo.string(),cv::VideoWriter::fourcc('M','J','P','G'),fps,size);
            if (!rawWriter.isOpened() || !overlayWriter.isOpened())
                throw std::runtime_error("Camera recording video encoder could not open");
            std::ofstream index(directory / "index.jsonl");
            if (!index) throw std::runtime_error("Camera recording index open failed");
            for (auto &frame : frames) {
                std::ostringstream name;
                name << "frame_" << std::setfill('0') << std::setw(6)
                     << frame.metadata.at("frame").get<unsigned>() << ".jpg";
                const auto rawPath = std::filesystem::path("raw") / name.str();
                const auto overlayPath = std::filesystem::path("overlay") / name.str();
                auto drawn = frame.overlay.clone();
                std::ostringstream clock;
                clock << "f=" << frame.metadata.at("frame") << " t=" << std::fixed << std::setprecision(3)
                      << frame.metadata.at("time_s").get<double>();
                cv::putText(drawn,clock.str(),{4,72},cv::FONT_HERSHEY_SIMPLEX,.35,{0,255,255},1);
                const std::string evidence = std::string("raw=") + (frame.metadata.at("raw_track_valid").get<bool>() ? "1" : "0")
                    + " road=" + (frame.metadata.at("road_visible").get<bool>() ? "1" : "0");
                cv::putText(drawn,evidence,{4,88},cv::FONT_HERSHEY_SIMPLEX,.35,{0,255,255},1);
                if (!cv::imwrite((directory/rawPath).string(),frame.raw,{cv::IMWRITE_JPEG_QUALITY,92}) ||
                    !cv::imwrite((directory/overlayPath).string(),drawn,{cv::IMWRITE_JPEG_QUALITY,92}))
                    throw std::runtime_error("Camera recording frame save failed");
                rawWriter.write(frame.raw);
                cv::Mat videoFrame;
                cv::resize(drawn,videoFrame,size);
                overlayWriter.write(videoFrame);
                frame.metadata["raw_file"] = rawPath.generic_string();
                frame.metadata["overlay_file"] = overlayPath.generic_string();
                index << frame.metadata.dump() << '\n';
            }
            rawWriter.release(); overlayWriter.release(); index.flush();
            if (!index) throw std::runtime_error("Camera recording index write failed");
            result["raw_video"] = rawVideo.string();
            result["overlay_video"] = overlayVideo.string();
            result["index_file"] = (directory/"index.jsonl").string();
            result["video_fps"] = fps;
            result["width"] = size.width; result["height"] = size.height;
            result["first_frame_time_s"] = first; result["last_frame_time_s"] = last;
        }
        result["export_elapsed_s"] = std::chrono::duration<double>(Clock::now()-started).count();
        std::ofstream report(directory / "recording.json");
        report << result.dump(2) << '\n';
        if (!report) throw std::runtime_error("Camera recording report write failed");
        return result;
    }
};
