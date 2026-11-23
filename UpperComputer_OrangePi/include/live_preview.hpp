#pragma once
#include "json.hpp"
#include <opencv2/opencv.hpp>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <condition_variable>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>
#include <unistd.h>

namespace icar_runtime {
// The capture thread only samples/copies and renders. One worker owns all
// encoders and files; replacing its single pending pair bounds RAM and latency.
class LivePreview {
    using Clock=std::chrono::steady_clock;
    struct Frame {
        cv::Mat raw, overlay;
        unsigned number=0;
        double capturedSeconds=0;
    };
    static constexpr uintmax_t recordingByteLimit=256ULL*1024*1024;
    std::string jpegPath, recordingPath, jpegError, recordingError;
    std::atomic<bool> jpegActive{false}, recordingActive{false}, stopping{false};
    std::atomic<uint64_t> published{0}, dropped{0};
    mutable std::mutex mutex;
    std::condition_variable wake;
    std::thread worker;
    Frame pending;
    Clock::time_point nextCapture{};
    cv::VideoWriter rawWriter, overlayWriter;
    std::ofstream index;
    bool ownsDirectory=false;
    bool jpegErrorLogged=false, recordingErrorLogged=false;
    uint64_t recorded=0;
    uintmax_t recordingBytes=0;
    double firstCapture=0, lastCapture=0;
    cv::Size rawSize, overlaySize;

    void fail(bool jpeg,const char *message) noexcept {
        (jpeg?jpegActive:recordingActive).store(false);
        try {
            std::lock_guard<std::mutex> guard(mutex);
            auto &error=jpeg?jpegError:recordingError;
            if(error.empty())error=message;
        } catch(...) {}
        wake.notify_all();
    }
    void failBoth(const char *message) noexcept {
        if(!jpegPath.empty())fail(true,message);
        if(!recordingPath.empty())fail(false,message);
    }
    void reportErrors() noexcept {
        try {
            std::string jpeg,recording;
            { std::lock_guard<std::mutex> guard(mutex); jpeg=jpegError; recording=recordingError; }
            if(!jpegErrorLogged && !jpeg.empty()) {
                std::cerr << "[Preview] JPEG disabled: " << jpeg << '\n'; jpegErrorLogged=true;
            }
            if(!recordingErrorLogged && !recording.empty()) {
                std::cerr << "[Preview] recording disabled: " << recording << '\n'; recordingErrorLogged=true;
            }
        } catch(...) {}
    }
    void writeJpeg(const cv::Mat &image) {
        std::vector<unsigned char> bytes;
        if(!cv::imencode(".jpg",image,bytes,{cv::IMWRITE_JPEG_QUALITY,80}))
            throw std::runtime_error("Preview JPEG encoding failed");
        std::string pattern=jpegPath+".tmp-XXXXXX";
        std::vector<char> name(pattern.begin(),pattern.end()); name.push_back('\0');
        const int descriptor=::mkstemp(name.data());
        if(descriptor<0)throw std::runtime_error("Cannot create preview temporary file");
        struct TemporaryFile {
            int descriptor; const char *name;
            ~TemporaryFile() { if(descriptor>=0)::close(descriptor); ::unlink(name); }
        } temporary{descriptor,name.data()};
        size_t offset=0;
        while(offset<bytes.size()) {
            const auto count=::write(descriptor,bytes.data()+offset,bytes.size()-offset);
            if(count<0 && errno==EINTR)continue;
            if(count<=0)throw std::runtime_error("Preview JPEG write failed");
            offset+=size_t(count);
        }
        temporary.descriptor=-1;
        if(::close(descriptor)!=0)throw std::runtime_error("Preview JPEG close failed");
        // The temporary file is in the destination directory; readers see a
        // complete old or new JPEG even while a frame is being encoded/written.
        if(std::rename(name.data(),jpegPath.c_str())!=0)
            throw std::runtime_error("Preview JPEG rename failed");
    }
    uintmax_t currentRecordingBytes() const {
        namespace fs=std::filesystem;
        uintmax_t bytes=0;
        for(const char *name:{"camera_raw.avi","camera_overlay.avi","index.jsonl"}) {
            const auto path=fs::path(recordingPath)/name;
            if(fs::exists(path))bytes+=fs::file_size(path);
        }
        return bytes;
    }
    void writeRecording(const Frame &frame) {
        namespace fs=std::filesystem;
        const auto directory=fs::path(recordingPath);
        if(!rawWriter.isOpened()) {
            rawSize=frame.raw.size(); overlaySize=frame.overlay.size();
            const int codec=cv::VideoWriter::fourcc('M','J','P','G');
            if(!rawWriter.open((directory/"camera_raw.avi").string(),codec,10,rawSize) ||
               !overlayWriter.open((directory/"camera_overlay.avi").string(),codec,10,overlaySize))
                throw std::runtime_error("Preview recording video encoder could not open");
            index.open(directory/"index.jsonl");
            if(!index)throw std::runtime_error("Preview recording index open failed");
        }
        if(frame.raw.size()!=rawSize || frame.overlay.size()!=overlaySize)
            throw std::runtime_error("Preview recording image size changed");
        recordingBytes=currentRecordingBytes();
        // Leave room for a complete pair plus codec buffers and AVI indexes.
        const uintmax_t reserve=2*(frame.raw.total()*frame.raw.elemSize()+
            frame.overlay.total()*frame.overlay.elemSize())+1024*1024;
        if(recordingBytes>=recordingByteLimit || reserve>recordingByteLimit-recordingBytes)
            throw std::runtime_error("Preview recording reached the 256 MiB disk limit");
        if(fs::space(directory).available<reserve)
            throw std::runtime_error("Preview recording has insufficient free disk space");
        rawWriter.write(frame.raw);
        overlayWriter.write(frame.overlay);
        index << nlohmann::json({{"frame",frame.number},{"time_s",frame.capturedSeconds},
            {"recorded_frame",recorded}}).dump() << '\n';
        index.flush();
        if(!index)throw std::runtime_error("Preview recording index write failed");
        if(!recorded)firstCapture=frame.capturedSeconds;
        lastCapture=frame.capturedSeconds;
        ++recorded;
    }
    nlohmann::json recordingSummary() const {
        std::string error;
        { std::lock_guard<std::mutex> guard(mutex); error=recordingError; }
        const double duration=recorded>1?lastCapture-firstCapture:0;
        return {{"directory",recordingPath},
            {"status",!error.empty()?"error":recorded?"saved":"empty"},
            {"error",error},{"frames",recorded},{"frame_count",recorded},
            {"dropped_frames",dropped.load()},{"duration_s",duration},
            {"first_frame_time_s",firstCapture},{"last_frame_time_s",lastCapture},
            {"video_fps",10},{"capture_fps",duration>0?(recorded-1)/duration:0},
            {"playback_duration_s",recorded/10.0},{"timestamps_authoritative",true},
            {"raw_width",rawSize.width},{"raw_height",rawSize.height},
            {"overlay_width",overlaySize.width},{"overlay_height",overlaySize.height},
            {"bytes",recordingBytes},{"byte_limit",recordingByteLimit},
            {"raw_video","camera_raw.avi"},{"overlay_video","camera_overlay.avi"},
            {"index_file","index.jsonl"}};
    }
    void closeRecording() noexcept {
        try {
            rawWriter.release(); overlayWriter.release();
            if(index.is_open()) { index.close(); if(!index)throw std::runtime_error("Preview recording index close failed"); }
            if(ownsDirectory)recordingBytes=currentRecordingBytes();
        } catch(const std::exception &error) { fail(false,error.what()); }
          catch(...) { fail(false,"Unknown preview recording close error"); }
    }
    void run() noexcept {
        try {
            if(recordingActive.load()) {
                try {
                    if(!std::filesystem::create_directory(recordingPath))
                        throw std::runtime_error("Preview recording directory already exists");
                    ownsDirectory=true;
                } catch(const std::exception &error) { fail(false,error.what()); }
            }
            reportErrors();
            auto nextWrite=Clock::time_point{},nextJpeg=Clock::time_point{};
            while(jpegActive.load() || recordingActive.load()) {
                Frame frame;
                {
                    std::unique_lock<std::mutex> guard(mutex);
                    wake.wait(guard,[&]{return stopping.load() || !pending.raw.empty() ||
                        (!jpegActive.load() && !recordingActive.load());});
                    if(pending.raw.empty())break;
                    // Drain the latest pending pair on shutdown, still respecting
                    // the output rate. This wait never holds up the capture thread.
                    wake.wait_until(guard,nextWrite,[&]{return !jpegActive.load() && !recordingActive.load();});
                    if(!jpegActive.load() && !recordingActive.load())break;
                    frame=std::move(pending); pending=Frame{};
                }
                if(jpegActive.load() && Clock::now()>=nextJpeg) {
                    try { writeJpeg(frame.overlay); ++published; nextJpeg=Clock::now()+std::chrono::milliseconds(200); }
                    catch(const std::exception &error) { fail(true,error.what()); }
                    catch(...) { fail(true,"Unknown preview JPEG error"); }
                }
                if(recordingActive.load()) {
                    try { writeRecording(frame); }
                    catch(const std::exception &error) { fail(false,error.what()); closeRecording(); }
                    catch(...) { fail(false,"Unknown preview recording error"); closeRecording(); }
                }
                reportErrors();
                nextWrite=Clock::now()+std::chrono::milliseconds(recordingActive.load()?100:200);
            }
        } catch(const std::exception &error) { failBoth(error.what()); }
          catch(...) { failBoth("Unknown preview worker error"); }
        closeRecording();
        if(ownsDirectory) {
            try {
                std::ofstream metadata(std::filesystem::path(recordingPath)/"recording.json");
                metadata << recordingSummary().dump(2) << '\n'; metadata.flush();
                if(!metadata)throw std::runtime_error("Preview recording metadata write failed");
            } catch(const std::exception &error) { fail(false,error.what()); }
              catch(...) { fail(false,"Unknown preview recording metadata error"); }
        }
        reportErrors();
    }
public:
    LivePreview()=default;
    LivePreview(const LivePreview &)=delete;
    LivePreview &operator=(const LivePreview &)=delete;
    ~LivePreview() { stop(); }
    void start(const std::string &jpeg,const std::string &recording={}) noexcept {
        try {
            jpegPath=jpeg; recordingPath=recording;
            jpegActive.store(!jpeg.empty()); recordingActive.store(!recording.empty());
            if(jpegActive.load() || recordingActive.load())worker=std::thread([this]{run();});
        } catch(const std::exception &error) { failBoth(error.what()); }
          catch(...) { failBoth("Preview worker could not start"); }
    }
    // Call before Standard mutates its input. Rate gating precedes the raw copy
    // and overlay work, including when high-rate cameras deliver 120 fps.
    cv::Mat copyRaw(const cv::Mat &image,Clock::time_point captured) noexcept {
        if(stopping.load() || (!jpegActive.load() && !recordingActive.load()) || captured<nextCapture)return {};
        nextCapture=captured+std::chrono::milliseconds(recordingActive.load()?100:200);
        try { return image.clone(); }
        catch(const std::exception &error) { failBoth(error.what()); }
        catch(...) { failBoth("Preview raw frame copy failed"); }
        return {};
    }
    template<class Renderer>
    void submit(const cv::Mat &raw,Renderer render,unsigned number,double capturedSeconds) noexcept {
        if(raw.empty() || stopping.load() || (!jpegActive.load() && !recordingActive.load()))return;
        try {
            auto drawn=render(raw);
            if(drawn.empty())throw std::runtime_error("Preview overlay is empty");
            // This lock only exchanges Mat headers. The worker releases it
            // before any encoder or file operation, so the newest pair wins.
            std::unique_lock<std::mutex> guard(mutex);
            if(!pending.raw.empty())++dropped;
            pending={raw,std::move(drawn),number,capturedSeconds};
            guard.unlock(); wake.notify_one();
        } catch(const std::exception &error) { failBoth(error.what()); }
          catch(...) { failBoth("Preview overlay failed"); }
    }
    // The caller must stop actuator output first. Only shutdown joins the
    // worker; filesystem/codec latency is never waited on in the capture loop.
    void stop() noexcept {
        stopping.store(true); wake.notify_all();
        if(worker.joinable())worker.join();
    }
    nlohmann::json summary() const {
        // Read only after stop(): all worker-owned diagnostics are now stable.
        return {{"jpeg_file",jpegPath},{"published_frames",published.load()},
            {"jpeg_error",jpegError},{"dropped_frames",dropped.load()},
            {"recording",recordingSummary()}};
    }
};
}
