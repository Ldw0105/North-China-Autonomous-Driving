#include "../include/live_preview.hpp"
#include <cassert>
#include <iostream>

namespace fs=std::filesystem;
using Clock=std::chrono::steady_clock;

template<class Predicate> static void waitFor(Predicate ready) {
    const auto deadline=Clock::now()+std::chrono::seconds(5);
    while(!ready() && Clock::now()<deadline)std::this_thread::sleep_for(std::chrono::milliseconds(5));
    assert(ready());
}
static cv::Mat draw(const cv::Mat &raw) {
    cv::Mat resized; cv::resize(raw,resized,{320,240}); return resized;
}
static nlohmann::json readJson(const fs::path &path) {
    std::ifstream stream(path); nlohmann::json value; stream >> value; return value;
}
static void verifyVideo(const fs::path &path,cv::Size size,size_t count,int lastBlue) {
    cv::VideoCapture video(path.string()); assert(video.isOpened());
    cv::Mat frame,last; size_t read=0;
    while(video.read(frame)) { assert(frame.size()==size); last=frame.clone(); ++read; }
    assert(read==count);
    assert(std::abs(cv::mean(last)[0]-lastBlue)<3);
}
int main() {
    const auto root=fs::temp_directory_path()/("icar-live-preview-"+
        std::to_string(Clock::now().time_since_epoch().count()));
    fs::create_directory(root);
    cv::Mat raw(480,640,CV_8UC3,cv::Scalar(30,40,50));
    {
        icar_runtime::LivePreview disabled;
        assert(disabled.copyRaw(raw,Clock::now()).empty());
    }
    {
        icar_runtime::LivePreview preview;
        const auto path=root/"latest.jpg";
        preview.start(path.string());
        const auto captured=Clock::now();
        auto copy=preview.copyRaw(raw,captured);
        assert(!copy.empty() && copy.data!=raw.data);
        int renderCalls=0;
        auto renderer=[&](const cv::Mat &image) { ++renderCalls; return draw(image); };
        preview.submit(copy,renderer,1,0);
        preview.submit(preview.copyRaw(raw,captured+std::chrono::milliseconds(199)),renderer,2,.199);
        assert(renderCalls==1); // Throttling must precede both cloning and rendering.
        waitFor([&]{return fs::exists(path);});
        preview.submit(preview.copyRaw(raw,captured+std::chrono::milliseconds(200)),renderer,3,.2);
        assert(renderCalls==2);
        preview.stop();
        assert(preview.summary().at("published_frames")==2);
        assert(cv::imread(path.string()).size()==cv::Size(320,240));
    }
    {
        const auto directory=root/"recording";
        icar_runtime::LivePreview preview;
        preview.start("",directory.string());
        const auto captured=Clock::now();
        auto first=preview.copyRaw(raw,captured);
        assert(!first.empty());
        assert(preview.copyRaw(raw,captured+std::chrono::milliseconds(99)).empty());
        assert(!preview.copyRaw(raw,captured+std::chrono::milliseconds(100)).empty());
        preview.submit(first,draw,1,0);
        waitFor([&]{return fs::exists(directory/"index.jsonl") && fs::file_size(directory/"index.jsonl")>0;});
        // Flood the real encoder's queue: old pending frames must be replaced,
        // and stop must drain the newest pair, without a growing frame backlog.
        for(unsigned number=2;number<=80;++number) {
            cv::Mat image(480,640,CV_8UC3,cv::Scalar(number,40,50));
            preview.submit(image,draw,number,number*.1);
        }
        preview.stop();
        const auto metadata=readJson(directory/"recording.json");
        assert(metadata.at("status")=="saved");
        const auto count=metadata.at("frame_count").get<size_t>();
        assert(count>=2 && count<80);
        assert(metadata.at("dropped_frames").get<size_t>()+count==80);
        std::ifstream index(directory/"index.jsonl"); std::string line;
        unsigned last=0; size_t rows=0;
        while(std::getline(index,line)) { last=nlohmann::json::parse(line).at("frame"); ++rows; }
        assert(rows==count && last==80);
        verifyVideo(directory/"camera_raw.avi",{640,480},count,80);
        verifyVideo(directory/"camera_overlay.avi",{320,240},count,80);
    }
    {
        const auto directory=root/"capped";
        icar_runtime::LivePreview preview;
        preview.start("",directory.string());
        preview.submit(raw,draw,1,0);
        waitFor([&]{return fs::exists(directory/"index.jsonl") && fs::file_size(directory/"index.jsonl")>0;});
        // A sparse extension exercises the real worker's size check without
        // consuming 256 MiB or relying on a mock filesystem.
        fs::resize_file(directory/"camera_raw.avi",256ULL*1024*1024);
        preview.submit(raw,draw,2,.2);
        preview.stop();
        const auto metadata=readJson(directory/"recording.json");
        assert(metadata.at("status")=="error");
        assert(metadata.at("error").get<std::string>().find("disk limit")!=std::string::npos);
        assert(metadata.at("frame_count")==1);
    }
    {
        icar_runtime::LivePreview preview;
        preview.start((root/"render-error.jpg").string());
        preview.submit(raw,[](const cv::Mat &)->cv::Mat {
            throw std::runtime_error("synthetic renderer failure");
        },1,0);
        preview.stop();
        assert(preview.summary().at("jpeg_error")=="synthetic renderer failure");
        assert(preview.summary().at("published_frames")==0);
    }
    {
        icar_runtime::LivePreview preview;
        const auto path=root/"atomic.jpg";
        preview.start(path.string());
        std::atomic<bool> finished{false};
        std::atomic<unsigned> corrupt{0},reads{0};
        std::thread reader([&] {
            while(!finished.load()) {
                std::ifstream file(path,std::ios::binary);
                if(file) {
                    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)),{});
                    if(bytes.empty() || cv::imdecode(bytes,cv::IMREAD_COLOR).size()!=cv::Size(320,240))++corrupt;
                    ++reads;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        });
        for(unsigned number=1;number<=6;++number) {
            auto image=preview.copyRaw(raw,Clock::now());
            preview.submit(image,draw,number,number*.21);
            std::this_thread::sleep_for(std::chrono::milliseconds(210));
        }
        preview.stop(); finished.store(true); reader.join();
        assert(reads.load()>10 && corrupt.load()==0);
        assert(preview.summary().at("published_frames")==6);
    }
    fs::remove_all(root);
    std::cout << "PASS: sampled copies, newest-pair queue, atomic JPEGs, playable videos, disk cap and isolated errors\n";
}
