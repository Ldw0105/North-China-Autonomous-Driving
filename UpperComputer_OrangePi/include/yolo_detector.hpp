#pragma once
#include "yolo_postprocess.hpp"
#include <onnxruntime_cxx_api.h>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>

namespace competition {
class YoloDetector {
public:
    explicit YoloDetector(const std::filesystem::path &model, float confidence = .25f,
                          float iou = .45f, int threads = 2)
        : environment(ORT_LOGGING_LEVEL_WARNING, "icar-yolo11"), confidence(confidence), iou(iou) {
        if (confidence <= 0 || confidence >= 1 || iou <= 0 || iou >= 1 || threads < 1 || threads > 8)
            throw std::invalid_argument("Invalid YOLO confidence/NMS/thread setting");
        std::ifstream labels(model.parent_path() / "label_list.txt");
        if (!labels) throw std::runtime_error("Missing label_list.txt beside the ONNX model");
        std::string label;
        size_t index = 0;
        while (std::getline(labels, label)) {
            if (!label.empty() && label.back() == '\r') label.pop_back();
            if (index >= classNames.size() || label != classNames[index++])
                throw std::runtime_error("YOLO label order differs from the training class IDs");
        }
        if (index != classNames.size()) throw std::runtime_error("Expected all 14 YOLO class labels");
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(threads);
        options.SetInterOpNumThreads(1);
        options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        session = std::make_unique<Ort::Session>(environment, model.c_str(), options);
        if (session->GetInputCount() != 1 || session->GetOutputCount() != 1)
            throw std::runtime_error("Expected one YOLO input and one raw output");
        if (session->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape() != std::vector<int64_t>{1,3,640,640} ||
            session->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape() != std::vector<int64_t>{1,18,8400} ||
            session->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
            session->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
            throw std::runtime_error("Model must be the trained float32 YOLO11 [1,3,640,640] -> [1,18,8400]");
        Ort::AllocatorWithDefaultOptions allocator;
        inputName = session->GetInputNameAllocated(0, allocator).get();
        outputName = session->GetOutputNameAllocated(0, allocator).get();
    }
    std::vector<PredictResult> infer(const cv::Mat &frame) {
        Letterbox geometry{};
        cv::Mat blob = makeYoloBlob(frame, geometry);
        const std::array<int64_t, 4> dimensions{{1,3,640,640}};
        const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        auto tensor = Ort::Value::CreateTensor<float>(memory, blob.ptr<float>(), blob.total(),
                                                     dimensions.data(), dimensions.size());
        const char *inputs[]{inputName.c_str()}, *outputs[]{outputName.c_str()};
        auto result = session->Run(Ort::RunOptions{nullptr}, inputs, &tensor, 1, outputs, 1);
        return decodeYolo(result[0].GetTensorData<float>(), 8400, geometry, frame.size(), confidence, iou);
    }
private:
    Ort::Env environment;
    std::unique_ptr<Ort::Session> session;
    std::string inputName, outputName;
    float confidence, iou;
};

struct DetectionBatch {
    std::vector<PredictResult> results;
    uint64_t sequence = 0;
    std::chrono::steady_clock::time_point captured{};
    std::string error;
};

// One pending frame, overwritten by newer frames. Slow CPU inference must not
// block the camera/serial watchdog or create a backlog of stale sign detections.
class AsyncYolo {
public:
    explicit AsyncYolo(const std::filesystem::path &path, float score, float nms, int threads)
        : detector(path, score, nms, threads), worker([this] { loop(); }) {}
    ~AsyncYolo() {
        { std::lock_guard<std::mutex> lock(mutex); stopping = true; }
        available.notify_one();
        worker.join();
    }
    void submit(const cv::Mat &frame, std::chrono::steady_clock::time_point captured) {
        { std::lock_guard<std::mutex> lock(mutex); pending = frame.clone(); pendingTime = captured; }
        available.notify_one();
    }
    DetectionBatch snapshot() { std::lock_guard<std::mutex> lock(mutex); return published; }
private:
    void loop() noexcept {
        try {
            for (;;) {
                cv::Mat frame;
                std::chrono::steady_clock::time_point captured;
                {
                    std::unique_lock<std::mutex> lock(mutex);
                    available.wait(lock, [this] { return stopping || !pending.empty(); });
                    if (stopping) return;
                    frame = std::move(pending); captured = pendingTime;
                }
                auto results = detector.infer(frame);
                std::lock_guard<std::mutex> lock(mutex);
                published.results = std::move(results);
                published.captured = captured;
                ++published.sequence;
            }
        } catch (const std::exception &error) {
            std::lock_guard<std::mutex> lock(mutex); published.error = error.what();
        }
    }
    YoloDetector detector;
    std::mutex mutex;
    std::condition_variable available;
    cv::Mat pending;
    std::chrono::steady_clock::time_point pendingTime{};
    DetectionBatch published;
    bool stopping = false;
    std::thread worker;
};
}
