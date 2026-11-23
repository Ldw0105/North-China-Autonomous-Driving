#pragma once
#include <chrono>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace icar_runtime {
class CaptureTime {
public:
    using Clock=std::chrono::steady_clock;
    explicit CaptureTime(int bufferCount):buffers(bufferCount) {
        if(buffers<1 || buffers>32)throw std::invalid_argument("Invalid V4L2 buffer count");
    }
    Clock::time_point observe(double kernelMs,Clock::time_point readStarted,Clock::time_point delivered) {
        starts.push_back(readStarted);
        while(starts.size()>size_t(buffers+1))starts.pop_front();
        const double nowMs=std::chrono::duration<double,std::milli>(delivered.time_since_epoch()).count();
        // V4L2 POS_MSEC is its dequeued buffer timestamp. Accept a monotonic
        // clock only after checking its epoch against our steady clock. A clock
        // that stops, goes backwards or changes domain after locking is a fault.
        const bool sameClock=std::isfinite(kernelMs) && kernelMs>0 &&
            kernelMs<=nowMs && nowMs-kernelMs<5000;
        if(sameClock) {
            const auto stamp=Clock::time_point(std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double,std::milli>(kernelMs)));
            if(native && stamp<=previous)throw std::runtime_error("Camera timestamp stopped or went backwards");
            native=true;previous=stamp;return stamp;
        }
        if(native)throw std::runtime_error("Camera timestamp clock became invalid");
        // OpenCV requeues during retrieval. N buffers can still contain an
        // image queued during read n-N, not merely during the previous read.
        // Drivers without usable timestamps get this explicit conservative bound.
        return starts.front();
    }
    const char *source() const { return native?"v4l2_monotonic":"conservative_buffer_bound"; }
private:
    int buffers;
    bool native=false;
    Clock::time_point previous{};
    std::deque<Clock::time_point> starts;
};
}
