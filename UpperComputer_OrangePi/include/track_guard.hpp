#pragma once
#include <chrono>
#include <string>

// A fault stays latched until the operator starts a new run.
class TrackGuard {
public:
    using Clock = std::chrono::steady_clock;
    explicit TrackGuard(int requiredFrames = 5, int freshnessMs = 150)
        : required(requiredFrames), freshness(std::chrono::milliseconds(freshnessMs)) {}
    bool observe(bool valid, Clock::time_point captured, Clock::time_point now) {
        if (failed) return false;
        if (now < captured || now - captured > freshness) { trip("stale image"); return false; }
        if (!valid) {
            consecutive = 0;
            if (armed) trip("track lost");
            return false;
        }
        last = captured;
        if (++consecutive >= required) armed = true;
        return armed;
    }
    bool fresh(Clock::time_point now) {
        if (armed && (now < last || now - last > freshness)) trip("camera/control stalled");
        return armed && !failed;
    }
    void trip(const std::string &message) { if (!failed) reason = message; failed = true; }
    bool faulted() const { return failed; }
    const std::string &why() const { return reason; }
private:
    int required, consecutive = 0;
    Clock::duration freshness;
    Clock::time_point last{};
    bool armed = false, failed = false;
    std::string reason;
};
