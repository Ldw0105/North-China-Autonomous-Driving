#pragma once
#include "drive_session.hpp"
#include "serial_config.hpp"
#include "track_guard.hpp"
#include "motion_control.hpp"
#include <atomic>
#include <csignal>
#include <mutex>
#include <thread>
using Clock = std::chrono::steady_clock;

// Serial output continues independently of a blocked camera read. Freshness is
// checked before each output; perception faults latch off instead of restarting.
class OutputController {
public:
    OutputController(const std::string &device, bool enabled, bool steeringOnly,
                     int durationMs, int freshnessMs, const std::atomic<bool> &signalFlag,
                     MotionControlSettings motionSettings = {}, int outputHz = 50)
        : interval(checkedInterval(outputHz)), session(device), enabled(enabled), steeringOnly(steeringOnly),
          durationMs(durationMs), guard(5, freshnessMs), started(Clock::now()), interrupted(signalFlag),
          motionSettings(motionSettings), motion(motionSettings) {
        if(motionSettings.encoderCountsPerMeter>0 || motionSettings.encoderSign<0)
            session.configureEncoder(motionSettings.encoderCountsPerMeter,motionSettings.encoderSign);
        worker = std::thread([this] { loop(); });
    }
    ~OutputController() { stop(); }
    void publish(bool valid, Clock::time_point captured, const Tc264Command &command) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!enabled || !running.load()) return;
        ready = guard.observe(valid, captured, Clock::now());
        desired = command;
    }
    void fault(const std::string &reason) {
        std::lock_guard<std::mutex> lock(mutex);
        guard.trip(reason);
    }
    bool alive() const { return running.load(); }
    void stop() noexcept {
        running.store(false);
        if (worker.joinable()) worker.join();
    }
    std::string failure() {
        std::lock_guard<std::mutex> lock(mutex);
        return guard.faulted() ? guard.why() : std::string{};
    }
    unsigned ackCount() const { return session.ackCount(); } // after stop()
    bool stopped() const { return stopConfirmed; } // after stop()
    double measuredHz() const { // after stop(), excludes handshake and final stop
        return sent<2?0:(sent-1)/std::chrono::duration<double>(lastSent-firstSent).count();
    }
    unsigned sentCount() const { return sent; } // after stop()
    icar_serial::OdometrySnapshot telemetry() const { return session.telemetry(); }
private:
    static std::chrono::microseconds checkedInterval(int hz) {
        if(hz<10 || hz>100)throw std::invalid_argument("Control output Hz must be 10..100");
        return std::chrono::microseconds(1000000/hz);
    }
    void loop() noexcept {
        try {
            auto previous=Clock::time_point{};
            while (running.load() && !interrupted.load()) {
                const auto begin = Clock::now();
                Tc264Command command{0, 0};
                bool failed;
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    if (enabled && ready && guard.fresh(begin)) command = desired;
                    if (steeringOnly) command.speed = 0;
                    failed = guard.faulted();
                }
                if (failed || (durationMs > 0 && begin - started >=
                               std::chrono::milliseconds(durationMs))) break;
                const auto feedback=session.telemetry();
                if(motionSettings.mode=="speed_mps" && command.speed!=0 && !motion.feedbackValid(feedback)) {
                    fault("speed feedback invalid or stale");
                    break;
                }
                const float dt=previous==Clock::time_point{}?std::chrono::duration<float>(interval).count():
                    std::chrono::duration<float>(begin-previous).count();
                previous=begin;
                command.speed=motion.output(command.speed,feedback,dt);
                session.send(command.speed, command.servo);
                if(sent++==0)firstSent=begin;
                lastSent=begin;
                std::this_thread::sleep_until(begin + interval);
            }
            session.send(0, 0);
            stopConfirmed = true;
        } catch (const std::exception &error) {
            fault(error.what());
            session.emergencyStop();
        }
        running.store(false);
    }
    const std::chrono::microseconds interval;
    DriveSession session;
    bool enabled, steeringOnly;
    int durationMs;
    TrackGuard guard;
    Clock::time_point started;
    const std::atomic<bool> &interrupted;
    std::mutex mutex;
    Tc264Command desired{0, 0};
    bool ready = false, stopConfirmed = false;
    std::atomic<bool> running{true};
    std::thread worker;
    MotionControlSettings motionSettings;
    MotionControl motion;
    unsigned sent=0;
    Clock::time_point firstSent{},lastSent{};
};

