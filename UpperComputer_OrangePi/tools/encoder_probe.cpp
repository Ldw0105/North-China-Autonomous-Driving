#include "../include/drive_session.hpp"
#include "../include/serial_device.hpp"
#include "../include/serial_config.hpp"
#include <csignal>
#include <iostream>
#include <memory>

static volatile std::sig_atomic_t interrupted=0;
static void stopSignal(int) { interrupted=1; }

static nlohmann::json sampleJson(const icar_serial::Odometry &o) {
    return {{"totalCounts",o.totalCounts},{"sampleSequence",o.sampleSequence},{"uptimeMs",o.uptimeMs},
        {"status",o.status},{"inverted",bool(o.status&32)},{"appliedDuty",o.appliedDuty},
        {"countsPerMeter",o.countsPerMeter}};
}

int main(int argc,char **argv) {
    nlohmann::json report={{"ok",false},{"error",""},{"stop_confirmed",false},
        {"raw_samples",0},{"first",nullptr},{"last",nullptr},{"latest",nullptr},
        {"delta_counts",nullptr},{"sample_elapsed_ms",nullptr},{"raw_direction","unknown"},
        {"suggested_encoder_counts_per_meter",nullptr},{"suggested_encoder_sign",nullptr},
        {"encoder_sign_assumption","User moves the vehicle forward by distance_m; serial.motor_reverse correctly maps positive algorithm demand to the motor PWM axis. Suggestions are unverified and never saved to configuration."}};
    std::string reportPath,configPath,device;
    int durationMs=5000;
    double distanceM=0;
    SerialConfig serial;
    std::unique_ptr<DriveSession> session;
    try {
        for(int i=1;i<argc;++i) {
            const std::string option=argv[i];
            auto value=[&]() {if(++i==argc) throw std::invalid_argument("Missing value for "+option); return std::string(argv[i]);};
            if(option=="--config") configPath=value();
            else if(option=="--device") device=value();
            else if(option=="--duration-ms") {const auto v=value(); std::size_t end=0; durationMs=std::stoi(v,&end); if(end!=v.size()) throw std::invalid_argument("Invalid duration");}
            else if(option=="--distance-m") {const auto v=value(); std::size_t end=0; distanceM=std::stod(v,&end); if(end!=v.size()) throw std::invalid_argument("Invalid distance");}
            else if(option=="--report") reportPath=value();
            else if(option=="--help") {
                std::cout<<"encoder_probe [--config FILE | --device PATH] [--duration-ms N]\n"
                    "  [--distance-m M] [--report JSON]\n"
                    "Always zero PWM and disabled steering. Move the vehicle forward manually to collect raw counts.\n"
                    "Distance is optional; calibration suggestions are printed only, never written to config.\n";
                return 0;
            } else throw std::invalid_argument("Unknown option: "+option);
        }
        if(!configPath.empty() && !device.empty()) throw std::invalid_argument("Choose --config or --device");
        if(durationMs<50 || durationMs>600000 || !std::isfinite(distanceM) || distanceM<0)
            throw std::invalid_argument("Duration must be 50..600000 ms and distance finite/nonnegative");
        int legacyIndex=0;
        if(!configPath.empty()) {
            std::ifstream input(configPath);
            if(!input) throw std::runtime_error("Cannot read config: "+configPath);
            nlohmann::json config; input>>config;
            if(!config.is_object()) throw std::invalid_argument("Config must be a JSON object");
            if(config.contains("serial")) serial=config.at("serial").get<SerialConfig>();
            legacyIndex=config.value("ttyUsb",0);
            device=serial.device;
        } else if(device.empty()) device="auto";
        if(serial.baudrate!=115200) throw std::invalid_argument("Current firmware requires 115200 baud");
        device=icar_serial::resolveDevice(device,legacyIndex);
        report["device"]=device; report["duration_ms"]=durationMs;
        report["distance_m"]=distanceM; report["serial_motor_reverse"]=serial.motor_reverse;
        std::signal(SIGINT,stopSignal); std::signal(SIGTERM,stopSignal);
        session=std::make_unique<DriveSession>(device);
        // Counts/m zero and no inversion are deliberate: this tool observes raw wiring only.
        session->configureEncoder(0,1);
        icar_serial::Odometry first,last;
        unsigned samples=0;
        auto capture=[&]() {
            const auto snapshot=session->telemetry();
            if(!snapshot.received) return;
            const auto &o=snapshot.value;
            report["latest"]=sampleJson(o);
            if(o.appliedDuty!=0) throw std::runtime_error("Unexpected nonzero applied motor duty");
            if((o.status&0x0d)!=1 || (o.status&32) || o.countsPerMeter!=0 || snapshot.ageMs>150) return;
            if(samples && last.sampleSequence==o.sampleSequence) return;
            if(!samples) first=o;
            last=o; ++samples;
            report["raw_samples"]=samples; report["first"]=sampleJson(first); report["last"]=sampleJson(last);
        };
        capture();
        const auto started=std::chrono::steady_clock::now();
        const auto end=started+std::chrono::milliseconds(durationMs);
        auto next=started;
        while(!interrupted && std::chrono::steady_clock::now()<end) {
            session->send(0,0); capture();
            next+=std::chrono::milliseconds(50);
            std::this_thread::sleep_until(std::min(next,end));
        }
        session->send(0,0); report["stop_confirmed"]=true; capture();
        if(interrupted) throw std::runtime_error("Interrupted; zero output confirmed");
        if(samples<2) throw std::runtime_error("No advancing raw encoder samples; check encoder wiring and firmware");
        const int64_t delta=int64_t(last.totalCounts)-int64_t(first.totalCounts);
        const uint32_t elapsed=last.uptimeMs-first.uptimeMs;
        if(elapsed==0 || elapsed>=0x80000000u) throw std::runtime_error("Encoder sample clock did not advance consistently");
        report["delta_counts"]=delta; report["sample_elapsed_ms"]=elapsed;
        report["raw_direction"]=delta>0 ? "positive" : delta<0 ? "negative" : "stationary";
        if(distanceM>0 && delta!=0) {
            report["suggested_encoder_counts_per_meter"]=std::fabs(double(delta))/distanceM;
            report["suggested_encoder_sign"]=(delta>0 ? 1 : -1)*(serial.motor_reverse ? -1 : 1);
        }
        report["ok"]=true;
    } catch(const std::exception &error) {
        report["error"]=error.what();
        std::cerr<<"[Encoder probe] "<<error.what()<<'\n';
    }
    // Even a raw-availability/configuration failure retains a best-effort stop and report.
    if(session && !report.at("stop_confirmed").get<bool>()) {
        try {session->send(0,0); report["stop_confirmed"]=true;}
        catch(...) {session->emergencyStop();}
        const auto latest=session->telemetry();
        if(latest.received) report["latest"]=sampleJson(latest.value);
    }
    try {
        if(!reportPath.empty()) {
            std::ofstream output(reportPath);
            if(!output) throw std::runtime_error("Cannot create report: "+reportPath);
            output<<report.dump(2)<<'\n'; output.flush();
            if(!output) throw std::runtime_error("Cannot write report: "+reportPath);
        }
        std::cout<<report.dump(2)<<'\n';
    } catch(const std::exception &error) {std::cerr<<"[Encoder probe] "<<error.what()<<'\n'; return 1;}
    return report.at("ok").get<bool>() ? 0 : 1;
}
