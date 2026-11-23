#include "../include/track_output.hpp"
#include <iostream>
// Only the Python runner's virtual serial peer is allowed.
int main(int argc,char **argv) {
    if((argc!=2 && argc!=3) || std::string(argv[1]).rfind("/dev/pts/",0)!=0) return 2;
    const bool unbound=argc==3 && std::string(argv[2])=="unbound";
    const std::string mode=argc==3 ? argv[2] : "normal";
    const bool expectedFault=mode=="fault";
    try {
        auto settings=MotionControlSettings::read(nlohmann::json{{"mode","speed_mps"},
            {"calibrated",true},{"encoder_counts_per_meter",1000}});
        std::atomic<bool> signal{false};
        OutputController output(argv[1],mode!="preview",false,1500,150,signal,settings);
        if(unbound) throw std::runtime_error("Unbound encoder was accepted");
        for(int i=0;i<45;++i) {
            if(mode!="waiting") output.publish(true,Clock::now(),{10,830});
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        output.stop();
        if(!output.stopped()) throw std::runtime_error("Final stop was not acknowledged");
        if(expectedFault) {
            if(output.failure()!="speed feedback invalid or stale")
                throw std::runtime_error("Speed feedback fault was not latched");
        } else if(!output.failure().empty()) throw std::runtime_error(output.failure());
        std::cout<<"PASS: speed output configured, acknowledged and stopped\n";
    } catch(const std::exception &e) {
        if(unbound && std::string(e.what()).find("Encoder configuration was not acknowledged")!=std::string::npos) {
            std::cout<<"PASS: speed mode refuses unbound encoder\n"; return 0;
        }
        std::cerr<<e.what()<<'\n'; return 1;
    }
}
