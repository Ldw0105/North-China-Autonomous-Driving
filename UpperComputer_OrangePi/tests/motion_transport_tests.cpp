#include "../include/motion_control.hpp"
#include "../include/uart.hpp"
#include <cassert>
#include <pty.h>
#include <iostream>
// Fixtures use literal IEEE754 and integer bytes; decoder cannot generate expectations.
static std::array<uint8_t,32> odom() {
    std::array<uint8_t,32> b{{0x42,9,32, 1,0,0,0, 10,0,0,0, 0xf6,0xff,0xff,0xff,
        0,0,0x80,0xbf, 0,0,0,0, 0xb0,0xff, 0x33,7, 0,0,0x7a,0x44,0}};
    for(unsigned i=0;i<31;++i)b[31]+=b[i];
    return b;
}
int main() {
    const auto config=icar_serial::encodeEncoderConfig(1000,-1);
    assert(config[1]==4 && config[5]==0x7a && config[6]==0x44 && config[7]==3);
    int master,slave; char name[256]; assert(openpty(&master,&slave,name,nullptr,nullptr)==0); ::close(slave);
    Uart uart(name); assert(uart.open()==0);
    const auto o=odom();
    std::array<uint8_t,16> ack{{0x42,8,16,0,0,0,0,0,0,0,0,0x3e,3,0x44,7,0}};
    for(unsigned i=0;i<15;++i)ack[15]+=ack[i];
    // A valid odometry frame contains 0x42 in uptime after adjustment: nested header must not split it.
    auto nested=o; nested[7]=0x42; nested[8]=8; nested[9]=16; nested[31]=0;
    for(unsigned i=0;i<31;++i)nested[31]+=nested[i];
    auto corrupt=o; corrupt[31]^=1;
    for(const auto &b:{corrupt,nested}) assert(::write(master,b.data(),b.size())==32);
    assert(::write(master,ack.data(),ack.size())==16);
    icar_serial::Feedback feedback; assert(uart.readFeedback(feedback,100));
    assert(feedback.sequence==7);
    auto snap=uart.telemetry(); assert(snap.received && snap.ageMs>=0);
    assert(snap.value.totalCounts==-10 && snap.value.speedMps==-1 && snap.value.appliedDuty==-80);
    assert(snap.value.countsPerMeter==1000 && snap.value.sampleSequence==1 && snap.value.commandSequence==7);
    // Repeated samples can carry a configuration ACK, but cannot renew sample age.
    const auto beforeDuplicate=uart.telemetry().ageMs;
    std::this_thread::sleep_for(std::chrono::milliseconds(35));
    auto duplicate=nested; duplicate[26]=8; duplicate[31]=0;
    for(unsigned i=0;i<31;++i) duplicate[31]+=duplicate[i];
    assert(::write(master,duplicate.data(),duplicate.size())==32);
    assert(::write(master,ack.data(),ack.size())==16);
    assert(uart.readFeedback(feedback,100));
    const auto afterDuplicate=uart.telemetry();
    assert(afterDuplicate.ageMs>=beforeDuplicate+30 && afterDuplicate.value.commandSequence==8);
    const auto settings=MotionControlSettings::read(nlohmann::json{{"mode","speed_mps"},
        {"calibrated",true},{"encoder_counts_per_meter",1000}});
    MotionControl control(settings);
    snap.value.status=0x13; snap.value.speedMps=0; snap.ageMs=0;
    assert(std::fabs(control.output(10,snap,.05f)-12.1f)<.001f);
    assert(control.output(1000,snap,.05f)<=20);
    snap.ageMs=151; assert(control.output(10,snap,.05f)==0);
    snap.ageMs=0; snap.value.status|=8; assert(control.output(10,snap,.05f)==0);
    snap.value.status=0x13; snap.value.countsPerMeter=900; assert(control.output(10,snap,.05f)==0);
    snap.value.countsPerMeter=1000; snap.received=false; assert(control.output(10,snap,.05f)==0);
    bool threw=false; try { MotionControlSettings::read(nlohmann::json{{"mode","speed_mps"}}); }
    catch(const std::invalid_argument &) {threw=true;} assert(threw);
    // The asynchronous receive owner must publish odometry with the same mutex path.
    uart.startReceive();
    auto next=o; next[3]=2; next[31]=0;
    for(unsigned i=0;i<31;++i) next[31]+=next[i];
    assert(::write(master,next.data(),next.size())==32);
    const auto until=std::chrono::steady_clock::now()+std::chrono::milliseconds(200);
    while(uart.telemetry().value.sampleSequence!=2 && std::chrono::steady_clock::now()<until)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    assert(uart.telemetry().value.sampleSequence==2);
    uart.close(); ::close(master);
    std::cout<<"PASS: mixed framed stream, telemetry snapshot, calibration and stale speed stop\n";
}
