#include "car_odometry.h"
#include <limits.h>
#include <math.h>
#include <string.h>
void car_odometry_init(car_odometry_t *o) { memset(o,0,sizeof(*o)); }
int car_odometry_configure(car_odometry_t *o,float counts,uint16_t options,uint32_t now) {
    if(!isfinite(counts)||counts<0||(options & ~3u)) return 0;
    o->counts_per_meter=counts; o->enabled=(uint8_t)(options&1u);
    o->inverted=(uint8_t)((options>>1)&1u); o->speed_mps=0;
    o->distance_m=counts>0 ? (float)o->total_counts/counts : 0;
    o->sampled=0; o->last_sample_ms=now;
    return 1;
}
void car_odometry_sample(car_odometry_t *o,int32_t delta,uint32_t now) {
    uint32_t elapsed=now-o->last_sample_ms;
    int64_t signed_delta=o->inverted ? -(int64_t)delta : delta;
    int64_t total;
    if(!o->enabled) return;
    /* A read-and-reset signed 16-bit count cannot distinguish larger wraps. */
    if(delta>=INT16_MAX || delta<=INT16_MIN) o->overflow=1;
    total=(int64_t)o->total_counts+signed_delta;
    if(total>INT32_MAX) {total=INT32_MAX; o->overflow=1;}
    if(total<INT32_MIN) {total=INT32_MIN; o->overflow=1;}
    o->total_counts=(int32_t)total;
    o->speed_mps=o->counts_per_meter>0 && elapsed>0 && elapsed<=CAR_ODOMETRY_STALE_MS
        ? (float)signed_delta*1000.0f/(o->counts_per_meter*(float)elapsed) : 0;
    o->distance_m=o->counts_per_meter>0 ? (float)o->total_counts/o->counts_per_meter : 0;
    o->last_sample_ms=now; o->sampled=1; ++o->sample_sequence;
}
static void put32(uint8_t *p,uint32_t v) { unsigned i; for(i=0;i<4;++i)p[i]=(uint8_t)(v>>(8*i)); }
static void putfloat(uint8_t *p,float f) {uint32_t b; memcpy(&b,&f,4); put32(p,b);}
void car_odometry_frame(const car_odometry_t *o,uint32_t now,int16_t duty,uint8_t seq,uint8_t out[32]) {
    unsigned i; uint8_t stale=(uint8_t)(!o->sampled || now-o->last_sample_ms>CAR_ODOMETRY_STALE_MS);
    memset(out,0,32); out[0]=0x42; out[1]=9; out[2]=32;
    put32(out+3,o->sample_sequence); put32(out+7,now); put32(out+11,(uint32_t)o->total_counts);
    putfloat(out+15,stale ? 0 : o->speed_mps); putfloat(out+19,o->distance_m);
    out[23]=(uint8_t)duty; out[24]=(uint8_t)((uint16_t)duty>>8);
    out[25]=(uint8_t)((o->enabled&&o->sampled ? 1:0)|(o->enabled&&o->sampled&&o->counts_per_meter>0 ? 2:0)|
        (stale ? 4:0)|(o->overflow ? 8:0)|16|(o->inverted ? 32:0));
    out[26]=seq; putfloat(out+27,o->counts_per_meter);
    for(i=0;i<31;++i)out[31]+=out[i];
}
