#ifndef CAR_ODOMETRY_H
#define CAR_ODOMETRY_H
#include <stdint.h>
#define CAR_ODOMETRY_SIZE 32u
#define CAR_ODOMETRY_STALE_MS 150u
typedef struct {
    uint32_t sample_sequence, last_sample_ms;
    int32_t total_counts;
    float counts_per_meter, speed_mps, distance_m;
    uint8_t enabled, inverted, sampled, overflow;
} car_odometry_t;
void car_odometry_init(car_odometry_t *o);
int car_odometry_configure(car_odometry_t *o,float counts_per_meter,uint16_t options,uint32_t now_ms);
/* delta is the signed, read-and-reset 10 ms hardware counter. */
void car_odometry_sample(car_odometry_t *o,int32_t delta,uint32_t now_ms);
void car_odometry_frame(const car_odometry_t *o,uint32_t now_ms,int16_t duty,uint8_t command_sequence,uint8_t out[32]);
#endif
