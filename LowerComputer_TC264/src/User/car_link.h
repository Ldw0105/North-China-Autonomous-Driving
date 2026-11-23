#ifndef CAR_LINK_H
#define CAR_LINK_H

#include <stdint.h>

/* Address 1 remains zero-only diagnostics; address 3 is percent-PWM drive. */
#define CAR_LINK_ENABLE_ACTUATORS 1
#ifndef CAR_LINK_ENABLE_BENCH
#define CAR_LINK_ENABLE_BENCH 1
#endif
#define CAR_LINK_BENCH_MOTOR_MAX 2000u
#define CAR_LINK_BENCH_MOTOR_MS 5000u
#define CAR_LINK_BENCH_SERVO_MIN 710u
#define CAR_LINK_BENCH_SERVO_MAX 910u
#define CAR_LINK_BENCH_SERVO_MS 250u
#define CAR_LINK_TIMEOUT_MS 300u
#define CAR_LINK_SERVO_CENTER 830u
#define CAR_LINK_DRIVE_PERCENT_MAX 70.0f
#define CAR_LINK_DRIVE_DUTY_MAX 7000u
#define CAR_LINK_DRIVE_SERVO_MIN 710u
#define CAR_LINK_DRIVE_SERVO_MAX 910u
#define CAR_LINK_MOTOR_RAMP_PER_MS 10u
#define CAR_LINK_MOTOR_REVERSE_WAIT_MS 20u
#define CAR_LINK_MOTOR_STARTUP_DUTY 3000u
#define CAR_LINK_MOTOR_STARTUP_MS 300u
#define CAR_LINK_FEEDBACK_SIZE 16u

typedef struct {
    uint8_t buffer[10];
    uint8_t count;
    uint8_t active;
    uint8_t timed_out;
    uint8_t sequence;
    uint32_t last_byte_ms;
    uint32_t last_control_ms;
    uint32_t accepted;
    uint32_t rejected;
    uint32_t timeouts;
    float target_speed;
    uint16_t servo;
    uint16_t bench_motor;
    uint16_t bench_servo;
    uint16_t bench_duration_ms;
    uint8_t bench_active;
    uint8_t drive_active;
    float encoder_counts_per_meter;
    uint16_t encoder_options;
    uint32_t encoder_config_sequence;
    int16_t applied_duty;
} car_link_t;

typedef struct {
    uint16_t duty;
    int8_t direction;
    uint32_t last_step_ms;
    uint32_t stopped_ms;
    uint32_t startup_ms;
    uint8_t startup_active;
} car_motor_t;

void car_link_init(car_link_t *link);
int car_link_receive(car_link_t *link, uint8_t byte, uint32_t now_ms);
int car_link_tick(car_link_t *link, uint32_t now_ms);
void car_link_bench_outputs(const car_link_t *link, uint32_t now_ms,
                            uint16_t *motor, uint16_t *servo);
void car_link_outputs(const car_link_t *link, uint32_t now_ms,
                      int16_t *motor, uint16_t *servo);
void car_motor_init(car_motor_t *motor);
void car_motor_step(car_motor_t *motor, int16_t requested, uint32_t now_ms);
void car_link_feedback(const car_link_t *link, float measured_speed,
                       uint8_t output[CAR_LINK_FEEDBACK_SIZE]);

#endif
