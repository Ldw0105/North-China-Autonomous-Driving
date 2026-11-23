#include "car_link.h"
#include <math.h>
#include <string.h>

typedef char float_must_be_32_bits[sizeof(float) == 4 ? 1 : -1];

void car_link_init(car_link_t *link)
{
    memset(link, 0, sizeof(*link));
    link->servo = CAR_LINK_SERVO_CENTER;
}

static void discard_byte(car_link_t *link)
{
    --link->count;
    memmove(link->buffer, link->buffer + 1, link->count);
}

int car_link_receive(car_link_t *link, uint8_t byte, uint32_t now_ms)
{
    uint32_t bits;
    uint16_t servo;
    float speed;
    uint8_t sum;
    unsigned int i;
    if (link->count && (uint32_t)(now_ms - link->last_byte_ms) >= 30u)
        link->count = 0;
    link->last_byte_ms = now_ms;
    link->buffer[link->count++] = byte;
    while (link->count) {
        if (link->buffer[0] != 0x42) { discard_byte(link); continue; }
        if (link->count < 3) return 0;
        if ((link->buffer[1] != 1 && link->buffer[1] != 3 && link->buffer[1] != 4 &&
             !(CAR_LINK_ENABLE_BENCH && link->buffer[1] == 2)) || link->buffer[2] != 10) {
            ++link->rejected;
            discard_byte(link);
            continue;
        }
        if (link->count < 10) return 0;
        sum = 0;
        for (i = 0; i < 9; ++i) sum = (uint8_t)(sum + link->buffer[i]);
        if (CAR_LINK_ENABLE_BENCH && link->buffer[1] == 2) {
            uint16_t motor = (uint16_t)(link->buffer[3] | ((uint16_t)link->buffer[4] << 8));
            uint16_t duration = (uint16_t)(link->buffer[5] | ((uint16_t)link->buffer[6] << 8));
            uint16_t pulse = (uint16_t)(link->buffer[7] | ((uint16_t)link->buffer[8] << 8));
            int stop = motor == 0u && pulse == 0u && duration == 0u;
            int motor_test = motor > 0u && motor <= CAR_LINK_BENCH_MOTOR_MAX &&
                             pulse == 0u && duration > 0u && duration <= CAR_LINK_BENCH_MOTOR_MS;
            int servo_test = motor == 0u && pulse >= CAR_LINK_BENCH_SERVO_MIN &&
                             pulse <= CAR_LINK_BENCH_SERVO_MAX && duration > 0u &&
                             duration <= CAR_LINK_BENCH_SERVO_MS;
            if (sum != link->buffer[9] || (!stop && !motor_test && !servo_test) ||
                (!stop && link->bench_active)) {
                ++link->rejected;
                discard_byte(link);
                continue;
            }
            link->count = 0;
            link->target_speed = 0;
            link->servo = pulse ? pulse : CAR_LINK_SERVO_CENTER;
            link->bench_motor = motor;
            link->bench_servo = pulse;
            link->bench_duration_ms = duration;
            link->bench_active = (uint8_t)!stop;
            link->drive_active = 0;
            link->active = (uint8_t)!stop;
            link->timed_out = 0;
            link->last_control_ms = now_ms;
            ++link->sequence;
            ++link->accepted;
            return 1;
        }
        bits = 0;
        for (i = 0; i < 4; ++i) bits |= (uint32_t)link->buffer[3 + i] << (8 * i);
        memcpy(&speed, &bits, sizeof(speed));
        servo = (uint16_t)((uint16_t)link->buffer[7] | ((uint16_t)link->buffer[8] << 8));
        if (link->buffer[1] == 4) {
            if (sum != link->buffer[9] || !isfinite(speed) || speed < 0 ||
                (servo & ~3u) || link->applied_duty || link->bench_active ||
                (link->drive_active && link->target_speed != 0)) {
                ++link->rejected; discard_byte(link); continue;
            }
            link->count = 0;
            link->encoder_counts_per_meter = speed;
            link->encoder_options = servo;
            ++link->encoder_config_sequence;
            ++link->sequence; ++link->accepted;
            return 1;
        }
        {
        int drive = link->buffer[1] == 3;
        int stop = drive && speed == 0.0f && servo == 0u;
        int valid = drive
            ? (stop || (fabsf(speed) <= CAR_LINK_DRIVE_PERCENT_MAX &&
                        servo >= CAR_LINK_DRIVE_SERVO_MIN && servo <= CAR_LINK_DRIVE_SERVO_MAX))
            : (speed == 0.0f && servo >= 250u && servo <= 1250u);
        if (sum != link->buffer[9] || !isfinite(speed) || !valid) {
            ++link->rejected;
            discard_byte(link);
            continue;
        }
        link->count = 0;
        link->bench_active = 0;
        link->bench_motor = 0;
        link->bench_servo = 0;
        link->target_speed = speed;
        link->servo = stop ? CAR_LINK_SERVO_CENTER : servo;
        link->last_control_ms = now_ms;
        link->active = (uint8_t)!stop;
        link->drive_active = (uint8_t)(drive && !stop);
        link->timed_out = 0;
        ++link->sequence;
        ++link->accepted;
        return 1;
        }
    }
    return 0;
}

int car_link_tick(car_link_t *link, uint32_t now_ms)
{
    if (link->bench_active &&
        (uint32_t)(now_ms - link->last_control_ms) >= link->bench_duration_ms) {
        link->bench_active = 0;
        link->drive_active = 0;
        link->active = 0;
        link->bench_motor = 0;
        link->bench_servo = 0;
        link->target_speed = 0;
        link->servo = CAR_LINK_SERVO_CENTER;
        return 1;
    }
    /* One-shot bench commands have their own fixed deadline; ordinary control
       commands still require the communication watchdog. */
    if (!link->bench_active && link->active &&
        (uint32_t)(now_ms - link->last_control_ms) >= CAR_LINK_TIMEOUT_MS) {
        link->active = 0;
        link->timed_out = 1;
        link->target_speed = 0;
        link->servo = CAR_LINK_SERVO_CENTER;
        link->bench_active = 0;
        link->drive_active = 0;
        link->bench_motor = 0;
        link->bench_servo = 0;
        ++link->timeouts;
        return 1;
    }
    return 0;
}

void car_link_bench_outputs(const car_link_t *link, uint32_t now_ms,
                            uint16_t *motor, uint16_t *servo)
{
    uint32_t elapsed = (uint32_t)(now_ms - link->last_control_ms);
    *motor = 0;
    *servo = 0;
    if (!CAR_LINK_ENABLE_BENCH || !link->active || !link->bench_active ||
        elapsed >= link->bench_duration_ms) return;
    if (link->bench_motor > 0u && link->bench_motor <= CAR_LINK_BENCH_MOTOR_MAX &&
        link->bench_servo == 0u && link->bench_duration_ms <= CAR_LINK_BENCH_MOTOR_MS)
        *motor = link->bench_motor;
    if (link->bench_motor == 0u && link->bench_servo >= CAR_LINK_BENCH_SERVO_MIN &&
        link->bench_servo <= CAR_LINK_BENCH_SERVO_MAX &&
        link->bench_duration_ms <= CAR_LINK_BENCH_SERVO_MS)
        *servo = link->bench_servo;
}

void car_link_outputs(const car_link_t *link, uint32_t now_ms,
                      int16_t *motor, uint16_t *servo)
{
    uint16_t bench_motor;
    uint32_t elapsed = (uint32_t)(now_ms - link->last_control_ms);
    *motor = 0;
    *servo = 0;
    if (!link->active) return;
    if (link->drive_active && elapsed < CAR_LINK_TIMEOUT_MS) {
        *motor = (int16_t)(link->target_speed * 100.0f);
        *servo = link->servo;
    } else if (link->bench_active) {
        car_link_bench_outputs(link, now_ms, &bench_motor, servo);
        /* Preserve the direction of the already-tested unsigned bench pulse. */
        *motor = -(int16_t)bench_motor;
    }
}

void car_motor_init(car_motor_t *motor)
{
    memset(motor, 0, sizeof(*motor));
    motor->direction = -1;
}

void car_motor_step(car_motor_t *motor, int16_t requested, uint32_t now_ms)
{
    uint32_t elapsed = (uint32_t)(now_ms - motor->last_step_ms);
    int8_t direction = requested >= 0 ? 1 : -1;
    uint16_t target = (uint16_t)(requested >= 0 ? requested : -requested);
    uint16_t step;
    motor->last_step_ms = now_ms;
    if (target > CAR_LINK_DRIVE_DUTY_MAX) target = CAR_LINK_DRIVE_DUTY_MAX;
    if (!target || direction != motor->direction) {
        if (motor->duty) motor->stopped_ms = now_ms;
        motor->duty = 0;
        motor->startup_active = 0;
        if (!target || (uint32_t)(now_ms - motor->stopped_ms) < CAR_LINK_MOTOR_REVERSE_WAIT_MS)
            return;
        motor->direction = direction;
        /* Direction changes at zero; acceleration starts on the next tick. */
        return;
    }
    /* Never catch up a stalled main loop with a large acceleration step. */
    if (elapsed > 10u) elapsed = 10u;
    step = (uint16_t)(elapsed * CAR_LINK_MOTOR_RAMP_PER_MS);
    if (motor->duty > target) motor->duty = target;
    else if ((uint16_t)(target - motor->duty) <= step) motor->duty = target;
    else motor->duty += step;
}

static void put_float(uint8_t *output, float value)
{
    uint32_t bits;
    unsigned int i;
    memcpy(&bits, &value, sizeof(bits));
    for (i = 0; i < 4; ++i) output[i] = (uint8_t)(bits >> (8 * i));
}

void car_link_feedback(const car_link_t *link, float measured_speed,
                       uint8_t output[CAR_LINK_FEEDBACK_SIZE])
{
    unsigned int i;
    uint8_t sum = 0;
    output[0] = 0x42;
    output[1] = 0x08;
    output[2] = CAR_LINK_FEEDBACK_SIZE;
    put_float(output + 3, link->target_speed);
    put_float(output + 7, isfinite(measured_speed) ? measured_speed : 0.0f);
    output[11] = (uint8_t)link->servo;
    output[12] = (uint8_t)(link->servo >> 8);
    output[13] = (uint8_t)((link->active ? 1u : 0u) | (link->timed_out ? 2u : 0u) |
                          ((link->drive_active || link->bench_active) ? 0u : 4u) |
                          (CAR_LINK_ENABLE_BENCH ? 8u : 0u) |
                          (link->bench_active && link->bench_motor ? 16u : 0u) |
                          (link->bench_active && link->bench_servo ? 32u : 0u) |
                          64u | 128u); /* Percent-drive supported; encoder unavailable. */
    output[14] = link->sequence;
    for (i = 0; i < 15; ++i) sum = (uint8_t)(sum + output[i]);
    output[15] = sum;
}
