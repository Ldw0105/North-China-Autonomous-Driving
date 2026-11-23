#include "tc264_usb_bench.h"
#include "car_link.h"
#include "car_odometry.h"
#include "car_hardware_config.h"
#if defined(CAR_ODOMETRY_ENCODER_INPUT) != defined(CAR_ODOMETRY_ENCODER_DIRECTION)
#error Define both encoder input and direction from the confirmed current wiring, or neither
#endif
#if CAR_ENCODER_HARDWARE_ENABLED && defined(CAR_ODOMETRY_ENCODER_INPUT) && defined(CAR_ODOMETRY_ENCODER_DIRECTION)
#include "../Driver/LQ_GPT12_ENC.h"
#define BENCH_ENCODER_BOUND 1
#else
#define BENCH_ENCODER_BOUND 0
#endif
#include "../Driver/LQ_GPIO.h"
#include "../Driver/LQ_GTM.h"
#include "../Driver/LQ_UART.h"
#include <IfxCpu.h>
#include <IfxCpu_Irq.h>
#include <IfxScuWdt.h>
#include <IfxStm.h>

/* Motor EN/PWM routing follows the user's working chassis firmware. */
#define BENCH_MOTOR_PIN IfxGtm_ATOM0_0_TOUT8_P02_8_OUT
#define BENCH_SERVO_PIN IfxGtm_TOM1_1_TOUT31_P33_9_OUT
#define BENCH_MOTOR_HZ 1000u
#define BENCH_SERVO_HZ 50u
#define BENCH_TIMER_PRIORITY 114

static volatile car_link_t bench_link;
static volatile uint32 bench_time_ms;
static volatile uint8 bench_feedback_pending;
static volatile uint8 bench_ready;
static car_motor_t bench_motor;
static car_odometry_t bench_odometry;
static IfxStm_CompareConfig bench_timer;
static IfxGtm_Tom_Pwm_Driver bench_servo_driver;
static uint16 bench_servo_period;

static int bench_servo_init(void)
{
    IfxGtm_Tom_Pwm_Config config;
    float32 ticks;
    /* Restore the proven TOM route without changing the motor's GTM clock.
       FXCLK2 keeps the 50 Hz period inside TOM's 16-bit counter. */
    IfxGtm_Cmu_enableClocks(&MODULE_GTM, IFXGTM_CMU_CLKEN_FXCLK);
    ticks = IfxGtm_Cmu_getFxClkFrequency(&MODULE_GTM, IfxGtm_Cmu_Fxclk_2, FALSE)
            / BENCH_SERVO_HZ;
    if (!(ticks >= 1.0f && ticks <= 65535.0f)) return 0;
    bench_servo_period = (uint16)(ticks + 0.5f);
    IfxGtm_Tom_Pwm_initConfig(&config, &MODULE_GTM);
    config.tom = BENCH_SERVO_PIN.tom;
    config.tomChannel = BENCH_SERVO_PIN.channel;
    config.pin.outputPin = &BENCH_SERVO_PIN;
    config.clock = IfxGtm_Tom_Ch_ClkSrc_cmuFxclk2;
    config.period = bench_servo_period;
    config.dutyCycle = 0;
    config.synchronousUpdateEnabled = TRUE;
    IfxGtm_Tom_Pwm_init(&bench_servo_driver, &config);
    IfxGtm_Tom_Pwm_start(&bench_servo_driver, TRUE);
    return 1;
}

static void bench_servo_write(uint16 duty)
{
    uint16 compare = (uint16)(((uint32)duty * bench_servo_period + 5000u) / 10000u);
    IfxGtm_Tom_Ch_setCompareOneShadow(&MODULE_GTM.TOM[BENCH_SERVO_PIN.tom],
                                     BENCH_SERVO_PIN.channel, compare);
}

static void bench_apply(car_link_t *link, uint32 now_ms)
{
    int16_t motor;
    uint16_t servo;
    car_link_outputs(link, now_ms, &motor, &servo);
    car_motor_step(&bench_motor, motor, now_ms);
    link->applied_duty=(int16_t)(bench_motor.direction>0 ? bench_motor.duty : -(int16_t)bench_motor.duty);
    /* A changed direction is only exposed after PWM has reached zero. */
    ATOM_PWM_SetDuty(BENCH_MOTOR_PIN, bench_motor.duty, BENCH_MOTOR_HZ);
    PIN_Write(P11_3, bench_motor.direction > 0 ? 1 : 0);
    bench_servo_write(servo);
}

IFX_INTERRUPT(tc264_bench_timer_isr, 0, BENCH_TIMER_PRIORITY);
void tc264_bench_timer_isr(void)
{
    car_link_t state;
    IfxStm_clearCompareFlag(&MODULE_STM0, bench_timer.comparator);
    IfxStm_increaseCompare(&MODULE_STM0, bench_timer.comparator, bench_timer.ticks);
    ++bench_time_ms;
    state = bench_link;
    if (car_link_tick(&state, bench_time_ms)) {
        bench_feedback_pending = 1;
    }
    bench_apply(&state, bench_time_ms);
#if BENCH_ENCODER_BOUND
    if(bench_time_ms % 10u == 0u)
        car_odometry_sample(&bench_odometry,ENC_GetCounter(CAR_ODOMETRY_ENCODER_INPUT),bench_time_ms);
#endif
    bench_link = state;
    if (bench_time_ms % 50u == 0u)
        bench_feedback_pending = 1;
}

static void bench_read_uart(void)
{
    car_link_t state;
    uint8 bytes[16];
    uint8 i;
    uint8 count = IfxAsclin_getRxFifoFillLevel(&MODULE_ASCLIN0);
    if (!count) return;
    if (count > sizeof(bytes)) count = sizeof(bytes);
    IfxAsclin_read8(&MODULE_ASCLIN0, bytes, count);
    state = bench_link;
    for (i = 0; i < count; ++i) {
        uint32_t previous_config=state.encoder_config_sequence;
        if (car_link_receive(&state, bytes[i], bench_time_ms)) {
            if(previous_config!=state.encoder_config_sequence) {
                /* Discard counts collected under the previous sign/scale. */
#if BENCH_ENCODER_BOUND
                (void)ENC_GetCounter(CAR_ODOMETRY_ENCODER_INPUT);
#endif
                car_odometry_configure(&bench_odometry,state.encoder_counts_per_meter,
                                       state.encoder_options,bench_time_ms);
            }
            bench_apply(&state, bench_time_ms);
            bench_feedback_pending = 1;
        }
    }
    bench_link = state;
}

int tc264_usb_bench_rx_irq(void)
{
    if (!bench_ready) return 0;
    bench_read_uart();
    return 1;
}

int tc264_usb_bench_main(void)
{
    car_link_t state;
    IfxCpu_disableInterrupts();
    IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
    IfxScuWdt_disableSafetyWatchdog(IfxScuWdt_getSafetyWatchdogPassword());
    car_link_init(&state);
    car_motor_init(&bench_motor);
    car_odometry_init(&bench_odometry);
    car_odometry_configure(&bench_odometry,0,1,0);
    bench_link = state;

    /* Report startup before PWM initialization; RX cannot actuate yet. */
    UART_InitConfig(UART0_RX_P14_1, UART0_TX_P14_0, 115200u);
    {
        uint8_t packet[CAR_LINK_FEEDBACK_SIZE];
        car_link_feedback(&state, 0.0f, packet);
        UART_PutBuff(UART0, packet, CAR_LINK_FEEDBACK_SIZE);
    }
    IfxCpu_disableInterrupts();

    /* Initialize only the custom carrier pins; CPU1 remains at its init mutex.
       Camera, display, key and PID demos must not overwrite these outputs. */
    PIN_InitConfig(P11_3, PIN_MODE_OUTPUT, 0);
    /* Binding comes from the user's confirmed wiring in car_hardware_config.h. */
#if BENCH_ENCODER_BOUND
    ENC_InitConfig(CAR_ODOMETRY_ENCODER_INPUT, CAR_ODOMETRY_ENCODER_DIRECTION);
#endif
    ATOM_PWM_InitConfig(BENCH_MOTOR_PIN, 0, BENCH_MOTOR_HZ);
    if (!bench_servo_init()) {
        /* Invalid PWM clock: leave the motor at zero and accept no commands. */
        while (1) {}
    }

    IfxStm_initCompareConfig(&bench_timer);
    bench_timer.comparator = IfxStm_Comparator_0;
    bench_timer.ticks = IfxStm_getTicksFromMicroseconds(&MODULE_STM0, 1000u);
    bench_timer.triggerPriority = BENCH_TIMER_PRIORITY;
    bench_timer.typeOfService = IfxSrc_Tos_cpu0;
    IfxCpu_Irq_installInterruptHandler((void *)tc264_bench_timer_isr, BENCH_TIMER_PRIORITY);
    IfxStm_initCompare(&MODULE_STM0, &bench_timer);
    bench_ready = 1;
    bench_feedback_pending = 1;
    IfxCpu_enableInterrupts();

    while (1) {
        uint8_t packet[CAR_LINK_FEEDBACK_SIZE];
        uint8_t odometry_packet[CAR_ODOMETRY_SIZE];
        car_odometry_t odometry;
        uint32_t now_ms;
        boolean interrupts = IfxCpu_disableInterrupts();
        /* Poll pending bytes as well as servicing RX interrupts. */
        bench_read_uart();
        uint8 pending = bench_feedback_pending;
        state = bench_link;
        bench_feedback_pending = 0;
        bench_apply(&state, bench_time_ms);
        bench_link=state;
        odometry=bench_odometry;
        now_ms=bench_time_ms;
        IfxCpu_restoreInterrupts(interrupts);
        if (pending) {
            car_link_feedback(&state, odometry.speed_mps, packet);
            UART_PutBuff(UART0, packet, CAR_LINK_FEEDBACK_SIZE);
            car_odometry_frame(&odometry,now_ms,state.applied_duty,state.sequence,odometry_packet);
            UART_PutBuff(UART0, odometry_packet, CAR_ODOMETRY_SIZE);
        }
    }
}
