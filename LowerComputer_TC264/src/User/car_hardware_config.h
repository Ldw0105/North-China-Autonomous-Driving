#ifndef CAR_HARDWARE_CONFIG_H
#define CAR_HARDWARE_CONFIG_H
/* User-confirmed current vehicle wiring, 2026-10-20:
   first encoder A/pulse=P33.7, B/direction=P33.6, common ground.
   This binding is independent of encoder polarity and counts/m calibration.
   Set CAR_ENCODER_HARDWARE_ENABLED=0 for a vehicle without this connection. */
#ifndef CAR_ENCODER_HARDWARE_ENABLED
#define CAR_ENCODER_HARDWARE_ENABLED 1
#endif
#if CAR_ENCODER_HARDWARE_ENABLED
#ifndef CAR_ODOMETRY_ENCODER_INPUT
#define CAR_ODOMETRY_ENCODER_INPUT ENC2_InPut_P33_7
#endif
#ifndef CAR_ODOMETRY_ENCODER_DIRECTION
#define CAR_ODOMETRY_ENCODER_DIRECTION ENC2_Dir_P33_6
#endif
#endif
#endif
