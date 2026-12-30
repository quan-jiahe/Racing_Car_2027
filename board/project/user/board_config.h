#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
/* 示例接线。确认实车电机驱动、编码器方向和比例后再启用输出。 */
#ifndef CAR_DRIVE_ENABLED
#define CAR_DRIVE_ENABLED 0
#endif
#ifndef CAR_USE_IMU660RA
#define CAR_USE_IMU660RA 0
#endif
#ifndef CAR_USE_MT9V03X
#define CAR_USE_MT9V03X 0
#endif
#define CAR_RUN_PIN P03_4             /* 低电平运行，松开停车 */
#define CAR_PWM_LEFT  TCPWM_CH00_P03_1
#define CAR_PWM_RIGHT TCPWM_CH01_P03_0
#define CAR_DIR_LEFT  P03_2
#define CAR_DIR_RIGHT P03_3
#define CAR_PWM_HZ 17000
#define CAR_TICK_MS 5
#define CAR_FRAME_TIMEOUT_MS 150
#define CAR_LEFT_M_PER_TICK  (0.060f * 3.14159265f / 4096)
#define CAR_RIGHT_M_PER_TICK (0.060f * 3.14159265f / 4096)
#define CAR_GYRO_SIGN 1.0f
#define CAR_GYRO_BIAS_DPS 0.0f
/* 前馈、比例、积分、最大占空比，均为待实测初值。 */
#define CAR_LEFT_GAINS  {0.25f, 0.10f, 0.40f, 0.30f}
#define CAR_RIGHT_GAINS {0.25f, 0.10f, 0.40f, 0.30f}
#endif
