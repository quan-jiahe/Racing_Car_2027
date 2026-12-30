#ifndef WHEEL_CONTROL_H
#define WHEEL_CONTROL_H
typedef struct { float integral; } WheelLoop;
typedef struct { float feedforward, kp, ki, limit; } WheelGains;

/* 输入 m/s、秒，输出带符号占空比，1.0 表示满量程。左右各一份状态。 */
float wheel_update(WheelLoop *loop, const WheelGains *gains,
                   float target, float measured, float dt);
#endif
