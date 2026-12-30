#include "wheel_control.h"

float wheel_update(WheelLoop *loop, const WheelGains *g,
                   float target, float measured, float dt) {
    if (target == 0) {
        loop->integral = 0;
        return 0;
    }
    float error = target - measured;
    float integral = loop->integral + g->ki * error * dt;
    float duty = g->feedforward * target + g->kp * error + integral;
    /* 饱和时只允许积分向解除饱和的方向变化。 */
    if ((duty <= g->limit || error < 0) && (duty >= -g->limit || error > 0))
        loop->integral = integral;
    if (duty > g->limit) return g->limit;
    if (duty < -g->limit) return -g->limit;
    return duty;
}
