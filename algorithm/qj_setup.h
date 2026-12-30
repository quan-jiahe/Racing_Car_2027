#ifndef QJ_SETUP_H
#define QJ_SETUP_H
#include "qj.h"

/* 仿真导出值。请按实际采集分辨率、安装位置和镜头重新标定。 */
#define QJ_TRACK_M 0.155f
#define QJ_CAMERA_FPS 30
#define QJ_CAMERA_GRAY 0

static const QjCamera qj_camera = {
    .width = 188,
    .height = 120,
    .height_m = 0.23f,
    .forward_m = 0.085f,
    .pitch_deg = 35.0f,
    .hfov_deg = 100.0f,
    .k1 = 0.0f,
    .fx = 0.0f,
    .fy = 0.0f,
    .cx = 0.0f,
    .cy = 0.0f,
    .k2 = 0.0f,
    .p1 = 0.0f,
    .p2 = 0.0f,
};

static const QjSettings qj_settings = {
    .lane_width = 0.45f,
    .speed = 0.55f,
    .ring_speed = 0.35f,
    .lookahead = 0.43f,
    .max_gap = 0.85f,
    .mag_axis_deg = 0.0f,
    .mag_phase_deg = 0.0f,
    .kp = 0.0f,
    .ki = 0.0f,
    .kd = 0.0f,
    .order = 1,
    .allow_straight_gap = 0,
    .mag_assist = 1,
};
#endif
