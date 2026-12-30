#ifndef QJ_H
#define QJ_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 车体系原点在驱动轴中点，前方 x 正，右方 y 正，右转角速度正。
 * 除相机角度和安装补偿为度外，统一用 m、s、rad。 */
enum { QJ_ROWS = 39, QJ_COLS = 61, QJ_CELLS = QJ_ROWS * QJ_COLS };
typedef enum {
    QJ_GRAY8, QJ_RGB888, QJ_BGR888, QJ_RGB565_LE, QJ_RGB565_BE, QJ_YUYV
} QjFormat;
typedef enum {
    QJ_NORMAL, QJ_CURVE, QJ_LEFT, QJ_RIGHT, QJ_EIGHT, QJ_CROSS,
    QJ_GAP, QJ_ENTRY, QJ_ZEBRA, QJ_BRICK, QJ_UNKNOWN, QJ_CLASSES
} QjElement;
typedef enum { QJ_LANE, QJ_APPROACH, QJ_TURN, QJ_PASS_BRICK } QjStage;

typedef struct {
    int width, height;
    float height_m, forward_m, pitch_deg, hfov_deg, k1;
    /* 实测内参可替代视场角近似，fx 和 fy 同为 0 时使用 hfov。 */
    float fx, fy, cx, cy, k2, p1, p2;
} QjCamera;

typedef struct {
    float lane_width, speed, ring_speed, lookahead, max_gap;
    float mag_axis_deg, mag_phase_deg;
    float kp, ki, kd;
    int order, allow_straight_gap, mag_assist; /* order: +1 先右，-1 先左 */
} QjSettings;

typedef struct {
    float dt, left_m, right_m, gyro_rad_s, track;
    float field_strength, forward_amp, forward_re, forward_im;
    float right_amp, right_re, right_im;
    int field_valid;
} QjSensors;

typedef struct {
    float left, right, center;  /* 这一行的左右界与平滑中线，单位 m */
    int found;
} QjRow;

typedef struct {
    float left_mps, right_mps;
    float offset, heading, confidence, distance, radius;
    float avoid; /* 红砖通行目标 y = rows[target_row].center + avoid，单位 m */
    int element, stage, target_row, threshold, shadow_threshold;
    int observed, using_field;
    QjRow rows[QJ_ROWS];
    uint8_t mask[QJ_CELLS];    /* 0 背景，1 白路，2 砖，3 视野外 */
    int eight_side; /* +1 右环，-1 左环，0 未进入八字控制 */
    float eight_radius, eight_remaining, eight_turn; /* 半径、切线方向剩余距离、转角 */
} QjOutput;

typedef struct {
    int stage, previous_type, stable, ring_type, direction, rings_left;
    int has_odometry, in_gap;
    float previous_m, gap_start, cooldown, prior;
    float remaining, radius, turn;
    float tangent_x, tangent_y, tangent_heading; /* 八字公共切点及直道方向，车体系 */
    int tangent_seen;
    float integral, previous_error;
    int has_error;
    float brick_trim; /* 通过窄通道时补偿左右轮不对称，单位 rad/s */
    float left_brick_m, right_brick_m; /* 砖离开近场视野后，还需保持避让的里程 */
} QjControl;

/* 每辆车各有一份上下文，放在静态 RAM。无堆分配，无图像整帧拷贝。 */
typedef struct {
    QjCamera camera;
    QjControl control;
    int32_t lookup[QJ_CELLS];
    uint32_t histogram[256];
    uint8_t contour[(QJ_ROWS + 2) * (QJ_COLS + 2)];
    uint8_t dark[QJ_CELLS];
    int red_pixels;
} QjCar;

void qj_init(QjCar *car, const QjCamera *camera);
void qj_reset(QjCar *car);
void qj_step(QjCar *car, const uint8_t *pixels, int stride_bytes, QjFormat format,
             const QjSensors *sensors, const QjSettings *settings, QjOutput *out);

#ifdef __cplusplus
}
#endif
#endif
