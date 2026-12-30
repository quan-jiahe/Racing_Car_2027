#include "qj_setup.h"
#include "car_app.h"
#include "wheel_control.h"
#include <stdio.h>
#include <string.h>

#define CHECK(cond) do { if (!(cond)) { puts(#cond); return 1; } } while (0)

static QjCar car;
static QjOutput out;
static uint8_t pixels[120][188*3+8];

int main(void) {
    QjCamera camera = qj_camera;
    camera.width = 188;
    camera.height = 120;
    QjSensors sensors = {.dt = 1.0f/30, .track = QJ_TRACK_M};
    qj_init(&car, &camera);
    for (int fmt = QJ_GRAY8; fmt <= QJ_YUYV; ++fmt) {
        memset(pixels, 255, sizeof pixels);
        for (int y = 0; y < camera.height; ++y) {
            uint8_t *line = pixels[y];
            for (int x = 0; x < camera.width; ++x) {
                int value = x >= 50 && x < 138 ? 255 : 0;
                if (fmt == QJ_YUYV) {
                    line[2*x] = value ? 235 : 16;
                    line[2*x+1] = 128;
                } else {
                    int bytes = fmt == QJ_GRAY8 ? 1 : (fmt <= QJ_BGR888 ? 3 : 2);
                    memset(line+x*bytes, value, bytes);
                }
            }
        }
        qj_reset(&car);
        qj_step(&car, pixels[0], sizeof pixels[0], fmt, &sensors, &qj_settings, &out);
        CHECK(out.threshold == 0 && out.observed && out.target_row >= 0);
        CHECK(out.left_mps > 0 && out.right_mps > 0);
    }
    memset(pixels, 127, sizeof pixels);
    qj_reset(&car);
    qj_step(&car, pixels[0], sizeof pixels[0], QJ_GRAY8, &sensors, &qj_settings, &out);
    CHECK(out.threshold == 127 && !out.observed && out.target_row == -1);
    CHECK(out.element == QJ_GAP);
    /* 单侧红砖离开画面后，按里程维持通行状态，直到车尾通过。 */
    qj_reset(&car);
    for (int y = 0; y < camera.height; ++y) {
        for (int x = 0; x < camera.width; ++x) {
            uint8_t *rgb = &pixels[y][3*x];
            int road = x >= 36 && x < 152;
            int brick = x >= 124 && x < 152;
            rgb[0] = road ? 230 : 40;
            rgb[1] = brick ? 35 : (road ? 230 : 64);
            rgb[2] = brick ? 35 : (road ? 230 : 126);
        }
    }
    qj_step(&car, pixels[0], sizeof pixels[0], QJ_RGB888, &sensors, &qj_settings, &out);
    CHECK(out.stage == QJ_PASS_BRICK && out.element == QJ_BRICK);
    CHECK(car.control.right_brick_m > 0 && car.control.left_brick_m == 0);
    CHECK(out.left_mps < out.right_mps);
    for (int y = 0; y < camera.height; ++y)
        memset(&pixels[y][3*124], 230, 3*(152-124));
    sensors.left_m = sensors.right_m = 0.10f;
    qj_step(&car, pixels[0], sizeof pixels[0], QJ_RGB888, &sensors, &qj_settings, &out);
    CHECK(out.stage == QJ_PASS_BRICK && car.red_pixels == 0);
    sensors.left_m = sensors.right_m = 0.45f;
    qj_step(&car, pixels[0], sizeof pixels[0], QJ_RGB888, &sensors, &qj_settings, &out);
    CHECK(out.stage == QJ_LANE && car.control.right_brick_m == 0);
    /* 只转满 360° 而距切点仍有 19 cm 时不能换环。继续前进 15 cm，
     * 应在同一帧切换轮速。切换后的反向惯性必须从新环转角中扣除。 */
    memset(pixels, 127, sizeof pixels);
    for (int first = -1; first <= 1; first += 2) {
        qj_reset(&car);
        QjControl *s = &car.control;
        s->stage = QJ_TURN;
        s->ring_type = QJ_EIGHT;
        s->direction = first;
        s->rings_left = 2;
        s->radius = 0.60f;
        s->turn = 6.2831853f;
        s->tangent_x = 0.19f;
        sensors.left_m = sensors.right_m = sensors.gyro_rad_s = 0;
        qj_step(&car, pixels[0], sizeof pixels[0], QJ_GRAY8, &sensors, &qj_settings, &out);
        CHECK(out.stage == QJ_TURN && out.eight_side == first);
        sensors.left_m = sensors.right_m = 0.15f;
        qj_step(&car, pixels[0], sizeof pixels[0], QJ_GRAY8, &sensors, &qj_settings, &out);
        CHECK(out.eight_side == -first && out.eight_turn == 0);
        CHECK(first*(out.left_mps - out.right_mps) < 0);
        sensors.gyro_rad_s = 0.30f*first;
        qj_step(&car, pixels[0], sizeof pixels[0], QJ_GRAY8, &sensors, &qj_settings, &out);
        CHECK(out.eight_turn < 0);
        sensors.gyro_rad_s = 0;
        s->turn = 6.27f;
        qj_step(&car, pixels[0], sizeof pixels[0], QJ_GRAY8, &sensors, &qj_settings, &out);
        CHECK(out.stage == QJ_LANE && !out.eight_side && !s->rings_left && s->cooldown > 0);
    }
    /* 同一个标定头文件经板端入口读取。 */
    QjCamera defaults;
    QjSettings settings;
    float track;
    int fps, gray;
    car_defaults(&defaults, &settings, &track, &fps, &gray);
    CHECK(defaults.width == qj_camera.width && defaults.height == qj_camera.height);
    CHECK(settings.speed == qj_settings.speed && settings.order == qj_settings.order);
    CHECK(track == QJ_TRACK_M && fps == QJ_CAMERA_FPS && gray == QJ_CAMERA_GRAY);

    if (defaults.width == 188 && defaults.height == 120) {
        car_init();
        car_start();
        const QjOutput *stop = car_frame(pixels[0], sizeof pixels[0], QJ_GRAY8, sensors);
        CHECK(stop->target_row < 0 && stop->stage == QJ_LANE);
    }
    WheelLoop loop = {0};
    WheelGains gains = {0.2f, 0.1f, 0.5f, 0.3f};
    CHECK(wheel_update(&loop, &gains, 2, 0, 0.005f) == gains.limit);
    CHECK(loop.integral == 0);
    CHECK(wheel_update(&loop, &gains, -2, 0, 0.005f) == -gains.limit);
    CHECK(wheel_update(&loop, &gains, 0.4f, 0, 0.005f) > 0 && loop.integral > 0);
    CHECK(wheel_update(&loop, &gains, 0, 0.2f, 0.005f) == 0 && loop.integral == 0);
    puts("qj tests passed");
    return 0;
}
