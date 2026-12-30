#include "zf_common_headfile.h"
#include "car_board.h"
#include "board_config.h"
#include "car_app.h"
#include "wheel_control.h"
#include "qj_setup.h"

/* PIT0 每 5 ms 积分，主循环每帧取一次快照。 */
static volatile uint32_t now_ms, last_command;
static volatile float left_m, right_m, yaw_sum, target_l, target_r;
static uint32_t previous_frame;
static volatile int running;
static int ready;

#if CAR_DRIVE_ENABLED
static WheelLoop left_loop, right_loop;
static const WheelGains left_gains = CAR_LEFT_GAINS, right_gains = CAR_RIGHT_GAINS;

static void motor(pwm_channel_enum channel, gpio_pin_enum dir, float duty) {
    gpio_set_level(dir, duty >= 0);
    pwm_set_duty(channel, (uint32)((duty >= 0 ? duty : -duty) * PWM_DUTY_MAX));
}
#endif

void car_board_init(void) {
    car_init();
#if CAR_DRIVE_ENABLED
    gpio_init(CAR_RUN_PIN, GPI, 1, GPI_PULL_UP);
    gpio_init(CAR_DIR_LEFT, GPO, 0, GPO_PUSH_PULL);
    gpio_init(CAR_DIR_RIGHT, GPO, 0, GPO_PUSH_PULL);
    pwm_init(CAR_PWM_LEFT, CAR_PWM_HZ, 0);
    pwm_init(CAR_PWM_RIGHT, CAR_PWM_HZ, 0);
    encoder_quad_init(TC_CH07_ENCODER, TC_CH07_ENCODER_CH1_P07_6, TC_CH07_ENCODER_CH2_P07_7);
    encoder_quad_init(TC_CH20_ENCODER, TC_CH20_ENCODER_CH1_P08_1, TC_CH20_ENCODER_CH2_P08_2);
#endif
#if CAR_USE_IMU660RA
    if (imu660ra_init()) return;
#endif
#if CAR_USE_MT9V03X
    if (mt9v03x_init()) return;
#endif
    ready = 1;
    pit_ms_init(PIT_CH0, CAR_TICK_MS);
}

void car_board_tick(void) {
    now_ms += CAR_TICK_MS;
#if CAR_USE_IMU660RA
    imu660ra_get_gyro();
    float dps = imu660ra_gyro_transition(imu660ra_gyro_z) - CAR_GYRO_BIAS_DPS;
    yaw_sum += CAR_GYRO_SIGN * dps * 0.01745329252f * (CAR_TICK_MS * 0.001f);
#endif
#if CAR_DRIVE_ENABLED
    const float dt = CAR_TICK_MS * 0.001f;
    float dl = encoder_get_count(TC_CH07_ENCODER) * CAR_LEFT_M_PER_TICK;
    float dr = encoder_get_count(TC_CH20_ENCODER) * CAR_RIGHT_M_PER_TICK;
    encoder_clear_count(TC_CH07_ENCODER);
    encoder_clear_count(TC_CH20_ENCODER);
    left_m += dl;
    right_m += dr;
    if (gpio_get_level(CAR_RUN_PIN) || now_ms-last_command >= CAR_FRAME_TIMEOUT_MS) {
        target_l = target_r = 0;
        running = 0;
    }
    motor(CAR_PWM_LEFT, CAR_DIR_LEFT, wheel_update(&left_loop, &left_gains, target_l, dl/dt, dt));
    motor(CAR_PWM_RIGHT, CAR_DIR_RIGHT, wheel_update(&right_loop, &right_gains, target_r, dr/dt, dt));
#endif
}

void car_board_submit(const uint8_t *pixels, int width, int height, int stride,
                      QjFormat format, const QjSensors *field) {
    if (!ready || width != qj_camera.width || height != qj_camera.height) return;
#if CAR_DRIVE_ENABLED
    if (gpio_get_level(CAR_RUN_PIN)) return;
#endif
    QjSensors sensors = {0};
    if (field) sensors = *field;
    uint32_t key = interrupt_global_disable();
    uint32_t stamp = now_ms;
    int start = !running;
    sensors.left_m = left_m;
    sensors.right_m = right_m;
    float delta = yaw_sum;
    yaw_sum = 0;
    interrupt_global_enable(key);
    if (start) car_start();
    sensors.dt = start ? 1.0f/QJ_CAMERA_FPS : (stamp-previous_frame)*0.001f;
    sensors.gyro_rad_s = (!start && sensors.dt > 0) ? delta/sensors.dt : 0;
    previous_frame = stamp;
    const QjOutput *out = car_frame(pixels, stride, format, sensors);

    key = interrupt_global_disable();
    if (now_ms-stamp < CAR_FRAME_TIMEOUT_MS && (start || running)) {
        target_l = out->left_mps;
        target_r = out->right_mps;
        last_command = stamp;
        running = 1;
    }
    interrupt_global_enable(key);
}

void car_board_poll(void) {
#if CAR_USE_MT9V03X
    if (mt9v03x_finish_flag) {
        mt9v03x_finish_flag = 0;
        car_board_submit(&mt9v03x_image[0][0], MT9V03X_W, MT9V03X_H, MT9V03X_W, QJ_GRAY8, 0);
    }
#else
    /* 彩钻风采集层在这里提交已解码的彩色帧，或由采集任务直接调用 car_board_submit。 */
#endif
}
