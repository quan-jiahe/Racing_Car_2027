/* 在主循环或图像任务中调用。DMA 采集完成后，处理期间保持该缓冲区只读。 */
#include "qj_setup.h"

static QjCar car;
static QjOutput result;

void car_init(void) {
    qj_init(&car, &qj_camera);
}

/* 发车前清除上次运行的里程、转角、PID 和状态机记录。 */
void car_start(void) {
    qj_reset(&car);
}

/* 传入与图像时间戳对齐的传感器数据。返回结果有效至下一帧。
 * 将 left_mps / right_mps 分别送到左右轮速度环，不能直接写到 PWM。 */
const QjOutput *car_frame(const uint8_t *pixels, int stride_bytes, QjFormat format,
                          QjSensors sensors) {
    sensors.track = QJ_TRACK_M;
    qj_step(&car, pixels, stride_bytes, format, &sensors, &qj_settings, &result);
    return &result;
}
