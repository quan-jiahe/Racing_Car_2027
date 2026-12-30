#include "car_app.h"
#include "qj_setup.h"

static QjCar car;
static QjOutput result;

void car_defaults(QjCamera *camera, QjSettings *settings, float *track, int *fps, int *gray) {
    *camera = qj_camera;
    *settings = qj_settings;
    *track = QJ_TRACK_M;
    *fps = QJ_CAMERA_FPS;
#ifdef QJ_CAMERA_GRAY
    *gray = QJ_CAMERA_GRAY;
#else
    *gray = 0;
#endif
}

void car_init(void) { qj_init(&car, &qj_camera); }
void car_start(void) { qj_reset(&car); }

const QjOutput *car_frame(const uint8_t *pixels, int stride_bytes, QjFormat format,
                          QjSensors sensors) {
    sensors.track = QJ_TRACK_M;
    qj_step(&car, pixels, stride_bytes, format, &sensors, &qj_settings, &result);
    return &result;
}
