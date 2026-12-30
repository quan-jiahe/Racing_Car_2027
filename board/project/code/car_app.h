#ifndef CAR_APP_H
#define CAR_APP_H
#include "qj.h"

/* 板端和桌面共用的参数入口。标定尺寸指送给算法的图像尺寸。 */
void car_defaults(QjCamera *camera, QjSettings *settings, float *track, int *fps, int *gray);
void car_init(void);
void car_start(void);
const QjOutput *car_frame(const uint8_t *pixels, int stride_bytes, QjFormat format,
                          QjSensors sensors);
#endif
