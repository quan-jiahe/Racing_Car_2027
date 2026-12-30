#ifndef CAR_BOARD_H
#define CAR_BOARD_H
#include "qj.h"
void car_board_init(void);
void car_board_poll(void);
void car_board_tick(void);

/* 在主循环里提交完整帧。返回前采集端不能覆盖 pixels。 */
void car_board_submit(const uint8_t *pixels, int width, int height, int stride,
                      QjFormat format, const QjSensors *field);
#endif
