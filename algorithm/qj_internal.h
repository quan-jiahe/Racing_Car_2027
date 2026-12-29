#ifndef QJ_INTERNAL_H
#define QJ_INTERNAL_H
#include "qj.h"
#include <math.h>

#define QJ_RAD 0.017453292519943295f
#define QJ_TAU 6.283185307179586f
#define QJ_DY 0.034f

static inline float row_x(int row) { return 0.15f + 0.035f * row; }
static inline float col_y(int col) { return (col - QJ_COLS / 2) * QJ_DY; }
static inline float square(float x) { return x * x; }
static inline float lower(float a, float b) { return a < b ? a : b; }
static inline float clip(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

void qj_segment(QjCar *, const uint8_t *, int, QjFormat, QjOutput *);
void qj_trace(QjCar *, const QjSettings *, QjOutput *);
void qj_classify(const QjCar *, const QjSettings *, QjOutput *);
void qj_drive(QjControl *, const QjSensors *, const QjSettings *, QjOutput *);
#endif
