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

typedef struct {
    const uint8_t *pixels;
    int stride;
    QjFormat format;
} QjImage;

void qj_segment(QjCar *, const QjImage *, QjOutput *);
float qj_edge_y(const QjCar *, const QjImage *, const QjOutput *, int row, int outside, int step);
void qj_trace(QjCar *, const QjSettings *, QjOutput *);
void qj_classify(const QjCar *, const QjSettings *, QjOutput *);
int qj_brick_path(QjCar *, const QjImage *, const QjSettings *, float, QjOutput *);
float qj_eight_step(QjControl *, const QjSettings *, const QjOutput *, float, float, float);
void qj_drive(QjCar *, const QjImage *, const QjSensors *, const QjSettings *, QjOutput *);
#endif
