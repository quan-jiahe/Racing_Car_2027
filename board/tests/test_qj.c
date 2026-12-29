#include "qj_setup.h"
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
    puts("qj tests passed");
    return 0;
}
