#include "qj_internal.h"
#include <stdlib.h>

/* YUYV 每两像素共用一对色度，采用 BT.601 限幅范围。 */
typedef struct { int r, g, b; } Color;

static int channel(int scaled) {
    int value = (scaled + 128) / 256;
    return value < 0 ? 0 : (value > 255 ? 255 : value);
}

static Color pixel(const uint8_t *line, int x, QjFormat format) {
    if (format == QJ_GRAY8)
        return (Color){line[x], line[x], line[x]};
    if (format == QJ_RGB888 || format == QJ_BGR888) {
        const uint8_t *p = line + 3*x;
        return format == QJ_RGB888 ? (Color){p[0], p[1], p[2]}
                                   : (Color){p[2], p[1], p[0]};
    }
    if (format == QJ_YUYV) {
        const uint8_t *pair = line + 4*(x/2);
        int y = 298*(line[2*x] - 16);
        int u = pair[1] - 128, v = pair[3] - 128;
        return (Color){channel(y + 409*v), channel(y - 100*u - 208*v),
                       channel(y + 516*u)};
    }
    const uint8_t *p = line + 2*x;
    int word = format == QJ_RGB565_LE ? p[0] + 256*p[1] : p[1] + 256*p[0];
    return (Color){(word >> 11)*255/31, ((word >> 5)&63)*255/63, (word&31)*255/31};
}

static int gray(Color c) {
    return (9798*c.r + 19235*c.g + 3735*c.b + 16384) >> 15;
}

/* 大津法。最大化类间方差，并列取第一个阈值。单色帧不产生白路。 */
static int otsu(const uint32_t *hist, int last) {
    double sum = 0, partial = 0, best = -1;
    uint32_t total = 0, count = 0;
    int threshold = 0;
    for (int i = 0; i <= last; ++i) {
        total += hist[i];
        sum += (double)i * hist[i];
    }
    for (int i = 0; i <= last; ++i) {
        if (!hist[i]) continue;
        count += hist[i];
        partial += (double)i * hist[i];
        if (count == total) return best < 0 ? i : threshold;
        double diff = sum*count - partial*total;
        double score = diff*diff / ((double)count * (total-count));
        if (score > best) {
            threshold = i;
            best = score;
        }
    }
    return threshold;
}

static int segment(Color c, int threshold, int shadow) {
    if (c.r > c.g + 27 && c.r > c.b + 22) return 2;
    if (2*c.b > c.r + c.g + 26) return 0;
    /* 仅低色差像素允许使用暗区二次大津阈值，避免将蓝地面并入白路。 */
    int neutral = abs(c.r-c.g) <= 10 && abs(c.r-c.b) <= 10 && abs(c.g-c.b) <= 10;
    return gray(c) > (neutral ? shadow : threshold);
}

/* 逆透视横向格距 34 mm，窄通道内单靠格点会丢掉毫米级的横偏。
 * 仅在选定的边界两格间回查原图，取白色与外侧像素交界的中点。
 * step 指向白路内部，outside 是紧贴白路的外侧格。 */
float qj_edge_y(const QjCar *car, const QjImage *image, const QjOutput *out,
                int row, int outside, int step) {
    int cell = row*QJ_COLS + outside;
    int width = car->camera.width;
    int start = car->lookup[cell], end = car->lookup[cell+step];
    int x0 = start%width, y0 = start/width;
    int dx = end%width - x0, dy = end/width - y0;
    int count = abs(dx);
    float fraction = 0.5f;
    for (int i = 1; i <= count; ++i) {
        int y = y0 + (dy*i + (dy >= 0 ? count/2 : -count/2))/count;
        Color c = pixel(image->pixels + y*image->stride, x0+(dx > 0 ? i : -i), image->format);
        if (segment(c, out->threshold, out->shadow_threshold) == 1) {
            fraction = (i-0.5f)/count;
            break;
        }
    }
    return col_y(outside) + step*fraction*QJ_DY;
}

void qj_segment(QjCar *car, const QjImage *image, QjOutput *out) {
    const uint8_t *pixels = image->pixels;
    int stride = image->stride;
    QjFormat format = image->format;
    int width = car->camera.width;
    for (int i = 0; i < 256; ++i) car->histogram[i] = 0;
    /* 在原图统计，避免逆透视采样密度和视野外填充改变阈值。 */
    for (int y = 0; y < car->camera.height; ++y) {
        const uint8_t *line = pixels + y*stride;
        for (int x = 0; x < width; ++x)
            ++car->histogram[gray(pixel(line, x, format))];
    }
    out->threshold = otsu(car->histogram, 255);
    out->shadow_threshold = format == QJ_GRAY8 ? out->threshold :
                            otsu(car->histogram, out->threshold);
    car->red_pixels = 0;
    for (int i = 0; i < QJ_CELLS; ++i) {
        int index = car->lookup[i];
        if (index < 0) {
            out->mask[i] = 3;
            continue;
        }
        Color c = pixel(pixels + index/width*stride, index%width, format);
        out->mask[i] = segment(c, out->threshold, out->shadow_threshold);
        if (out->mask[i] == 2) ++car->red_pixels;
        car->dark[i] = c.r < 70 && c.g < 70 && c.b < 70;
    }
}
