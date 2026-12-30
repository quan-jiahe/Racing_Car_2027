#include "qj_internal.h"

/* 固定安装时只建一次逆透视查表，表项是原图像素索引，不含行填充。 */
void qj_init(QjCar *car, const QjCamera *camera) {
    car->camera = *camera;
    qj_reset(car);
    float pitch = camera->pitch_deg * QJ_RAD;
    float cosine = cosf(pitch), sine = sinf(pitch);
    int calibrated = camera->fx > 0 && camera->fy > 0;
    float focal = camera->width / (2 * tanf(camera->hfov_deg * QJ_RAD / 2));
    float fx = calibrated ? camera->fx : focal;
    float fy = calibrated ? camera->fy : focal;
    float cx = calibrated ? camera->cx : (camera->width - 1) * 0.5f;
    float cy = calibrated ? camera->cy : (camera->height - 1) * 0.5f;

    for (int row = 0; row < QJ_ROWS; ++row) {
        float forward = row_x(row) - camera->forward_m;
        float depth = forward * cosine + camera->height_m * sine;
        for (int col = 0; col < QJ_COLS; ++col) {
            int index = row * QJ_COLS + col;
            car->lookup[index] = -1;
            if (depth <= 0.0001f) continue;
            float u = col_y(col) / depth;
            float v = (camera->height_m * cosine - forward * sine) / depth;
            float r2 = u*u + v*v;
            float scale = 1 + r2 * (camera->k1 + r2 * camera->k2);
            float dx = 2*camera->p1*u*v + camera->p2*(r2 + 2*u*u);
            float dy = camera->p1*(r2 + 2*v*v) + 2*camera->p2*u*v;
            float px = cx + fx*(u*scale + dx) + 0.5f;
            float py = cy + fy*(v*scale + dy) + 0.5f;
            if (px >= 0 && px < camera->width && py >= 0 && py < camera->height)
                car->lookup[index] = (int)py * camera->width + (int)px;
        }
    }
}

void qj_reset(QjCar *car) {
    QjControl reset = {0};
    reset.previous_type = QJ_UNKNOWN;
    car->control = reset;
}

void qj_step(QjCar *car, const uint8_t *pixels, int stride_bytes, QjFormat format,
             const QjSensors *sensors, const QjSettings *settings, QjOutput *out) {
    QjImage image = {pixels, stride_bytes, format};
    qj_segment(car, &image, out);
    qj_trace(car, settings, out);
    qj_classify(car, settings, out);
    qj_drive(car, &image, sensors, settings, out);
}
