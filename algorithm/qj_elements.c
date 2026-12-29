#include "qj_internal.h"

/* 在赛道坐标系内匹配模板。每隔两行两列采样，近点权重 4，远点 3。
 * 每一类只保留误差最小的几何参数，避免相邻半径相互拉低置信度。 */
enum { DISTANCES = 20, RADII = 6 };
static const float radius[RADII] = {0.50f, 0.55f, 0.60f, 0.65f, 0.72f, 0.86f};
static float distance(int i) { return 0.18f + 0.08f*i; }

typedef struct {
    int16_t left, right, arc_left, arc_right, eight;
} Errors;
typedef struct {
    float error, distance, radius;
} Fit;

static void consider(Fit *best, float error, float d, float r) {
    if (error < best->error) *best = (Fit){error, d, r};
}

static void match_shapes(QjOutput *out, float half) {
    Errors errors[DISTANCES][RADII] = {0};
    int cross[DISTANCES] = {0}, gap[DISTANCES] = {0};
    int samples = 0, weight_sum = 0, normal = 0;
    float cosine = cosf(out->heading), sine = sinf(out->heading);
    float inner[RADII], outer[RADII];
    for (int j = 0; j < RADII; ++j) {
        inner[j] = radius[j] > half ? square(radius[j]-half) : 0;
        outer[j] = square(radius[j]+half);
    }
    for (int row = 0; row < QJ_ROWS; row += 2) {
        for (int col = 0; col < QJ_COLS; col += 2) {
            int mask = out->mask[row*QJ_COLS+col];
            if (mask >= 2) continue;
            float x = row_x(row), y = col_y(col)-out->offset;
            float forward = x*cosine + y*sine;
            float lateral = y*cosine - x*sine;
            if (forward < 0.14f || forward > 1.35f || fabsf(lateral) > 1.05f) continue;
            int weight = forward < 0.82f ? 4 : 3;
            int base = fabsf(lateral) < half;
            ++samples;
            weight_sum += weight;
            normal += (base != mask)*weight;
            for (int i = 0; i < DISTANCES; ++i) {
                float dx = forward-distance(i);
                int approach = base && dx < 0;
                cross[i] += ((base || fabsf(dx) < half) != mask)*weight;
                gap[i] += (approach != mask)*weight;
                for (int j = 0; j < RADII; ++j) {
                    float dl = dx*dx + square(lateral+radius[j]);
                    float dr = dx*dx + square(lateral-radius[j]);
                    int left = dl >= inner[j] && dl <= outer[j];
                    int right = dr >= inner[j] && dr <= outer[j];
                    Errors *e = &errors[i][j];
                    e->left += ((base || left) != mask)*weight;
                    e->right += ((base || right) != mask)*weight;
                    e->eight += ((base || left || right) != mask)*weight;
                    e->arc_left += ((approach || (left && dx >= -0.01f)) != mask)*weight;
                    e->arc_right += ((approach || (right && dx >= -0.01f)) != mask)*weight;
                }
            }
        }
    }

    out->element = QJ_UNKNOWN;
    out->confidence = 0;
    out->distance = 0;
    out->radius = 0.60f;
    if (samples < 55) return;
    float total = (float)weight_sum;
    Fit fits[QJ_CLASSES];
    for (int i = 0; i < QJ_CLASSES; ++i) fits[i] = (Fit){2, 0, 0.60f};
    fits[QJ_NORMAL].error = normal/total;
    for (int i = 0; i < DISTANCES; ++i) {
        float d = distance(i);
        consider(&fits[QJ_CROSS], cross[i]/total+0.010f, d, 0.60f);
        consider(&fits[QJ_GAP], gap[i]/total+0.006f, d, 0.60f);
        for (int j = 0; j < RADII; ++j) {
            Errors e = errors[i][j];
            float r = radius[j];
            consider(&fits[QJ_LEFT], e.left/total+0.012f, d, r);
            consider(&fits[QJ_RIGHT], e.right/total+0.012f, d, r);
            consider(&fits[QJ_CURVE], lower(e.arc_left, e.arc_right)/total+0.010f, d, r);
            consider(&fits[QJ_EIGHT], e.eight/total+0.018f, d, r);
        }
    }
    int best = QJ_NORMAL;
    float second = 2;
    for (int i = QJ_CURVE; i <= QJ_GAP; ++i) {
        if (fits[i].error < fits[best].error) {
            second = fits[best].error;
            best = i;
        } else second = lower(second, fits[i].error);
    }
    Fit fit = fits[best];
    float improvement = fits[QJ_NORMAL].error-fit.error;
    float margin = second-fit.error;
    out->distance = fit.distance;
    out->radius = fit.radius;
    if (best != QJ_NORMAL && (improvement < 0.045f || fit.error > 0.31f || margin < 0.008f)) {
        out->element = QJ_NORMAL;
        out->confidence = clip(0.42f-fit.error, 0.05f, 0.55f);
    } else {
        out->element = best;
        out->confidence = clip((1-2.8f*fit.error)*(0.38f+clip(improvement*5, 0, 0.62f))
                               *(0.75f+clip(margin*3, 0, 0.25f)), 0, 1);
    }
}

void qj_classify(const QjCar *car, const QjSettings *cfg, QjOutput *out) {
    float width = cfg->lane_width;
    match_shapes(out, width/2);
    int red = 0, near_red = 0, near = 0, far = 0, stripes = 0;
    float red_sum = 0;
    for (int row = 0; row < QJ_ROWS; ++row) {
        int dark = 0, middle = 0;
        float x = row_x(row);
        for (int col = 0; col < QJ_COLS; ++col) {
            int i = row*QJ_COLS+col, mask = out->mask[i];
            if (mask == 3) continue;
            float lateral = col_y(col)-out->offset;
            if (mask == 2 && x < 0.75f) red_sum += lateral;
            if (fabsf(lateral) < width*0.74f) {
                if (mask == 2) {
                    ++red;
                    near_red += x < 0.65f;
                } else if (mask == 1) {
                    if (x < 0.52f) ++near;
                    else ++far;
                }
            }
            if (fabsf(lateral) < width*0.42f) {
                ++middle;
                dark += mask == 0 && car->dark[i];
            }
        }
        if (middle > 4 && dark >= 2 && dark > 0.22f*middle && dark < 0.8f*middle) ++stripes;
    }
    out->avoid = 0;
    out->observed = near+far > 12;
    if (red > 5 && near_red > 1) {
        out->element = QJ_BRICK;
        out->confidence = clip(red/55.0f, 0.45f, 0.95f);
        out->avoid = red_sum > 0 ? -0.105f : 0.105f;
    } else if (stripes >= 2 && out->element == QJ_NORMAL) {
        out->element = QJ_ZEBRA;
        out->confidence = 0.60f;
    }
    if (near < 4 && far > 25) {
        out->element = QJ_ENTRY;
        out->confidence = 0.65f;
    } else if (near < 3 && far < 5) {
        out->element = QJ_GAP;
        out->confidence = 0.75f;
    }
}
