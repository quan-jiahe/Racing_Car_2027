#include "qj_internal.h"

enum { STRIDE = QJ_COLS + 2, LEFT = 1, RIGHT = 2, WHITE = 4 };

/* Moore 八邻域，方向从右开始顺时针。回到同一有向边才算闭合，
 * 因而对角相连的细路和有孔的环岛均可追踪。外圈固定补黑。 */
static void follow(uint8_t *map, int start, int back) {
    static const int delta[] = {1, STRIDE+1, STRIDE, STRIDE-1,
                                -1, -STRIDE-1, -STRIDE, 1-STRIDE};
    int point = start, second = -1;
    for (;;) {
        int direction = back, steps = 0;
        while (!map[point + delta[direction]]) {
            if (direction == 4) map[point] |= LEFT;
            if (direction == 0) map[point] |= RIGHT;
            if (++steps == 8) return;
            direction = (direction + 1) & 7;
        }
        int next = point + delta[direction];
        if (point == start && next == second) return;
        if (second < 0) second = next;
        back = ((direction & 6) + 6) & 7;
        point = next;
    }
}

static void contours(uint8_t *map, const uint8_t *mask) {
    for (int i = 0; i < (QJ_ROWS+2)*STRIDE; ++i) map[i] = 0;
    for (int row = 0; row < QJ_ROWS; ++row) {
        for (int col = 0; col < QJ_COLS; ++col) {
            int i = row*QJ_COLS + col;
            /* 只补白路间的单格黑缝，保留红砖和视野外区域。 */
            int hole = mask[i] == 0 && col > 0 && col+1 < QJ_COLS &&
                       mask[i-1] == 1 && mask[i+1] == 1;
            if (mask[i] == 1 || hole) map[(row+1)*STRIDE+1+col] = WHITE;
        }
    }
    for (int p = STRIDE; p < (QJ_ROWS+1)*STRIDE; ++p) {
        if (!map[p]) continue;
        if (!map[p-1] && !(map[p]&LEFT)) follow(map, p, 4);
        if (!map[p+1] && !(map[p]&RIGHT)) follow(map, p, 0);
    }
}

/* 同行有多条候选路时，以中线连续性为主，路宽误差为辅。
 * 单边超出视野时按标定路宽补线。两边都不可见时沿用上一行。 */
static QjRow select_band(const uint8_t *edges, const uint8_t *mask,
                         float last, float width, int *complete) {
    QjRow best = {0};
    float best_cost = width*0.95f;
    int first = -1;
    for (int col = 0; col < QJ_COLS; ++col) {
        if (edges[col]&LEFT) first = col;
        if (!(edges[col]&RIGHT) || first < 0 || first == col) continue;
        float left = col_y(first) - QJ_DY/2;
        float right = col_y(col) + QJ_DY/2;
        float span = right-left, center = (left+right)/2;
        int cut_left = first == 0 || mask[first-1] == 3;
        int cut_right = col == QJ_COLS-1 || mask[col+1] == 3;
        if (cut_left && cut_right) center = clip(last, left, right);
        else if (cut_left) center = right-width/2;
        else if (cut_right) center = left+width/2;
        else if (span > 1.12f*width) center = clip(last, left+width/2, right-width/2);
        float cost = fabsf(center-last) + 0.2f*fabsf(lower(span, 2*width)-width);
        if (cost < best_cost) {
            best_cost = cost;
            best = (QjRow){left, right, 0.18f*last + 0.82f*center, 1};
            *complete = !cut_left && !cut_right;
        }
        first = -1;
    }
    return best;
}

void qj_trace(QjCar *car, const QjSettings *cfg, QjOutput *out) {
    contours(car->contour, out->mask);
    float width = cfg->lane_width, last = clip(car->control.prior, -0.4f, 0.4f);
    float sx = 0, sy = 0, sxx = 0, sxy = 0, best_distance = 1e6f;
    int count = 0, first = -1;
    out->target_row = -1;
    for (int row = 0; row < QJ_ROWS; ++row) {
        int complete = 0;
        QjRow band = select_band(car->contour + (row+1)*STRIDE+1,
                                 out->mask + row*QJ_COLS, last, width, &complete);
        out->rows[row] = band;
        if (!band.found) continue;
        if (first < 0) first = row;
        float x = row_x(row), span = band.right-band.left;
        last = band.center;
        float distance = fabsf(x-cfg->lookahead);
        if (x > 0.20f && x < 0.92f && distance < best_distance) {
            out->target_row = row;
            best_distance = distance;
        }
        if (complete && x <= 0.48f && span > 0.76f*width && span < 1.14f*width) {
            sx += x;
            sy += last;
            sxx += x*x;
            sxy += x*last;
            ++count;
        }
    }
    /* 近场最小二乘拟合 y = offset + tan(heading) * x。 */
    out->heading = 0;
    out->offset = first < 0 ? car->control.prior : clip(out->rows[first].center, -0.45f, 0.45f);
    if (count >= 3) {
        float slope = clip((count*sxy-sx*sy)/(count*sxx-sx*sx), -0.9f, 0.9f);
        out->offset = clip((sy-slope*sx)/count, -0.55f, 0.55f);
        out->heading = atanf(slope);
    }
}
