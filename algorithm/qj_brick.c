#include "qj_internal.h"

/* 从八邻域白路边界向外找红色。砖的侧面会遮住真正的路边。 */
static int red_edge(const uint8_t *line, int col, int step) {
    for (int i = 0; i < 2 && col >= 0 && col < QJ_COLS; ++i, col += step) {
        if (line[col] == 2) return 1;
        if (line[col] != 0) break;
    }
    return 0;
}

/* 近处砖离开相机下沿时，前轮已经接近它，但车尾还没通过。
 * 用编码器距离记住两侧占用，不按帧数计时，停车时不提前解除。 */
static float hold_distance(float previous, float traveled, int rows) {
    if (rows >= 2) return 0.36f;
    return previous > traveled ? previous-traveled : 0;
}

int qj_brick_path(QjCar *car, const QjImage *image, const QjSettings *cfg,
                  float traveled, QjOutput *out) {
    QjControl *state = &car->control;
    if (car->red_pixels < 2 && !state->left_brick_m && !state->right_brick_m) return 0;

    float half = cfg->lane_width/2;
    float center_sum = 0, weight_sum = 0;
    int left_rows = 0, right_rows = 0;
    int target = -1;
    const float preview = 0.29f;
    for (int row = 0; row < QJ_ROWS && row_x(row) <= 0.96f; ++row) {
        QjRow band = out->rows[row];
        if (!band.found) continue;
        const uint8_t *line = out->mask + row*QJ_COLS;
        /* 边界坐标落在相邻格中心的中点，取左、右紧邻的外侧格。 */
        int left_col = (int)(band.left/QJ_DY + QJ_COLS/2 + 1.0f) - 1;
        int right_col = (int)(band.right/QJ_DY + QJ_COLS/2 + 1.0f);
        int left = red_edge(line, left_col, -1);
        int right = red_edge(line, right_col, 1);
        left_rows += left;
        right_rows += right;

        /* 只利用近场可靠边界估算中线，远场的砖仅用于提前判断对侧占用。 */
        float distance = fabsf(row_x(row)-preview);
        if (distance > 0.15f) continue;
        if (target < 0 || distance < fabsf(row_x(target)-preview)) target = row;
        int use_left = !left && left_col >= 0 && line[left_col] != 3;
        int use_right = !right && right_col < QJ_COLS && line[right_col] != 3;
        if (!use_left && !use_right) continue;
        float span = band.right-band.left;
        if (use_left && use_right && fabsf(span-cfg->lane_width) > 0.06f) continue;
        if (use_left) band.left = qj_edge_y(car, image, out, row, left_col, 1);
        if (use_right) band.right = qj_edge_y(car, image, out, row, right_col, -1);
        float center = use_left ? band.left+half : band.right-half;
        if (use_left && use_right) center = (band.left+band.right)/2;
        float weight = 1-distance/0.16f;
        center_sum += weight*center;
        weight_sum += weight;
    }

    state->left_brick_m = hold_distance(state->left_brick_m, traveled, left_rows);
    state->right_brick_m = hold_distance(state->right_brick_m, traveled, right_rows);
    int left = state->left_brick_m > 0, right = state->right_brick_m > 0;
    if ((!left && !right) || !out->observed || target < 0 || weight_sum == 0) return 0;

    /* 单侧靠空旷一侧留余量。两侧交替时走中间，避免车头摆入下一块砖。 */
    float center = center_sum/weight_sum;
    float shift = (left-right)*0.018f;
    out->target_row = target;
    out->avoid = center + shift - out->rows[target].center;
    return 1;
}
