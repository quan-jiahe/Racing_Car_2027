#include "qj_internal.h"

/* 八字两环的内沿各是一段圆弧。以模板圆心为原点，在蓝白交界处取样。
 * 拟合 x²+y² = 2ax + 2by + c，消去常数项后只需求解一个二元方程。 */
typedef struct {
    float x, y, radius;
} Circle;

typedef struct {
    float x, y, z, xx, xy, yy, xz, yz;
    int n;
} Moments;

static void sample(Moments *m, float x, float y, float lo, float hi) {
    float z = x*x + y*y;
    if (z < lo || z > hi) return;
    m->x += x;   m->y += y;   m->z += z;
    m->xx += x*x; m->xy += x*y; m->yy += y*y;
    m->xz += x*z; m->yz += y*z;
    ++m->n;
}

static int fit_inner(const uint8_t *mask, float cx, float cy, float inner, Circle *arc) {
    Moments m = {0};
    float lo = square(inner - 0.16f), hi = square(inner + 0.16f);
    for (int row = 0; row < QJ_ROWS; ++row) {
        float x = row_x(row) - cx;
        if (fabsf(x) > inner + 0.18f) continue;
        int dx = x < 0 ? -1 : 1;
        for (int col = 0; col < QJ_COLS; ++col) {
            int k = row*QJ_COLS + col;
            if (mask[k] != 0) continue;
            float y = col_y(col) - cy;
            int dy = y < 0 ? -1 : 1;
            /* 从圆内向外找白路，取相邻格点的中点，排除外沿和视野边缘。 */
            if (row+dx >= 0 && row+dx < QJ_ROWS && mask[k+dx*QJ_COLS] == 1)
                sample(&m, x + dx*0.0175f, y, lo, hi);
            if (col+dy >= 0 && col+dy < QJ_COLS && mask[k+dy] == 1)
                sample(&m, x, y + dy*QJ_DY/2, lo, hi);
        }
    }
    if (m.n < 12) return 0;
    float inv = 1.0f/m.n;
    float xx = m.xx - m.x*m.x*inv, yy = m.yy - m.y*m.y*inv;
    float xy = m.xy - m.x*m.y*inv;
    float xz = m.xz - m.x*m.z*inv, yz = m.yz - m.y*m.z*inv;
    float det = xx*yy - xy*xy;
    if (det < 0.0002f*m.n*m.n) return 0; /* 短弧接近直线，无法确定圆心 */
    float a = (xz*yy - yz*xy)/(2*det), b = (yz*xx - xz*xy)/(2*det);
    arc->x = cx+a;
    arc->y = cy+b;
    arc->radius = sqrtf((m.z - 2*(a*m.x + b*m.y))*inv + a*a + b*b);
    return 1;
}

/* 两圆心连线的中点是切点，垂线给出直道方向。近场两侧弧线出视野后
 * 停止拟合，避免把重叠区域的白路中心误当成直道中线。 */
static void locate(QjControl *s, const uint8_t *mask, float half) {
    float dx = s->radius*sinf(s->tangent_heading), dy = s->radius*cosf(s->tangent_heading);
    Circle left, right;
    if (!fit_inner(mask, s->tangent_x+dx, s->tangent_y-dy, s->radius-half, &left) ||
        !fit_inner(mask, s->tangent_x-dx, s->tangent_y+dy, s->radius-half, &right)) return;
    float x = (left.x+right.x)/2, y = (left.y+right.y)/2;
    dx = left.x-right.x;
    dy = right.y-left.y;
    float r = sqrtf(dx*dx + dy*dy)/2;
    if (fabsf(r-s->radius) > 0.13f || fabsf(left.radius+half-r) > 0.08f ||
        fabsf(right.radius+half-r) > 0.08f || fabsf(x-s->tangent_x) > 0.20f ||
        fabsf(y-s->tangent_y) > 0.20f || dy <= 0) return;
    float gain = s->tangent_seen ? 0.20f : 1.0f;
    s->tangent_x += gain*(x-s->tangent_x);
    s->tangent_y += gain*(y-s->tangent_y);
    s->tangent_heading += gain*(atan2f(dx,dy)-s->tangent_heading);
    s->radius += gain*(r-s->radius);
    s->tangent_seen = 1;
}

/* 环中段的外沿离直道和另一环都较远。比较外沿图像与预测圆弧，
 * 用半径对横坐标的影响量做一次最小二乘修正。切点附近不改半径。 */
static void refine_radius(QjControl *s, const QjOutput *out, float half, float c, float t) {
    int side = s->direction;
    float cx = s->tangent_x - side*s->radius*t;
    float cy = s->tangent_y + side*s->radius*c;
    float outer = s->radius + half;
    float sum = 0, weight = 0;
    int count = 0;
    for (int row = 0; row < QJ_ROWS && row_x(row) <= 0.48f; ++row) {
        QjRow band = out->rows[row];
        if (!band.found) continue;
        float edge = side > 0 ? band.left : band.right;
        int col = (int)(edge/QJ_DY + QJ_COLS/2 + 1.5f - 0.5f*side) - 1;
        if (col < 0 || col >= QJ_COLS || out->mask[row*QJ_COLS+col] != 0) continue;
        float x = row_x(row)-cx;
        if (fabsf(x) > 0.85f*outer) continue;
        float span = sqrtf(square(outer)-square(x));
        float error = edge - (cy - side*span);
        if (fabsf(error) > 0.22f) continue;
        float slope = side*(c - outer/span) + x*t/span;
        sum += slope*error;
        weight += slope*slope;
        ++count;
    }
    if (count >= 3 && weight > 1) {
        s->radius = clip(s->radius + 0.06f*clip(sum/weight, -0.06f, 0.06f), 0.48f, 0.95f);
    }
}

/* 回程能重新看见对侧内沿。以当前环心为支点修正公共切线方向，
 * 消除陀螺慢漂带来的换环相位误差。 */
static void align_return(QjControl *s, const QjOutput *out, float half) {
    float side_r = s->direction*s->radius;
    float dx = side_r*sinf(s->tangent_heading), dy = side_r*cosf(s->tangent_heading);
    float cx = s->tangent_x-dx, cy = s->tangent_y+dy;
    Circle other;
    if (!fit_inner(out->mask, s->tangent_x+dx, s->tangent_y-dy, s->radius-half, &other))
        return;
    if (fabsf(other.radius+half-s->radius) > 0.11f) return;
    float x = s->direction*(other.x-cx), y = s->direction*(cy-other.y);
    if (fabsf(sqrtf(x*x+y*y)-2*s->radius) > 0.20f) return;
    float error = atan2f(x,y) - s->tangent_heading;
    error = atan2f(sinf(error),cosf(error));
    if (fabsf(error) > 0.35f) return;
    s->tangent_heading += 0.12f*error;
    s->tangent_x = cx + side_r*sinf(s->tangent_heading);
    s->tangent_y = cy - side_r*cosf(s->tangent_heading);
}

float qj_eight_step(QjControl *s, const QjSettings *cfg, const QjOutput *out,
                    float speed, float ds, float yaw) {
    /* 编码器给出轴中点路程，陀螺给出有符号角增量。用中间航向积分，
     * 将同一个切点转到当前车体系。换环时保留这个坐标系。 */
    float x = s->tangent_x, y = s->tangent_y;
    float c = cosf(yaw), t = sinf(yaw);
    s->tangent_x = c*x + t*y - ds*cosf(yaw/2);
    s->tangent_y = c*y - t*x + ds*sinf(yaw/2);
    s->tangent_heading -= yaw;
    if (s->stage == QJ_APPROACH && s->tangent_x > 0.38f)
        locate(s, out->mask, cfg->lane_width/2);

    if (s->stage == QJ_TURN && s->turn > 4.6f && s->turn < 5.8f)
        align_return(s, out, cfg->lane_width/2);
    c = cosf(s->tangent_heading);
    t = sinf(s->tangent_heading);
    s->remaining = s->tangent_x*c + s->tangent_y*t;
    float lateral = s->tangent_y*c - s->tangent_x*t;
    float look = s->stage == QJ_APPROACH ? clip(s->remaining*0.60f, 0.34f, 0.62f) : 0.34f;
    float lead = clip(speed*0.14f, 0.025f, 0.085f); /* 留出执行器响应距离 */
    if (s->stage == QJ_APPROACH) {
        if (s->remaining > lead)
            return clip(2*speed/look*(t + lateral/look), -1.2f, 1.2f);
        s->stage = QJ_TURN;
        s->turn = 0;
    } else {
        s->turn += s->direction*yaw;
        /* 航向转满一圈不能保证车已回到切点。只在同向、接近切线、
         * 距离切点剩下响应距离时换环或出环。 */
        if (s->turn > 5.2f && c > 0.86f && fabsf(lateral) < 0.14f &&
            s->remaining <= lead && s->remaining > -0.20f) {
            s->turn = 0;
            if (--s->rings_left == 0) return 0;
            s->direction = -s->direction;
        }
    }

    if (s->turn > 0.70f && s->turn < 3.75f)
        refine_radius(s, out, cfg->lane_width/2, c, t);

    /* 由切点恢复本环圆心，用径向误差和切向航向误差修正前馈曲率。 */
    int side = s->direction;
    float cx = s->tangent_x - side*s->radius*t, cy = s->tangent_y + side*s->radius*c;
    float distance = sqrtf(cx*cx + cy*cy);
    float error = side*(distance-s->radius);
    float heading_sin = -side*cx/distance;
    return clip(speed*(side/s->radius + 2/look*(heading_sin + error/look)), -2, 2);
}
