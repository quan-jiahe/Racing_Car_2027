#include "qj_internal.h"

/* 横向偏差单位 m，输出附加偏航角速度 rad/s。三个增益默认为零。 */
static float pid(QjControl *state, const QjSettings *cfg, float error, float dt) {
    if (dt <= 0) return 0;
    state->integral = clip(state->integral + error*dt, -0.3f, 0.3f);
    float rate = state->has_error ? (error-state->previous_error)/dt : 0;
    state->previous_error = error;
    state->has_error = 1;
    return clip(cfg->kp*error + cfg->ki*state->integral + cfg->kd*rate, -0.5f, 0.5f);
}

static void approach(QjControl *state, const QjSettings *cfg, const QjOutput *out,
                     float traveled) {
    int kind = out->element;
    if (kind != state->previous_type) state->stable = 0;
    state->previous_type = kind;
    ++state->stable;
    state->cooldown = clip(state->cooldown-traveled, 0, 0.65f);
    int ring = kind == QJ_LEFT || kind == QJ_RIGHT || kind == QJ_EIGHT;
    if (state->stage == QJ_LANE && state->cooldown == 0 && ring &&
        state->stable >= 2 && out->confidence > 0.48f &&
        out->distance > 0.22f && out->distance < 0.68f) {
        state->ring_type = kind;
        state->direction = kind == QJ_EIGHT ? cfg->order : (kind == QJ_LEFT ? -1 : 1);
        state->rings_left = kind == QJ_EIGHT ? 2 : 1;
        state->remaining = out->distance;
        state->radius = clip(out->radius, 0.48f, 0.95f);
        state->stage = QJ_APPROACH;
    }
    if (state->stage != QJ_APPROACH) return;
    /* 临近切点时停止视觉修正，以编码器累计距离确定入环时刻。 */
    state->remaining -= traveled;
    if (kind == state->ring_type && out->confidence > 0.48f && out->distance < 0.75f &&
        fabsf(out->distance-state->remaining) < 0.12f && state->remaining > 0.23f)
        state->remaining += 0.14f*(out->distance-state->remaining);
    if (state->remaining <= 0.035f) {
        state->stage = QJ_TURN;
        state->turn = 0;
    }
}

static float turn(QjControl *state, const QjSettings *cfg, const QjOutput *out,
                  float speed, float yaw_change) {
    float omega = state->direction*speed/state->radius;
    float increment = state->direction*yaw_change;
    if (increment > 0) state->turn += increment;
    if (state->turn > 0.65f && state->turn < QJ_TAU-0.65f && out->target_row >= 0) {
        QjRow target = out->rows[out->target_row];
        float width = target.right-target.left;
        if (width > cfg->lane_width*0.65f && width < cfg->lane_width*1.32f)
            omega += clip(out->offset*2.5f, -0.30f, 0.30f);
    }
    if (state->turn >= QJ_TAU-0.035f) {
        state->turn = 0;
        state->direction *= -1;
        if (--state->rings_left == 0) {
            state->stage = QJ_LANE;
            state->cooldown = 0.65f;
            state->prior = 0;
            state->integral = 0;
            state->has_error = 0;
        }
    }
    return omega;
}

/* 输入为前向和右向两路电磁信号的幅值与正交解调结果，单位必须一致。 */
static float field_angle(const QjSensors *s, const QjSettings *cfg) {
    float phase = -cfg->mag_phase_deg*QJ_RAD;
    float real = s->right_re*cosf(phase)-s->right_im*sinf(phase);
    float imag = s->right_re*sinf(phase)+s->right_im*cosf(phase);
    float sign = s->forward_re*real+s->forward_im*imag >= 0 ? 1 : -1;
    float forward = s->forward_amp < 0.001f ? 0.001f : s->forward_amp;
    return atan2f(sign*s->right_amp, forward) + cfg->mag_axis_deg*QJ_RAD;
}

static float pursuit(float speed, float x, float y) {
    return 2*speed*y/(x*x+y*y);
}

void qj_drive(QjControl *state, const QjSensors *s, const QjSettings *cfg, QjOutput *out) {
    float dt = clip(s->dt, 0, 0.2f);
    float odometry = (s->left_m+s->right_m)/2;
    float traveled = state->has_odometry ? odometry-state->previous_m : 0;
    state->has_odometry = 1;
    state->previous_m = odometry;
    approach(state, cfg, out, traveled > 0 ? traveled : 0);

    int kind = out->element;
    int visible = out->target_row >= 0 && out->observed;
    float speed = cfg->speed < 0.15f ? 0.15f : cfg->speed;
    float omega = 0;
    if (state->stage != QJ_LANE) speed = lower(speed, cfg->ring_speed);
    if (state->stage == QJ_TURN) {
        omega = turn(state, cfg, out, speed, s->gyro_rad_s*dt);
    } else if (visible) {
        state->in_gap = 0;
        float x = row_x(out->target_row);
        float y = out->rows[out->target_row].center + out->avoid;
        state->prior = clip(out->offset*0.45f, -0.25f, 0.25f);
        if (state->stage == QJ_APPROACH) state->prior = out->offset*0.25f;
        if (state->stage == QJ_APPROACH || kind == QJ_CROSS)
            y = out->offset + tanf(out->heading)*x;
        if (kind == QJ_ENTRY) speed = lower(speed, 0.35f);
        omega = clip(pursuit(speed, x, y) + pid(state, cfg, y, dt), -5, 5);
    } else {
        if (!state->in_gap) state->gap_start = odometry;
        state->in_gap = 1;
        int straight = cfg->allow_straight_gap && odometry-state->gap_start < cfg->max_gap;
        speed = straight ? lower(speed, 0.25f) : 0;
    }

    out->using_field = cfg->mag_assist && state->stage == QJ_LANE && s->field_valid &&
                       (out->target_row < 0 || kind == QJ_ENTRY || kind == QJ_GAP);
    if (out->using_field) {
        speed = lower(cfg->speed, 0.32f);
        omega = clip(1.85f*field_angle(s, cfg), -1.3f, 1.3f);
        if (visible && s->field_strength > 350) {
            float vision = pursuit(speed, row_x(out->target_row), out->rows[out->target_row].center);
            omega = clip(0.36f*omega + 0.64f*vision, -1.3f, 1.3f);
        }
    }
    /* 右转时左轮更快。输出交给板端速度闭环，单位 m/s。 */
    out->stage = state->stage;
    out->left_mps = speed + omega*s->track/2;
    out->right_mps = speed - omega*s->track/2;
}
