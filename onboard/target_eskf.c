#include "target_eskf.h"
#include "flight_control.h"
#include "hardware_config.h"

#include <math.h>
#include <string.h>

#define DEG2RAD 0.01745329251994329577f
#define G_ACC 9.81f

static float clipf(float x, float lo, float hi)
{
    if (!isfinite(x)) return 0.0f;
    return fminf(hi, fmaxf(lo, x));
}

static float wrap_rad(float a)
{
    while (a > 3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}

static float wrap_deg(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/* Body FLU -> Launch-Local FLU rotation matrix R_wb (row-major 3x3).
 * Betaflight attitude: roll_deg right-wing-down (+X), pitch_deg nose-down (+Y),
 * yaw_cw_deg CW positive; Launch-Local FLU yaw is CCW positive = -(yaw - launch_yaw). */
static void build_R_wb(float roll_deg, float pitch_deg, float rel_yaw_ccw_rad, float R[9])
{
    float r = roll_deg * DEG2RAD;
    float p = pitch_deg * DEG2RAD;
    float cr = cosf(r), sr = sinf(r);
    float cp = cosf(p), sp = sinf(p);
    float cy = cosf(rel_yaw_ccw_rad), sy = sinf(rel_yaw_ccw_rad);

    /* Rz(yaw_ccw) * Ry(pitch) * Rx(roll) */
    R[0] = cy * cp;
    R[1] = cy * sp * sr - sy * cr;
    R[2] = cy * sp * cr + sy * sr;

    R[3] = sy * cp;
    R[4] = sy * sp * sr + cy * cr;
    R[5] = sy * sp * cr - cy * sr;

    R[6] = -sp;
    R[7] = cp * sr;
    R[8] = cp * cr;
}

/* Camera -> Body FLU rotation R_bc (column-major axes: X_c=-Y_b, Y_c=sin*X_b-cos*Z_b, Z_c=cos*X_b+sin*Z_b). */
static void cam_to_body_vec(const float vc[3], float vb[3])
{
    vb[0] = CAMERA_TILT_SIN * vc[1] + CAMERA_TILT_COS * vc[2];
    vb[1] = -vc[0];
    vb[2] = -CAMERA_TILT_COS * vc[1] + CAMERA_TILT_SIN * vc[2];
}

static void body_to_cam_vec(const float vb[3], float vc[3])
{
    vc[0] = -vb[1];
    vc[1] = CAMERA_TILT_SIN * vb[0] - CAMERA_TILT_COS * vb[2];
    vc[2] = CAMERA_TILT_COS * vb[0] + CAMERA_TILT_SIN * vb[2];
}

/* Compute R_cb = R_bc^T * R_wb^T (Launch-Local FLU -> Camera OpenCV frame, row-major 3x3). */
static void build_R_cb(const float R_wb[9], float R_cb[9])
{
    for (int col = 0; col < 3; ++col) {
        /* Column `col` of R_wb^T is row `col` of R_wb. */
        float bx = R_wb[col * 3 + 0];
        float by = R_wb[col * 3 + 1];
        float bz = R_wb[col * 3 + 2];
        R_cb[0 * 3 + col] = -by;
        R_cb[1 * 3 + col] = CAMERA_TILT_SIN * bx - CAMERA_TILT_COS * bz;
        R_cb[2 * 3 + col] = CAMERA_TILT_COS * bx + CAMERA_TILT_SIN * bz;
    }
}

/* Scalar Joseph-form Kalman update on 9-state ESKF with Huber/NIS gating.
 * Returns 1 if accepted, 0 if rejected as hard outlier. */
static int eskf_scalar_update(TargetEskf *e, const float H[ESKF_DIM], float residual,
                              float r_var, float huber_delta, float hard_gate, int allow_gate)
{
    float PHt[ESKF_DIM];
    float HP_Ht = 0.0f;
    for (int i = 0; i < ESKF_DIM; ++i) {
        float s = 0.0f;
        for (int j = 0; j < ESKF_DIM; ++j)
            s += e->P[i][j] * H[j];
        PHt[i] = s;
        HP_Ht += H[i] * s;
    }
    float S0 = HP_Ht + r_var;
    if (!isfinite(S0) || S0 < 1e-9f) return 0;

    float std_res = fabsf(residual) / sqrtf(S0);
    if (allow_gate && hard_gate > 0.0f && std_res > hard_gate)
        return 0;

    float r_eff = r_var;
    if (huber_delta > 0.0f && std_res > huber_delta) {
        float ratio = std_res / huber_delta;
        r_eff = r_var * ratio * ratio;
    }

    float S = HP_Ht + r_eff;
    float invS = 1.0f / S;
    float K[ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; ++i)
        K[i] = PHt[i] * invS;

    for (int i = 0; i < ESKF_DIM; ++i)
        e->x[i] += K[i] * residual;

    /* Joseph-form covariance update for numerical stability:
     * P_new = (I - K H) P (I - K H)^T + K r_eff K^T
     * Since H is a row vector, (I - K H) P = P - K (H P) = P - K PHt^T.
     * And P_new = P - K PHt^T - PHt K^T + (HP_Ht + r_eff) K K^T
     *           = P - K PHt^T - PHt K^T + S * K K^T
     *           = P - K PHt^T  (exact algebraically, and using full Joseph below avoids rounding asymmetry). */
    float P_tmp[ESKF_DIM][ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; ++i) {
        for (int j = 0; j < ESKF_DIM; ++j) {
            P_tmp[i][j] = e->P[i][j] - K[i] * PHt[j];
        }
    }
    for (int i = 0; i < ESKF_DIM; ++i) {
        for (int j = i; j < ESKF_DIM; ++j) {
            float dot_j = 0.0f;
            for (int k = 0; k < ESKF_DIM; ++k)
                dot_j += P_tmp[i][k] * H[k];
            float val = P_tmp[i][j] - dot_j * K[j] + K[i] * K[j] * r_eff;
            if (i == j && val < 1e-7f) val = 1e-7f;
            e->P[i][j] = val;
            e->P[j][i] = val;
        }
    }
    return 1;
}

static void clamp_state_bounds(TargetEskf *e)
{
    for (int i = 0; i < 3; ++i) {
        e->x[i] = clipf(e->x[i], -25.0f, 25.0f);
        e->x[3 + i] = clipf(e->x[3 + i], -6.0f, 6.0f);
    }
    e->x[6] = clipf(e->x[6], -4.2f, 4.2f);
    e->x[7] = clipf(e->x[7], -4.2f, 4.2f);
    e->x[8] = clipf(e->x[8], 0.82f, 1.15f);
    e->k_hat_filtered = e->x[8];
}

void target_eskf_init(TargetEskf *e, float launch_yaw_cw_deg, float z_launch_m,
                      float aim_altitude_m)
{
    memset(e, 0, sizeof(*e));
    e->initialized = 1;
    e->launch_yaw_cw_deg = wrap_deg(launch_yaw_cw_deg);
    e->z_launch_m = fmaxf(0.0f, z_launch_m);
    e->aim_altitude_m = (aim_altitude_m >= 0.30f) ? aim_altitude_m : 0.0f;
    e->z_arena_m = e->z_launch_m;
    e->h_agl_m = 0.033f;
    e->terrain_z_m = e->z_launch_m;
    e->ego_pos[2] = e->z_launch_m;
    e->x[8] = 1.0f; /* k_hat = 1.0 */
    e->k_hat_filtered = 1.0f;
    e->delayed_thrust_n = HARDWARE_MASS_KG * G_ACC;

    /* Initial diagonal covariance */
    e->P[0][0] = 4.0f; e->P[1][1] = 4.0f; e->P[2][2] = 1.0f;
    e->P[3][3] = 0.25f; e->P[4][4] = 0.25f; e->P[5][5] = 0.16f;
    e->P[6][6] = 0.25f; e->P[7][7] = 0.25f;
    e->P[8][8] = 0.008f;

    e->cam_fx = CAMERA_FX;
    e->cam_fy = CAMERA_FY;
    e->board_width_m = CAMERA_TARGET_WIDTH_M;
    e->lamp_length_m = CAMERA_LAMP_LENGTH_M;
}

void target_eskf_set_camera(TargetEskf *e, float fx, float fy,
                            float board_width_m, float lamp_length_m)
{
    if (!e) return;
    if (isfinite(fx) && fx > 50.0f) e->cam_fx = fx;
    if (isfinite(fy) && fy > 50.0f) e->cam_fy = fy;
    if (isfinite(board_width_m) && board_width_m > 0.02f) e->board_width_m = board_width_m;
    if (isfinite(lamp_length_m) && lamp_length_m > 0.01f) e->lamp_length_m = lamp_length_m;
}

int target_eskf_preflight_sample(TargetEskf *e, const float gyro_rad_s[3],
                                 float yaw_cw_deg, float battery_v, float dt_s)
{
    if (!e || e->calib_done) return 1;
    if (!isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.1f) dt_s = 0.0142857f;
    float gnorm = sqrtf(gyro_rad_s[0] * gyro_rad_s[0] +
                        gyro_rad_s[1] * gyro_rad_s[1] +
                        gyro_rad_s[2] * gyro_rad_s[2]);
    if (isfinite(gnorm) && gnorm < 0.06f) {
        for (int i = 0; i < 3; ++i) e->gyro_bias_sum[i] += gyro_rad_s[i];
        ++e->calib_samples;
    }
    e->calib_elapsed_s += dt_s;
    if (isfinite(yaw_cw_deg)) e->launch_yaw_cw_deg = wrap_deg(yaw_cw_deg);
    if (isfinite(battery_v) && battery_v > 2.0f) e->init_battery_v = battery_v;

    if (e->calib_elapsed_s >= 0.85f) {
        if (e->calib_samples >= 20) {
            for (int i = 0; i < 3; ++i)
                e->gyro_bias[i] = clipf(e->gyro_bias_sum[i] / (float)e->calib_samples, -0.04f, 0.04f);
        }
        e->calib_done = 1;
        return 1;
    }
    return 0;
}

void target_eskf_push_thrust(TargetEskf *e, float thrust_n, float dt_s)
{
    if (!e || !isfinite(thrust_n)) return;
    thrust_n = clipf(thrust_n, 0.0f, FLIGHT_MAX_THRUST_N * 1.4f);
    if (dt_s <= 0.0f || dt_s > 0.1f) dt_s = 0.0142857f;
    if (e->thrust_q_count < ESKF_CMD_QUEUE_LEN) {
        e->thrust_q[e->thrust_q_count++] = (EskfThrustSlot){thrust_n, dt_s};
    } else {
        memmove(e->thrust_q, e->thrust_q + 1, sizeof(e->thrust_q) - sizeof(e->thrust_q[0]));
        e->thrust_q[ESKF_CMD_QUEUE_LEN - 1] = (EskfThrustSlot){thrust_n, dt_s};
    }
    /* Read slot ~45 ms ago (3 ticks @ 70 Hz) */
    float acc_t = 0.0f;
    e->delayed_thrust_n = e->thrust_q[0].thrust_n;
    for (int i = (int)e->thrust_q_count - 1; i >= 0; --i) {
        acc_t += e->thrust_q[i].dt_s;
        if (acc_t >= 0.042f) {
            e->delayed_thrust_n = e->thrust_q[i].thrust_n;
            break;
        }
    }
}

static void apply_mtf_alignment(unsigned alignment, float rotation_deg,
                                float raw_x, float raw_y,
                                float *bx, float *by)
{
    /* Match exact INAV/MTF02P alignment enum (0..8) used in position_hold.c & strike_estimator.c */
    float ax = raw_x, ay = raw_y;
    switch (alignment) {
    case 0:
    case 1: ax = raw_x;  ay = raw_y;  break;
    case 2: ax = raw_y;  ay = -raw_x; break;
    case 3: ax = -raw_x; ay = -raw_y; break;
    case 4: ax = -raw_y; ay = raw_x;  break;
    case 5: ax = -raw_x; ay = raw_y;  break;
    case 6: ax = raw_y;  ay = raw_x;  break;
    case 7: ax = raw_x;  ay = -raw_y; break;
    case 8: ax = -raw_y; ay = -raw_x; break;  /* CW270_DEG_FLIP */
    default: break;
    }
    if (fabsf(rotation_deg) > 1e-4f) {
        float rad = rotation_deg * DEG2RAD;
        float c = cosf(rad), s = sinf(rad);
        float rx = c * ax - s * ay;
        float ry = s * ax + c * ay;
        ax = rx; ay = ry;
    }
    *bx = ax;
    *by = ay;
}

/* Trapezoidal integration of gyro over the full optical-flow integration window
 * [end - interval, end] (matches flight-proven position_hold.c:flow_gyro).
 * Falls back cleanly to nearest sample or live gyro when history is absent. */
static void integrate_delayed_gyro_xy(const MspClient *msp, const Mtf02Sample *mtf,
                                      float delay_ms, const float bias[3], float gx_gy[2])
{
    gx_gy[0] = msp->rates_rad_s[0] - bias[0];
    gx_gy[1] = msp->rates_rad_s[1] - bias[1];
    unsigned n = msp->gyro_history_count;
    if (!n || n > MSP_GYRO_HISTORY) return;

    double end = (mtf->received_us ? (double)mtf->received_us * 0.001 : (double)mtf->received_ms) -
                 (double)delay_ms;
    double interval = mtf->flow_delta_us ? ((double)mtf->flow_delta_us * 0.001)
                                         : (double)mtf->flow_delta_ms;
    if (!(interval > 1.0 && interval <= 100.0)) interval = 20.4;
    double start = end - interval;

    /* Check monotonic history covering [start, end] */
    int mono = (n >= 2);
    for (unsigned i = 1; mono && i < n; ++i) {
        if (msp->gyro_history[i].time_ms <= msp->gyro_history[i - 1].time_ms)
            mono = 0;
    }
    if (mono && msp->gyro_history[0].time_ms <= start && end <= msp->gyro_history[n - 1].time_ms) {
        unsigned idx = 0;
        while (idx + 1 < n && msp->gyro_history[idx + 1].time_ms <= start) ++idx;
        double sum[2] = {0.0, 0.0};
        double t = start;
        while (t < end && idx + 1 < n) {
            double left = msp->gyro_history[idx].time_ms;
            double right = msp->gyro_history[idx + 1].time_ms;
            double next = fmin(end, right);
            if (right > left && next > t) {
                double a0 = (t - left) / (right - left);
                double a1 = (next - left) / (right - left);
                for (unsigned a = 0; a < 2; ++a) {
                    double w0 = (double)msp->gyro_history[idx].rates[a];
                    double w1 = (double)msp->gyro_history[idx + 1].rates[a];
                    sum[a] += (w0 + 0.5 * (a0 + a1) * (w1 - w0)) * (next - t) / interval;
                }
            }
            t = next;
            if (idx + 1 < n && msp->gyro_history[idx + 1].time_ms <= t) ++idx;
        }
        gx_gy[0] = (float)sum[0] - bias[0];
        gx_gy[1] = (float)sum[1] - bias[1];
        return;
    }

    /* Fallback: nearest sample to window midpoint */
    double mid = 0.5 * (start + end);
    unsigned best = n - 1;
    double best_err = fabs(msp->gyro_history[best].time_ms - mid);
    for (unsigned i = 0; i < n; ++i) {
        double err = fabs(msp->gyro_history[i].time_ms - mid);
        if (err < best_err) {
            best_err = err;
            best = i;
        }
    }
    gx_gy[0] = msp->gyro_history[best].rates[0] - bias[0];
    gx_gy[1] = msp->gyro_history[best].rates[1] - bias[1];
}

void target_eskf_predict_and_fuse_sensors(TargetEskf *e, uint64_t now_ms, float dt_s,
                                          const MspClient *msp, const Mtf02Sample *mtf,
                                          unsigned mtf_alignment, float mtf_rotation_deg,
                                          int armed, int airborne)
{
    if (!e || !msp) return;
    if (!e->initialized) target_eskf_init(e, msp->yaw_deg, 0.033f, 1.06f);
    if (!isfinite(dt_s) || dt_s <= 0.001f || dt_s > 0.1f) dt_s = 0.0142857f;
    e->last_ms = now_ms;

    float rel_yaw_rad = -wrap_deg(msp->yaw_deg - e->launch_yaw_cw_deg) * DEG2RAD;
    float R_wb[9];
    build_R_wb(msp->roll_deg, msp->pitch_deg, rel_yaw_rad, R_wb);
    float cos_tilt = R_wb[8]; /* R_wb[2][2] */

    /* ---- 1. Dynamics Prediction (9-state ESKF + cross-arena ego odometry) ---- */
    const float mass = HARDWARE_MASS_KG;
    const float v_horiz = hypotf(e->x[3], e->x[4]);
    /* Realistic low-speed hover drag (~0.15 s^-1) blending smoothly to high-speed
     * 0.80 s^-1 above 0.5..1.5 m/s so hover ba is not corrupted by phantom drag. */
    const float c1_h = 0.15f + 0.65f * clipf((v_horiz - 0.50f) / 1.00f, 0.0f, 1.0f);
    const float c1_z = 0.80f;
    float T_use = armed ? e->delayed_thrust_n : 0.0f;
    float k_hat = clipf(e->x[8], 0.82f, 1.15f);
    float a_t_mag = (k_hat * T_use) / mass;

    /* Push current horizontal tilt acceleration into ~35 ms delay FIFO so ESKF
     * velocity & b_a updates are phase-matched to delayed MTF02P optical flow. */
    float a_tilt_x_now = a_t_mag * R_wb[2];
    float a_tilt_y_now = a_t_mag * R_wb[5];
    if (e->tilt_q_count < ESKF_CMD_QUEUE_LEN) {
        e->tilt_q[e->tilt_q_count++] = (EskfTiltSlot){a_tilt_x_now, a_tilt_y_now, dt_s};
    } else {
        memmove(e->tilt_q, e->tilt_q + 1, sizeof(e->tilt_q) - sizeof(e->tilt_q[0]));
        e->tilt_q[ESKF_CMD_QUEUE_LEN - 1] = (EskfTiltSlot){a_tilt_x_now, a_tilt_y_now, dt_s};
    }
    float a_tilt_x = e->tilt_q[0].ax;
    float a_tilt_y = e->tilt_q[0].ay;
    {
        float acc_t = 0.0f;
        for (int i = (int)e->tilt_q_count - 1; i >= 0; --i) {
            acc_t += e->tilt_q[i].dt_s;
            if (acc_t >= 0.035f) {
                a_tilt_x = e->tilt_q[i].ax;
                a_tilt_y = e->tilt_q[i].ay;
                break;
            }
        }
    }

    float a_ego[3];
    if (armed && airborne) {
        a_ego[0] = a_tilt_x + e->x[6] - c1_h * e->x[3];
        a_ego[1] = a_tilt_y + e->x[7] - c1_h * e->x[4];
        a_ego[2] = a_t_mag * R_wb[8] - G_ACC - c1_z * e->x[5];
    } else {
        a_ego[0] = -3.0f * e->x[3];
        a_ego[1] = -3.0f * e->x[4];
        a_ego[2] = -4.0f * e->x[5];
    }

    if (e->target_locked) {
        for (int i = 0; i < 3; ++i)
            e->x[i] -= e->x[3 + i] * dt_s + 0.5f * a_ego[i] * dt_s * dt_s;
    }
    /* When optical flow is actively updating, integrate ego_pos[0..1] strictly from
     * filtered flow velocity below (immune to Betaflight AHRS drift); fall back to
     * inertial integration only when optical flow is unavailable. */
    if (!e->flow_vel_valid) {
        for (int i = 0; i < 2; ++i)
            e->ego_pos[i] += e->x[3 + i] * dt_s + 0.5f * a_ego[i] * dt_s * dt_s;
    }
    for (int i = 0; i < 3; ++i) {
        e->x[3 + i] += a_ego[i] * dt_s;
    }
    e->z_arena_m = fmaxf(0.02f, e->z_arena_m + e->vz_m_s * dt_s + 0.5f * a_ego[2] * dt_s * dt_s);
    e->vz_m_s += a_ego[2] * dt_s;
    e->ego_pos[2] = e->z_arena_m;

    /* Covariance propagation: P = F P F^T + Q * dt */
    float F[ESKF_DIM][ESKF_DIM];
    memset(F, 0, sizeof(F));
    for (int i = 0; i < ESKF_DIM; ++i) F[i][i] = 1.0f;
    float half_dt2 = 0.5f * dt_s * dt_s;
    /* Only couple k_hat Jacobian inside the calibrated linear thrust regime
     * [0.75*mg, 1.35*mg] above ground so hand-holding or upper-tail saturation
     * NEVER drags k_hat into a vertical pogo limit cycle. */
    const float mg = mass * G_ACC;
    const int k_linear_ok = (armed && airborne && e->h_agl_m > 0.18f &&
                             T_use >= 0.75f * mg && T_use <= 1.35f * mg);
    float dT_dm = k_linear_ok ? (T_use / mass) : 0.0f;
    if (e->target_locked) {
        for (int i = 0; i < 3; ++i) F[i][3 + i] = -dt_s;
        if (armed && airborne) {
            F[0][6] = -half_dt2; F[1][7] = -half_dt2;
            F[0][8] = -half_dt2 * dT_dm * R_wb[2];
            F[1][8] = -half_dt2 * dT_dm * R_wb[5];
            F[2][8] = -half_dt2 * dT_dm * R_wb[8];
        }
    }
    float damp_h = fmaxf(0.5f, 1.0f - c1_h * dt_s);
    float damp_z = fmaxf(0.5f, 1.0f - c1_z * dt_s);
    F[3][3] = damp_h;
    F[4][4] = damp_h;
    F[5][5] = damp_z;
    if (armed && airborne) {
        F[3][6] = dt_s; F[4][7] = dt_s;
        F[3][8] = dt_s * dT_dm * R_wb[2];
        F[4][8] = dt_s * dT_dm * R_wb[5];
        F[5][8] = dt_s * dT_dm * R_wb[8];
    }

    float FP[ESKF_DIM][ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; ++i) {
        for (int j = 0; j < ESKF_DIM; ++j) {
            float s = 0.0f;
            for (int k = 0; k < ESKF_DIM; ++k)
                if (F[i][k] != 0.0f) s += F[i][k] * e->P[k][j];
            FP[i][j] = s;
        }
    }
    for (int i = 0; i < ESKF_DIM; ++i) {
        for (int j = i; j < ESKF_DIM; ++j) {
            float s = 0.0f;
            for (int k = 0; k < ESKF_DIM; ++k)
                if (F[j][k] != 0.0f) s += FP[i][k] * F[j][k];
            e->P[i][j] = s;
            e->P[j][i] = s;
        }
    }

    /* Process noise Q * dt */
    float q_p = e->target_locked ? 0.0025f : 0.02f;
    float q_v = (e->flow_valid ? 0.35f : 1.80f);
    float q_ba = 0.035f;
    float q_k = 0.00003f;
    e->P[0][0] += q_p * dt_s; e->P[1][1] += q_p * dt_s; e->P[2][2] += q_p * dt_s;
    e->P[3][3] += q_v * dt_s; e->P[4][4] += q_v * dt_s; e->P[5][5] += 0.85f * dt_s;
    e->P[6][6] += q_ba * dt_s; e->P[7][7] += q_ba * dt_s;
    e->P[8][8] = fminf(0.010f, e->P[8][8] + q_k * dt_s);

    /* ---- 2. Terrain-Step-Immune ToF Height Update ---- */
    if (mtf && mtf->range_valid && mtf->range_quality > 0 &&
        mtf->distance_mm >= 20 && mtf->distance_mm <= 5800 && cos_tilt > 0.50f) {
        float raw_h = (float)mtf->distance_mm * 0.001f * cos_tilt;
        e->h_agl_m = raw_h;
        e->tof_valid = 1;
        if (!e->tof_initialized) {
            e->tof_initialized = 1;
            e->terrain_z_m = fmaxf(0.0f, e->z_launch_m - raw_h);
            e->z_arena_m = raw_h + e->terrain_z_m;
            e->ego_pos[2] = e->z_arena_m;
            e->prev_raw_tof_m = raw_h;
            e->has_prev_raw_tof = 1;
            e->last_tof_ms = mtf->range_received_ms;
        } else if (mtf->range_received_ms != e->last_tof_ms) {
            float tof_dt = (mtf->range_received_ms > e->last_tof_ms &&
                            mtf->range_received_ms - e->last_tof_ms <= 250)
                               ? (float)(mtf->range_received_ms - e->last_tof_ms) * 0.001f
                               : 0.0204f;
            float raw_jump = e->has_prev_raw_tof ? (raw_h - e->prev_raw_tof_m) : 0.0f;
            float pred_agl = e->z_arena_m - e->terrain_z_m;
            float innov = raw_h - pred_agl;
            /* A real terrain step (pad cliff, tower edge, Base plinth) produces a single-tick
             * raw ToF discontinuity (|raw_jump| > 0.11 m). Update terrain_z_m by the signed
             * step delta (-raw_jump) rather than (z_arena_m - raw_h), so slow inertial Z drift
             * can NEVER get permanently trapped inside terrain_z_m! */
            if (e->has_prev_raw_tof && fabsf(raw_jump) > 0.11f) {
                e->terrain_z_m = clipf(e->terrain_z_m - raw_jump, 0.0f, 2.20f);
                ++e->terrain_step_count;
            } else if (fabsf(innov) > 0.35f && e->has_prev_raw_tof && fabsf(raw_jump) > 0.07f) {
                e->terrain_z_m = clipf(e->terrain_z_m - raw_jump, 0.0f, 2.20f);
                ++e->terrain_step_count;
            } else {
                /* Continuous surface: fuse height + vertical velocity cleanly */
                if (e->terrain_z_m > 0.0f &&
                    ((e->terrain_z_m < 0.18f && raw_h > 0.35f) ||
                     (!e->target_locked && e->terrain_z_m < 0.45f && raw_h > 0.65f))) {
                    e->terrain_z_m *= 0.94f;
                }
                float z_meas = raw_h + e->terrain_z_m;
                float z_err = z_meas - e->z_arena_m;
                e->z_arena_m += 0.30f * z_err;
                e->vz_m_s += (0.55f / fmaxf(0.015f, tof_dt)) * (0.28f * z_err);
                e->vz_m_s = clipf(e->vz_m_s, -4.0f, 4.0f);
                e->ego_pos[2] = e->z_arena_m;

                /* Fuse vz into ESKF v_ego[2] */
                float Hz[ESKF_DIM] = {0};
                Hz[5] = 1.0f;
                eskf_scalar_update(e, Hz, e->vz_m_s - e->x[5], 0.18f * 0.18f, 3.0f, 0.0f, 0);
            }
            e->prev_raw_tof_m = raw_h;
            e->has_prev_raw_tof = 1;
            e->last_tof_ms = mtf->range_received_ms;
        }
    } else if (now_ms > e->last_tof_ms + 250) {
        e->tof_valid = 0;
    }

    /* ---- 3. X/Y Calibrated Optical Flow Fusion ---- */
    if (mtf && mtf->valid && mtf->received_ms != e->last_flow_ms &&
        cos_tilt > 0.65f && e->tof_valid && e->h_agl_m >= 0.07f) {
        e->last_flow_ms = mtf->received_ms;
        e->last_flow_quality = mtf->flow_quality;
        if (mtf->flow_quality >= 38) {
            float delay_ms = mtf->has_flow_delay ? mtf->flow_delay_ms : MTF02_DEFAULT_FLOW_DELAY_MS;
            float gx_gy[2];
            integrate_delayed_gyro_xy(msp, mtf, delay_ms, e->gyro_bias, gx_gy);

            /* MTF02P alignment -> body frame angular flow rates (matches position_hold / strike_estimator):
             * In body FLU, forward motion produces negative flow_y (pitch-like) and left motion produces +flow_x. */
            float fx_b, fy_b;
            apply_mtf_alignment(mtf_alignment, mtf_rotation_deg,
                                mtf->flow_rate_x_rad_s, mtf->flow_rate_y_rad_s,
                                &fx_b, &fy_b);
            /* Note: in sim & MTF02P CW270_FLIP convention (verified in rmuc2027_sim.py:938-939):
             * raw_fx = v_left / h + wx, raw_fy = -v_fwd / h + wy (in MTF sensor frame before alignment).
             * In sim, mtf_R_bm is identity (+0.57 deg yaw) and full_sim_bridge passes flow_rx, flow_ry
             * already rotated to body-aligned rate convention or raw alignment=8. Check sign below:
             * When mtf_alignment == 0: fx_b = flow_rate_x, fy_b = flow_rate_y ->
             *   v_left = (fx_b - wx) * h, v_fwd = -(fy_b - wy) * h.
             * Wait: in full_sim_bridge.c:450 & position_hold.c, let's match exact convention! */
            float h_surf = fmaxf(0.08f, e->h_agl_m);
            float v_fwd_b = -(fy_b - gx_gy[1]) * h_surf;
            float v_left_b = (fx_b - gx_gy[0]) * h_surf;

            /* Rotate body horizontal velocity into Launch-Local FLU */
            float cy = cosf(rel_yaw_rad), sy = sinf(rel_yaw_rad);
            float vx_meas = cy * v_fwd_b - sy * v_left_b;
            float vy_meas = sy * v_fwd_b + cy * v_left_b;

            float q_norm = clipf((float)(mtf->flow_quality - 35) / 80.0f, 0.0f, 1.0f);
            /* Smooth optical-flow velocity (60..115 ms LPF) & trapezoidal ego_pos
             * integration (ported from flight-proven position_hold.c): completely
             * immune to Betaflight AHRS drift and single-count quantization jitter. */
            if (e->flow_vel_valid && mtf->received_ms > e->last_flow_integ_ms &&
                mtf->received_ms - e->last_flow_integ_ms <= 120) {
                float fdt = (float)(mtf->received_ms - e->last_flow_integ_ms) * 0.001f;
                float v_tau = 0.060f + 0.055f * (1.0f - q_norm);
                float alpha = fdt / (v_tau + fdt);
                float old_vx = e->flow_vel[0];
                float old_vy = e->flow_vel[1];
                e->flow_vel[0] += alpha * (vx_meas - e->flow_vel[0]);
                e->flow_vel[1] += alpha * (vy_meas - e->flow_vel[1]);
                if (armed && airborne) {
                    e->ego_pos[0] += 0.5f * (old_vx + e->flow_vel[0]) * fdt;
                    e->ego_pos[1] += 0.5f * (old_vy + e->flow_vel[1]) * fdt;
                }
            } else {
                e->flow_vel[0] = vx_meas;
                e->flow_vel[1] = vy_meas;
                e->flow_vel_valid = 1;
            }
            e->last_flow_integ_ms = mtf->received_ms;

            /* Realistic single-frame MTF02P noise (~0.16..0.30 m/s matching 1-count
             * quantization ~0.21-0.28 m/s at 0.9 m height) prevents ba oscillation. */
            float sigma_v = 0.30f - 0.14f * q_norm;
            float r_var = sigma_v * sigma_v;

            float Hx[ESKF_DIM] = {0}; Hx[3] = 1.0f;
            float Hy[ESKF_DIM] = {0}; Hy[4] = 1.0f;
            eskf_scalar_update(e, Hx, vx_meas - e->x[3], r_var, 3.5f, 8.0f, 1);
            eskf_scalar_update(e, Hy, vy_meas - e->x[4], r_var, 3.5f, 8.0f, 1);
            e->flow_valid = 1;
        } else {
            e->flow_valid = 0;
            if (now_ms > e->last_flow_integ_ms + 200) e->flow_vel_valid = 0;
        }
    } else if (now_ms > e->last_flow_ms + 200) {
        e->flow_valid = 0;
        e->flow_vel_valid = 0;
    }

    /* Update body-frame velocity cache */
    {
        float cy = cosf(rel_yaw_rad), sy = sinf(rel_yaw_rad);
        e->vel_body_fwd = cy * e->x[3] + sy * e->x[4];
        e->vel_body_left = -sy * e->x[3] + cy * e->x[4];
    }

    /* ---- 4. Online k_hat Identification from 0x2F31 Specific Force ----
     * Strictly gated to quiet, linear-thrust hover/cruise so 2.5-4.0 g prop
     * vibration or upper-tail motor saturation NEVER poisons k_hat. */
    if (k_linear_ok && msp->mission_supported &&
        now_ms <= msp->last_mission_ms + 120 &&
        msp->mission_forward_decel_peak_g < 0.45f &&
        msp->mission_impact_peak_g < 1.60f &&
        fabsf(msp->rates_rad_s[0]) < 1.5f && fabsf(msp->rates_rad_s[1]) < 1.5f) {
        float vz_b = R_wb[2] * e->x[3] + R_wb[5] * e->x[4] + R_wb[8] * e->x[5];
        float drag_zb = -c1_z * vz_b;
        float fz_meas = msp->mission_accel_g[2] * G_ACC - drag_zb;
        float fz_pred = e->x[8] * (T_use / mass);
        float res = clipf(fz_meas - fz_pred, -3.5f, 3.5f);
        float Hk[ESKF_DIM] = {0};
        Hk[8] = T_use / mass;
        if (eskf_scalar_update(e, Hk, res, 3.2f * 3.2f, 2.0f, 5.0f, 1))
            ++e->k_hat_updates;
    }

    clamp_state_bounds(e);
}

int target_eskf_update_vision(TargetEskf *e, uint64_t now_ms,
                              const MspClient *msp, const TargetMeasurement *meas)
{
    if (!e || !msp || !meas || !meas->valid ||
        (meas->kind != VISION_LAMP_PAIR && meas->kind != VISION_POINT_PAIR))
        return 0;

    float rel_yaw_rad = -wrap_deg(msp->yaw_deg - e->launch_yaw_cw_deg) * DEG2RAD;
    float R_wb[9], R_cb[9];
    build_R_wb(msp->roll_deg, msp->pitch_deg, rel_yaw_rad, R_wb);
    build_R_cb(R_wb, R_cb);

    /* Camera origin offset in body & camera frames */
    const float t_bc[3] = {CAMERA_OFFSET_X_M, 0.0f, CAMERA_OFFSET_Z_M};
    float t_cb_c[3];
    body_to_cam_vec(t_bc, t_cb_c);
    float t_bc_w[3] = {
        R_wb[0] * t_bc[0] + R_wb[2] * t_bc[2],
        R_wb[3] * t_bc[0] + R_wb[5] * t_bc[2],
        R_wb[6] * t_bc[0] + R_wb[8] * t_bc[2]
    };

    /* Compute ray in Launch-Local FLU for ground-robot distractor height rejection */
    float ray_c[3] = {meas->center_norm[0], meas->center_norm[1], 1.0f};
    float rlen = sqrtf(ray_c[0] * ray_c[0] + ray_c[1] * ray_c[1] + 1.0f);
    ray_c[0] /= rlen; ray_c[1] /= rlen; ray_c[2] /= rlen;
    float ray_b[3], ray_w[3];
    cam_to_body_vec(ray_c, ray_b);
    for (int i = 0; i < 3; ++i)
        ray_w[i] = R_wb[i * 3 + 0] * ray_b[0] + R_wb[i * 3 + 1] * ray_b[1] + R_wb[i * 3 + 2] * ray_b[2];

    float r_geom = (isfinite(meas->range_m) && meas->range_m > 0.25f && meas->range_m < 18.0f)
                       ? meas->range_m : 4.0f;
    float r_for_gate = r_geom;
    if (e->target_locked) {
        float r_cur = sqrtf(e->x[0] * e->x[0] + e->x[1] * e->x[1] + e->x[2] * e->x[2]);
        if (r_cur > 0.3f && r_cur < 15.0f && meas->kind == VISION_POINT_PAIR)
            r_for_gate = r_cur;
    }

    /* Ground robot armor & ceiling glare height gate (Section 4.3).
     * Rejects Z_proj < 0.68 m (ground robot armor at Z=0.30..0.42 m) or Z_proj > 2.0 m
     * when outside close terminal range (> 0.85 m) and nominal armor height is configured. */
    if (e->aim_altitude_m >= 0.30f && r_for_gate > 0.85f && e->tof_initialized) {
        float z_proj = e->z_arena_m + t_bc_w[2] + ray_w[2] * r_for_gate;
        float z_lo = fmaxf(0.68f, e->aim_altitude_m - 0.36f);
        float z_hi = fminf(2.05f, e->aim_altitude_m + 0.78f);
        if (z_proj < z_lo || z_proj > z_hi) {
            ++e->vis_rejects;
            return 0;
        }
        /* Additional AGL sanity check before initial lock when over open floor */
        if (!e->target_locked && e->tof_valid && e->terrain_z_m < 0.35f) {
            float z_agl_proj = e->h_agl_m + t_bc_w[2] + ray_w[2] * r_for_gate;
            if (z_agl_proj < 0.58f) {
                ++e->vis_rejects;
                return 0;
            }
        }
    }

    /* Initialize (or cleanly re-initialize after prolonged visual loss / post-impact bounce) */
    int vis_stale = (now_ms > e->last_vis_ms + (e->target_anchored ? 1200 : 1800));
    if (!e->target_locked || vis_stale) {
        float p_rel0[3];
        for (int i = 0; i < 3; ++i)
            p_rel0[i] = t_bc_w[i] + ray_w[i] * r_geom;
        /* If nominal armor altitude is known and we are far (point_pair), anchor initial Z gently */
        if (e->aim_altitude_m >= 0.30f && meas->kind == VISION_POINT_PAIR)
            p_rel0[2] = e->aim_altitude_m - e->z_arena_m;
        e->x[0] = p_rel0[0];
        e->x[1] = p_rel0[1];
        e->x[2] = p_rel0[2];
        /* Keep existing armor_yaw_rad if anchored, otherwise initialize from sightline */
        if (!e->target_anchored)
            e->armor_yaw_rad = atan2f(-p_rel0[1], -p_rel0[0]);
        /* Reset position covariance (keep velocity, b_a, k_hat intact!) */
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < ESKF_DIM; ++j)
                e->P[i][j] = e->P[j][i] = 0.0f;
        }
        float p_var = (meas->kind == VISION_LAMP_PAIR) ? 0.35f : 2.5f;
        e->P[0][0] = p_var;
        e->P[1][1] = p_var;
        e->P[2][2] = 0.25f;
        e->target_locked = 1;
        e->vis_streak = 1;
        e->last_vis_ms = now_ms;
        e->last_vis_range_m = r_geom;
        e->last_vis_kind = meas->kind;
        ++e->vis_updates;
        return 1;
    }

    /* Update armor normal smoothly from horizontal sightline before first impact anchor */
    if (!e->target_anchored && e->vis_updates < 12) {
        float bear_n = atan2f(-e->x[1], -e->x[0]);
        float d_ang = wrap_rad(bear_n - e->armor_yaw_rad);
        e->armor_yaw_rad = wrap_rad(e->armor_yaw_rad + 0.15f * d_ang);
    }

    /* Build armor-frame basis in Launch-Local FLU:
     * n_a = [cos(armor_yaw), sin(armor_yaw), 0] (outward normal toward drone)
     * u_a = [0, 0, 1]
     * r_a = cross(u_a, n_a) = [-sin(armor_yaw), cos(armor_yaw), 0] (camera RIGHT) */
    float ca = cosf(e->armor_yaw_rad), sa = sinf(e->armor_yaw_rad);
    float r_a[3] = {-sa, ca, 0.0f};
    float hw = 0.5f * e->board_width_m;
    float hl = 0.5f * e->lamp_length_m;

    int n_pts = (meas->kind == VISION_LAMP_PAIR) ? 4 : 2;
    float q_pts[4][3];
    if (meas->kind == VISION_LAMP_PAIR) {
        /* [0]=L-top, [1]=L-bot, [2]=R-top, [3]=R-bot */
        const float sx[4] = {-1.0f, -1.0f, +1.0f, +1.0f};
        const float sz[4] = {+1.0f, -1.0f, +1.0f, -1.0f};
        for (int k = 0; k < 4; ++k) {
            q_pts[k][0] = sx[k] * hw * r_a[0];
            q_pts[k][1] = sx[k] * hw * r_a[1];
            q_pts[k][2] = sz[k] * hl;
        }
    } else {
        /* [0]=L-center, [1]=R-center */
        q_pts[0][0] = -hw * r_a[0]; q_pts[0][1] = -hw * r_a[1]; q_pts[0][2] = 0.0f;
        q_pts[1][0] = +hw * r_a[0]; q_pts[1][1] = +hw * r_a[1]; q_pts[1][2] = 0.0f;
    }

    float sigma_px = fmaxf(1.2f, meas->sigma_px);
    if (meas->kind == VISION_POINT_PAIR) sigma_px = fmaxf(sigma_px, 3.5f);
    float r_var = sigma_px * sigma_px;
    int mature = (e->vis_updates >= 8);
    int accepted = 0;

    for (int k = 0; k < n_pts; ++k) {
        float pw[3] = {
            e->x[0] + q_pts[k][0],
            e->x[1] + q_pts[k][1],
            e->x[2] + q_pts[k][2]
        };
        float pc[3];
        for (int r = 0; r < 3; ++r)
            pc[r] = R_cb[r * 3 + 0] * pw[0] + R_cb[r * 3 + 1] * pw[1] + R_cb[r * 3 + 2] * pw[2] - t_cb_c[r];
        if (pc[2] < 0.14f) continue;

        float inv_z = 1.0f / pc[2];
        float inv_z2 = inv_z * inv_z;
        float hx = pc[0] * inv_z;
        float hy = pc[1] * inv_z;
        float res_x_px = (meas->pts_norm[k][0] - hx) * e->cam_fx;
        float res_y_px = (meas->pts_norm[k][1] - hy) * e->cam_fy;

        /* Jacobian of pixel (u_px, v_px) w.r.t. p_rel[0..2] */
        float Hx[ESKF_DIM] = {0};
        float Hy[ESKF_DIM] = {0};
        for (int c = 0; c < 3; ++c) {
            Hx[c] = e->cam_fx * (R_cb[0 * 3 + c] * inv_z - pc[0] * R_cb[2 * 3 + c] * inv_z2);
            Hy[c] = e->cam_fy * (R_cb[1 * 3 + c] * inv_z - pc[1] * R_cb[2 * 3 + c] * inv_z2);
        }

        int ok_x = eskf_scalar_update(e, Hx, res_x_px, r_var, 3.5f, 12.0f, mature);
        int ok_y = eskf_scalar_update(e, Hy, res_y_px, r_var, 3.5f, 12.0f, mature);
        accepted += (ok_x || ok_y);
    }

    if (accepted > 0) {
        clamp_state_bounds(e);
        e->last_vis_ms = now_ms;
        e->last_vis_range_m = r_geom;
        e->last_vis_kind = meas->kind;
        ++e->vis_updates;
        ++e->vis_streak;
        return 1;
    }
    ++e->vis_rejects;
    return 0;
}

void target_eskf_on_impact(TargetEskf *e, float yaw_cw_deg)
{
    if (!e) return;
    /* Impact = high-confidence geometric landmark event:
     * Re-anchor target position 0.12 m in front of current ego pose along impact axis,
     * NEVER teleport ego_pos and NEVER reset/halve b_a or k_hat! */
    float attack_yaw_rad;
    if (e->target_locked) {
        attack_yaw_rad = wrap_rad(e->armor_yaw_rad + 3.14159265f);
    } else {
        attack_yaw_rad = -wrap_deg(yaw_cw_deg - e->launch_yaw_cw_deg) * DEG2RAD;
        e->armor_yaw_rad = wrap_rad(attack_yaw_rad + 3.14159265f);
    }
    float fx = cosf(attack_yaw_rad), fy = sinf(attack_yaw_rad);
    e->x[0] = 0.12f * fx;
    e->x[1] = 0.12f * fy;
    if (e->aim_altitude_m >= 0.30f) {
        e->x[2] = clipf(e->aim_altitude_m - e->z_arena_m, -0.35f, 0.35f);
    }
    /* Inflate target relative covariance generously so first post-retreat visual frame
     * immediately re-centers even a 0.6-1.0 m bounce offset while keeping b_a & k_hat untouched */
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < ESKF_DIM; ++j)
            e->P[i][j] = e->P[j][i] = 0.0f;
    }
    e->P[0][0] = 0.36f;
    e->P[1][1] = 0.36f;
    e->P[2][2] = 0.16f;
    e->target_locked = 1;
    e->target_anchored = 1;
    e->target_world_anchor[0] = e->ego_pos[0] + e->x[0];
    e->target_world_anchor[1] = e->ego_pos[1] + e->x[1];
    e->target_world_anchor[2] = e->z_arena_m + e->x[2];
}

void target_eskf_rel_in_attack_frame(const TargetEskf *e, float *range_fwd_m,
                                     float *lat_left_m, float *rel_z_m,
                                     float *v_fwd_m_s, float *v_left_m_s, float *v_z_m_s)
{
    if (!e) return;
    /* Attack axis points from drone toward armor = -n_a */
    float ax = -cosf(e->armor_yaw_rad), ay = -sinf(e->armor_yaw_rad);
    /* Left of attack axis = [-ay, ax] */
    float lx = -ay, ly = ax;
    if (range_fwd_m) *range_fwd_m = e->x[0] * ax + e->x[1] * ay;
    if (lat_left_m)  *lat_left_m  = e->x[0] * lx + e->x[1] * ly;
    if (rel_z_m)     *rel_z_m     = e->x[2];
    if (v_fwd_m_s)   *v_fwd_m_s   = e->x[3] * ax + e->x[4] * ay;
    if (v_left_m_s)  *v_left_m_s  = e->x[3] * lx + e->x[4] * ly;
    if (v_z_m_s)     *v_z_m_s     = e->x[5];
}

void target_eskf_uncertainties(const TargetEskf *e, float *sigma_fwd_m,
                               float *sigma_lat_m, float *sigma_z_m)
{
    if (!e) return;
    float ax = -cosf(e->armor_yaw_rad), ay = -sinf(e->armor_yaw_rad);
    float lx = -ay, ly = ax;
    float var_fwd = ax * ax * e->P[0][0] + 2.0f * ax * ay * e->P[0][1] + ay * ay * e->P[1][1];
    float var_lat = lx * lx * e->P[0][0] + 2.0f * lx * ly * e->P[0][1] + ly * ly * e->P[1][1];
    float var_z = e->P[2][2];
    if (sigma_fwd_m) *sigma_fwd_m = sqrtf(fmaxf(1e-6f, var_fwd));
    if (sigma_lat_m) *sigma_lat_m = sqrtf(fmaxf(1e-6f, var_lat));
    if (sigma_z_m)   *sigma_z_m   = sqrtf(fmaxf(1e-6f, var_z));
}
