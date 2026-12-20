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

/* Decoupled velocity-only scalar damping update used strictly when !flow_valid && !tight_armor.
 * Updates only velocity state x[idx] (idx in {3, 4}) and clears its P[idx][6..7] cross-covariance
 * so zero-flow damping / coarse rotor-drag fallback NEVER pumps forward pitch thrust into
 * unobservable world horizontal accel bias b_a (x[6..7]) (Bug #009). */
static void eskf_vel_only_update(TargetEskf *e, int idx, float residual, float r_var)
{
    if (!e || idx < 3 || idx > 4 || !isfinite(residual) || !isfinite(r_var) || r_var <= 1e-6f)
        return;
    e->P[idx][6] = e->P[6][idx] = 0.0f;
    e->P[idx][7] = e->P[7][idx] = 0.0f;
    float p_vv = e->P[idx][idx];
    if (!isfinite(p_vv) || p_vv <= 1e-7f) return;
    float S = p_vv + r_var;
    float K = p_vv / S;
    e->x[idx] += K * residual;
    float scale = 1.0f - K;
    e->P[idx][idx] = fmaxf(1e-7f, scale * p_vv);
    for (int j = 0; j < ESKF_DIM; ++j) {
        if (j == idx || j == 6 || j == 7) continue;
        e->P[idx][j] *= scale;
        e->P[j][idx] = e->P[idx][j];
    }
}

static void outpost_shift_z_datum(OutpostTracker *ot, float dz)
{
    if (!ot || !ot->enabled || !isfinite(dz) || fabsf(dz) <= 1e-4f) return;
    for (unsigned oi = 0; oi < ot->obs_count; ++oi)
        ot->obs[oi].pos_w[2] += dz;
    for (int k = 0; k < 3; ++k) {
        if (ot->plate_z[k] > 0.10f) ot->plate_z[k] += dz;
        if (ot->plate_z_meas[k] > 0.10f) ot->plate_z_meas[k] += dz;
    }
    if (ot->mean_z_m > 0.10f) ot->mean_z_m += dz;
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
    e->x[9] = wrap_rad(e->x[9]);
    e->armor_yaw_rad = e->x[9];
}

#define ESKF_CAM_MAGIC 0xC4A0E5AFu

void target_eskf_init(TargetEskf *e, float launch_yaw_cw_deg, float z_launch_m,
                      float aim_altitude_m)
{
    int keep_cam = (e->cam_magic == ESKF_CAM_MAGIC &&
                    isfinite(e->cam_fx) && e->cam_fx > 50.0f &&
                    isfinite(e->cam_fy) && e->cam_fy > 50.0f);
    float saved_fx = CAMERA_FX, saved_fy = CAMERA_FY;
    float saved_bw = CAMERA_TARGET_WIDTH_M, saved_ll = CAMERA_LAMP_LENGTH_M;
    if (keep_cam) {
        saved_fx = e->cam_fx;
        saved_fy = e->cam_fy;
        saved_bw = (isfinite(e->board_width_m) && e->board_width_m > 0.02f)
                       ? e->board_width_m : CAMERA_TARGET_WIDTH_M;
        saved_ll = (isfinite(e->lamp_length_m) && e->lamp_length_m > 0.01f)
                       ? e->lamp_length_m : CAMERA_LAMP_LENGTH_M;
    }

    memset(e, 0, sizeof(*e));
    e->initialized = 1;
    e->launch_yaw_cw_deg = wrap_deg(launch_yaw_cw_deg);
    e->z_launch_m = fmaxf(0.0f, z_launch_m);
    e->aim_altitude_m = (aim_altitude_m >= 0.30f) ? aim_altitude_m : 0.0f;
    e->z_arena_m = e->z_launch_m;
    e->h_agl_m = 0.033f;
    e->terrain_z_m = e->z_launch_m;
    e->ego_pos[2] = e->z_launch_m;
    e->target_world_anchor[2] = e->aim_altitude_m;
    e->x[8] = 1.0f; /* k_hat = 1.0 */
    e->k_hat_filtered = 1.0f;
    e->delayed_thrust_n = HARDWARE_MASS_KG * G_ACC;

    /* Initial diagonal covariance */
    e->P[0][0] = 4.0f; e->P[1][1] = 4.0f; e->P[2][2] = 1.0f;
    e->P[3][3] = 0.25f; e->P[4][4] = 0.25f; e->P[5][5] = 0.16f;
    e->P[6][6] = 0.64f; e->P[7][7] = 0.64f;
    e->P[8][8] = 0.008f;
    e->P[9][9] = 0.20f; /* ~25 deg 1-sigma initial armor normal uncertainty */

    e->cam_fx = saved_fx;
    e->cam_fy = saved_fy;
    e->board_width_m = saved_bw;
    e->lamp_length_m = saved_ll;
    if (keep_cam) e->cam_magic = ESKF_CAM_MAGIC;
}

void target_eskf_set_camera(TargetEskf *e, float fx, float fy,
                            float board_width_m, float lamp_length_m)
{
    if (!e) return;
    if (isfinite(fx) && fx > 50.0f) e->cam_fx = fx;
    if (isfinite(fy) && fy > 50.0f) e->cam_fy = fy;
    if (isfinite(board_width_m) && board_width_m > 0.02f) e->board_width_m = board_width_m;
    if (isfinite(lamp_length_m) && lamp_length_m > 0.01f) e->lamp_length_m = lamp_length_m;
    e->cam_magic = ESKF_CAM_MAGIC;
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
 * [end - interval, end] (matches flight-proven position_hold.c:flow_gyro), plus
 * angular-rate excursion span across [start - 15 ms, end + 20 ms] to detect rapid
 * pitch/roll snap reversals where small timing/scale mismatch leaks into flow velocity. */
static void integrate_delayed_gyro_xyz(const MspClient *msp, const Mtf02Sample *mtf,
                                       float delay_ms, const float bias[3],
                                       float g_xyz[3], float *w_span_out)
{
    g_xyz[0] = msp->rates_rad_s[0] - bias[0];
    g_xyz[1] = msp->rates_rad_s[1] - bias[1];
    g_xyz[2] = msp->rates_rad_s[2] - bias[2];
    if (w_span_out) *w_span_out = 0.0f;
    unsigned n = msp->gyro_history_count;
    if (!n || n > MSP_GYRO_HISTORY) return;

    double end = (mtf->received_us ? (double)mtf->received_us * 0.001 : (double)mtf->received_ms) -
                 (double)delay_ms;
    double interval = mtf->flow_delta_us ? ((double)mtf->flow_delta_us * 0.001)
                                         : (double)mtf->flow_delta_ms;
    if (!(interval > 1.0 && interval <= 100.0)) interval = 20.4;
    double start = end - interval;

    if (w_span_out) {
        int have_span = 0;
        float min_w[2] = {0.0f, 0.0f}, max_w[2] = {0.0f, 0.0f};
        for (unsigned i = 0; i < n; ++i) {
            double tm = msp->gyro_history[i].time_ms;
            if (tm >= start - 15.0 && tm <= end + 35.0) {
                float wx_i = msp->gyro_history[i].rates[0];
                float wy_i = msp->gyro_history[i].rates[1];
                if (!have_span) {
                    min_w[0] = max_w[0] = wx_i;
                    min_w[1] = max_w[1] = wy_i;
                    have_span = 1;
                } else {
                    if (wx_i < min_w[0]) min_w[0] = wx_i;
                    if (wx_i > max_w[0]) max_w[0] = wx_i;
                    if (wy_i < min_w[1]) min_w[1] = wy_i;
                    if (wy_i > max_w[1]) max_w[1] = wy_i;
                }
            }
        }
        if (have_span) {
            *w_span_out = hypotf(max_w[0] - min_w[0], max_w[1] - min_w[1]);
        }
    }

    /* Check monotonic history covering [start, end] */
    int mono = (n >= 2);
    for (unsigned i = 1; mono && i < n; ++i) {
        if (msp->gyro_history[i].time_ms <= msp->gyro_history[i - 1].time_ms)
            mono = 0;
    }
    if (mono && msp->gyro_history[0].time_ms <= start && end <= msp->gyro_history[n - 1].time_ms) {
        unsigned idx = 0;
        while (idx + 1 < n && msp->gyro_history[idx + 1].time_ms <= start) ++idx;
        double sum[3] = {0.0, 0.0, 0.0};
        double t = start;
        while (t < end && idx + 1 < n) {
            double left = msp->gyro_history[idx].time_ms;
            double right = msp->gyro_history[idx + 1].time_ms;
            double next = fmin(end, right);
            if (right > left && next > t) {
                double a0 = (t - left) / (right - left);
                double a1 = (next - left) / (right - left);
                for (unsigned a = 0; a < 3; ++a) {
                    double w0 = (double)msp->gyro_history[idx].rates[a];
                    double w1 = (double)msp->gyro_history[idx + 1].rates[a];
                    sum[a] += (w0 + 0.5 * (a0 + a1) * (w1 - w0)) * (next - t) / interval;
                }
            }
            t = next;
            if (idx + 1 < n && msp->gyro_history[idx + 1].time_ms <= t) ++idx;
        }
        for (unsigned a = 0; a < 3; ++a) g_xyz[a] = (float)sum[a] - bias[a];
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
    for (unsigned a = 0; a < 3; ++a) g_xyz[a] = msp->gyro_history[best].rates[a] - bias[a];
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
    e->x[9] = wrap_rad(e->armor_yaw_rad);

    float rel_yaw_rad = -wrap_deg(msp->yaw_deg - e->launch_yaw_cw_deg) * DEG2RAD;
    float R_wb[9];
    build_R_wb(msp->roll_deg, msp->pitch_deg, rel_yaw_rad, R_wb);
    float cos_tilt = R_wb[8]; /* R_wb[2][2] */

    /* Preflight static 0x2F31 accelerometer bias learning (removes IMU mount tilt & bias
     * so weak horizontal rotor-drag velocity and ToF-less vertical accel remain unbiased). */
    if (!airborne && !e->acc_calib_done && msp->mission_supported &&
        now_ms <= msp->last_mission_ms + 120) {
        float gnorm = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                            msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                            msp->rates_rad_s[2] * msp->rates_rad_s[2]);
        if (isfinite(gnorm) && gnorm < 0.08f && cos_tilt > 0.85f) {
            float ex = msp->mission_accel_g[0] - R_wb[6];
            float ey = msp->mission_accel_g[1] - R_wb[7];
            float ez = msp->mission_accel_g[2] - R_wb[8];
            if (isfinite(ex) && isfinite(ey) && isfinite(ez) &&
                fabsf(ex) < 0.35f && fabsf(ey) < 0.35f && fabsf(ez) < 0.35f) {
                e->acc_bias_sum[0] += ex;
                e->acc_bias_sum[1] += ey;
                e->acc_bias_sum[2] += ez;
                ++e->acc_calib_samples;
                if (e->acc_calib_samples >= 10) {
                    float inv_n = 1.0f / (float)e->acc_calib_samples;
                    for (int i = 0; i < 3; ++i)
                        e->acc_bias_g[i] = clipf(e->acc_bias_sum[i] * inv_n, -0.25f, 0.25f);
                }
            }
        }
    } else if (airborne && e->acc_calib_samples >= 10) {
        e->acc_calib_done = 1;
    }

    /* ---- 1. Dynamics Prediction (9-state ESKF + cross-arena ego odometry) ---- */
    const float mass = HARDWARE_MASS_KG;
    const float v_horiz = hypotf(e->x[3], e->x[4]);
    /* Realistic whoop horizontal drag (~0.15..0.25 s^-1, matching autopilot_core.c):
     * avoids phantom 0.80 s^-1 braking during 1.5-1.8 m/s retreats that previously
     * pumped b_a from -0.60 down to -1.45 m/s^2! */
    const float c1_h = 0.15f + 0.10f * clipf((v_horiz - 0.50f) / 1.00f, 0.0f, 1.0f);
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
        /* When ToF is absent/degraded, blend bias-corrected 0x2F31 strapdown vertical
         * specific force into a_ego[2] so takeoff climb and altitude propagation stay
         * unbiased even under initial k_hat or battery sag mismatch! */
        if (!e->tof_valid && msp->mission_supported && now_ms <= msp->last_mission_ms + 120 &&
            cos_tilt > 0.70f && msp->mission_impact_peak_g < 2.20f) {
            float fx_b = (msp->mission_accel_g[0] - e->acc_bias_g[0]) * G_ACC;
            float fy_b = (msp->mission_accel_g[1] - e->acc_bias_g[1]) * G_ACC;
            float fz_b = (msp->mission_accel_g[2] - e->acc_bias_g[2]) * G_ACC;
            float az_imu = clipf(R_wb[6] * fx_b + R_wb[7] * fy_b + R_wb[8] * fz_b - G_ACC,
                                 -6.0f, 8.0f);
            a_ego[2] = 0.80f * az_imu + 0.20f * a_ego[2];
        }
    } else {
        a_ego[0] = -3.0f * e->x[3];
        a_ego[1] = -3.0f * e->x[4];
        a_ego[2] = -4.0f * e->x[5];
    }

    if (e->target_locked) {
        for (int i = 0; i < 3; ++i)
            e->x[i] -= e->x[3 + i] * dt_s + 0.5f * a_ego[i] * dt_s * dt_s;
    }
    /* In Base cross-arena cruise, integrate ego_pos[0..1] from filtered flow velocity
     * below; in Outpost local-precision mode (or when flow_vel is absent), integrate the
     * zero-lag 70 Hz ESKF velocity x[3..4] (which fuses tilt accel + optical flow without
     * 100-200 ms LPF lag or w_span-skipped ticks that previously caused 25 cm range lag!). */
    if (!e->flow_vel_valid || e->outpost.enabled) {
        if (armed && airborne) {
            for (int i = 0; i < 2; ++i)
                e->ego_pos[i] += e->x[3 + i] * dt_s + 0.5f * a_ego[i] * dt_s * dt_s;
        }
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

    /* Process noise Q * dt: keep fast AHRS bias convergence in calm hover/standoff,
     * while attenuating q_ba during fast maneuvers/retreats so drag/lag transients
     * never corrupt b_a. */
    float rp_rate_q = hypotf(msp->rates_rad_s[0], msp->rates_rad_s[1]);
    int calm_ba = (v_horiz < 0.70f && rp_rate_q < 1.50f);
    float q_p = e->target_locked ? 0.0025f : 0.02f;
    float q_v = (e->flow_valid ? 0.35f : 1.80f);
    float q_ba = calm_ba ? 0.055f : 0.008f;
    float q_k = 0.00003f;
    float q_yaw = 0.0003f; /* ~1.0 deg/sqrt(s) calm mag-less yaw drift (impacts inflate P[9][9] separately) */
    e->P[0][0] += q_p * dt_s; e->P[1][1] += q_p * dt_s; e->P[2][2] += q_p * dt_s;
    e->P[3][3] += q_v * dt_s; e->P[4][4] += q_v * dt_s; e->P[5][5] += 0.85f * dt_s;
    e->P[6][6] += q_ba * dt_s; e->P[7][7] += q_ba * dt_s;
    e->P[8][8] = fminf(0.010f, e->P[8][8] + q_k * dt_s);
    e->P[9][9] = fminf(0.35f, e->P[9][9] + q_yaw * dt_s);

    /* ---- 1B. Onboard FC Barometer (DPS310/BMP280) Conditioning & Propwash Gating ----
     * Ground-idle zeroing + online steady-hover propwash/drift bias tracking + throttle-slew
     * gating (blocks +0.5..1.3 m propwash suction spikes on sharp throttle punches and -0.8 m
     * ground-effect offset near the floor while preserving fast terrain-step arbitration). */
    float dT_dt = fabsf(T_use - e->baro_prev_thrust_n) / fmaxf(0.005f, dt_s);
    e->baro_prev_thrust_n = T_use;
    float a_tr = dt_s / (0.25f + dt_s);
    e->baro_thr_rate_lpf += a_tr * (clipf(dT_dt, 0.0f, 30.0f) - e->baro_thr_rate_lpf);

    int baro_fresh = msp->baro_valid && isfinite(msp->baro_alt_m) &&
                     isfinite(msp->baro_vario_m_s) &&
                     now_ms >= msp->last_baro_ms && (now_ms - msp->last_baro_ms) <= 250;
    int baro_calm = 0;
    float z_baro_raw_now = e->z_launch_m;
    if (baro_fresh) {
        if (!airborne) {
            /* Zero on ground only when motors are idle (avoid ground-effect pressure surge). */
            if (!armed || T_use < 0.25f * mg) {
                e->baro_zero_sum_m += msp->baro_alt_m;
                ++e->baro_zero_samples;
                e->baro_zero_m = e->baro_zero_sum_m / (float)e->baro_zero_samples;
                e->baro_zero_valid = 1;
            }
            if (e->baro_zero_valid) {
                e->baro_bias_m = 0.0f;
                e->baro_z_m = e->z_launch_m;
                e->baro_vario_m_s = 0.0f;
                e->baro_valid = 1;
                e->last_baro_ms = msp->last_baro_ms;
            }
        } else {
            if (!e->baro_zero_valid) {
                /* Mid-air launch fallback: anchor baro zero to current z_arena_m. */
                e->baro_zero_m = msp->baro_alt_m - (e->z_arena_m - e->z_launch_m);
                e->baro_zero_valid = 1;
                e->baro_bias_m = 0.0f;
                e->baro_z_m = e->z_arena_m;
                e->baro_bias_locked = 1;
            }
            z_baro_raw_now = e->z_launch_m + (msp->baro_alt_m - e->baro_zero_m);
            baro_calm = (e->h_agl_m > 0.28f || !e->tof_valid) &&
                        (e->baro_thr_rate_lpf < 2.2f) &&
                        (fabsf(msp->baro_vario_m_s) < 2.8f);
            if (msp->last_baro_ms != e->last_baro_ms && fabsf(z_baro_raw_now) < 30.0f) {
                float z_corr = z_baro_raw_now - e->baro_bias_m;
                float dz = z_corr - e->baro_z_m;
                if (!baro_calm) dz = clipf(dz, -0.20f, 0.20f);
                float alpha_b = baro_calm ? 0.45f : 0.12f;
                e->baro_z_m = e->baro_valid ? (e->baro_z_m + alpha_b * dz) : z_corr;
                float v_in = clipf(msp->baro_vario_m_s, -4.0f, 4.0f);
                e->baro_vario_m_s += (baro_calm ? 0.35f : 0.10f) * (v_in - e->baro_vario_m_s);
                e->baro_valid = 1;
                e->last_baro_ms = msp->last_baro_ms;
            }
        }
    } else if (now_ms > e->last_baro_ms + 350) {
        e->baro_valid = 0;
    }

    /* ---- 2. Terrain-Step-Immune ToF Height Update ---- */
    if (mtf && mtf->range_valid && mtf->range_quality > 0 &&
        mtf->distance_mm >= 20 && mtf->distance_mm <= 5800 && cos_tilt > 0.50f) {
        /* Compensate longitudinal MTF02P lever arm (R_wb[6] = -sin(pitch)):
         * sensor world Z offset relative to COM is R_wb[6] * MTF02_OFFSET_X_M. */
        float raw_h = fmaxf(0.02f, (float)mtf->distance_mm * 0.001f * cos_tilt -
                                   R_wb[6] * MTF02_OFFSET_X_M);
        /* Reject single-frame MTF02P short-range specular/prop-glint spikes while airborne
         * and not rapidly descending (instantaneous >55 cm drop into <28 cm from >80 cm AGL
         * in 20 ms is physically impossible; skip 1 frame so a single glitch can NEVER poison
         * terrain_z_m, z_arena_m, or vz_m_s, while real obstacles persist on frame 2!). */
        if (e->tof_initialized && mtf->range_received_ms > e->last_tof_ms &&
            (mtf->range_received_ms - e->last_tof_ms) <= 80ULL &&
            airborne && e->has_prev_raw_tof && e->vz_m_s > -0.60f &&
            raw_h < 0.28f && e->prev_raw_tof_m > 0.80f &&
            (raw_h - e->prev_raw_tof_m) < -0.55f) {
            if (e->tof_glitch_streak == 0U) {
                ++e->tof_glitch_streak;
                e->last_tof_ms = mtf->range_received_ms;
                raw_h = e->prev_raw_tof_m;
            }
        } else {
            e->tof_glitch_streak = 0U;
        }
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
            float exp_tof_delta = e->vz_m_s * tof_dt;
            float slope_err = raw_jump - exp_tof_delta; /* >0: ground sloped down; <0: ground sloped up */
            float pred_agl = e->z_arena_m - e->terrain_z_m;
            float innov = raw_h - pred_agl;
            /* Asymmetric terrain-step / slope classification (prevents runaway upward terrain ratchet!):
             *  - Terrain DESCENT (raw_jump > 0, terrain_z_m -> 0): self-bounded at 0, so fine Base-skirt
             *    thresholds (4 mm / 8 mm) and steep free-flight drop absorption remain safe.
             *  - Terrain ASCENT (raw_jump < 0, terrain_z_m growing): UNBOUNDED positive-feedback risk if
             *    a real post-impact descent outpaces model vz! Therefore ascent MUST satisfy strict
             *    physical guards:
             *      1) Never absorb ascent when already low (raw_h < 0.28 m), or above physical plinth
             *         ceiling (0.72 m off elevated launch pad).
             *      2) Require steep genuine ramp (> 32 mm raw drop & > 35 mm slope_err in ~20 ms),
             *         level free flight (cos_tilt >= 0.90, not already descending, > 1.2 s post-impact),
             *         and bounded episode accumulation (<= 0.65 m, <= 14 consecutive ticks). */
            int off_launch_pad = (e->z_launch_m < 0.20f) ||
                                 (hypotf(e->ego_pos[0], e->ego_pos[1]) > 1.20f);
            float terrain_ascent_cap = off_launch_pad ? 0.72f : fmaxf(e->z_launch_m, 0.72f);
            float slope_raw_thr_down = e->target_anchored ? 0.004f : 0.020f;
            float slope_err_thr_down = e->target_anchored ? 0.008f : 0.025f;
            float max_slope_dz = 1.45f * v_horiz * tof_dt + 0.004f;
            int post_impact_impulse = (e->last_impact_ms != 0 && now_ms >= e->last_impact_ms &&
                                       now_ms <= e->last_impact_ms + 220);
            int post_impact_recovery = (e->last_impact_ms != 0 && now_ms >= e->last_impact_ms &&
                                        now_ms <= e->last_impact_ms + 1200);
            int steep_freeflight_descent = e->target_anchored && !post_impact_impulse &&
                                           slope_err > 0.018f && raw_jump > 0.012f;
            int descent_kinematically_ok = (!e->target_anchored) || steep_freeflight_descent ||
                                           (raw_jump <= max_slope_dz);
            int hard_cliff_down = e->has_prev_raw_tof && (raw_jump > 0.11f ||
                                  (fabsf(innov) > 0.35f && raw_jump > 0.07f));
            int hard_cliff_up = e->has_prev_raw_tof && raw_h >= 0.28f &&
                                e->terrain_z_m < terrain_ascent_cap - 0.02f &&
                                (raw_jump < -0.11f || (fabsf(innov) > 0.35f && raw_jump < -0.07f));
            int slope_ascent_ok = e->has_prev_raw_tof && !post_impact_recovery &&
                                  raw_h >= 0.28f && cos_tilt >= 0.90f && e->vz_m_s > -0.25f &&
                                  e->terrain_z_m < terrain_ascent_cap - 0.02f &&
                                  e->terrain_ascent_streak < 14 &&
                                  e->terrain_ascent_accum_m < 0.65f &&
                                  raw_jump < -0.032f && slope_err < -0.035f;

            /* Barometer terrain-step vs real-descent arbitration (cures Bugs #005/#007):
             * If bias-tracked baro ALSO dropped alongside raw ToF (baro_z - raw_h shows no new
             * elevated terrain under the drone), veto terrain_z_m ascent so real post-impact
             * descents are NEVER misclassified as rising plinths! */
            if (airborne && e->baro_valid && e->baro_bias_locked && baro_calm &&
                (hard_cliff_up || slope_ascent_ok)) {
                float z_baro_inst = baro_fresh ? (z_baro_raw_now - e->baro_bias_m) : e->baro_z_m;
                float z_baro_arb = fminf(e->baro_z_m, z_baro_inst);
                float terr_baro = clipf(z_baro_arb - raw_h, 0.0f, terrain_ascent_cap);
                float terr_baro_gain = terr_baro - e->terrain_z_m;
                if (terr_baro_gain < fmaxf(0.10f, 0.50f * (-raw_jump))) {
                    hard_cliff_up = 0;
                    slope_ascent_ok = 0;
                    ++e->baro_veto_count;
                }
            }

            if (hard_cliff_down) {
                float old_tz = e->terrain_z_m;
                float new_tz = clipf(old_tz - raw_jump, 0.0f, 2.20f);
                float absorbed = old_tz - new_tz;
                float unabsorbed = raw_jump - absorbed;
                e->terrain_z_m = new_tz;
                if (unabsorbed > 0.05f && new_tz <= 0.01f) {
                    /* ToF stepped off an untracked low obstacle (e.g. target plinth/stand
                     * or Outpost highland deck) back over open floor: realign z_arena_m
                     * directly to raw_h WITHOUT injecting a phantom upward vz_m_s spike,
                     * and shift Outpost vertical datum identically to stay datum-continuous! */
                    float old_za = e->z_arena_m;
                    e->z_arena_m = fmaxf(0.02f, raw_h + new_tz);
                    e->ego_pos[2] = e->z_arena_m;
                    outpost_shift_z_datum(&e->outpost, e->z_arena_m - old_za);
                }
                e->terrain_ascent_streak = 0;
                e->terrain_ascent_accum_m = 0.0f;
                ++e->terrain_step_count;
            } else if (hard_cliff_up) {
                float next_tz = clipf(e->terrain_z_m - raw_jump, 0.0f, terrain_ascent_cap);
                e->terrain_ascent_accum_m += fmaxf(0.0f, next_tz - e->terrain_z_m);
                e->terrain_z_m = next_tz;
                ++e->terrain_ascent_streak;
                ++e->terrain_step_count;
            } else if (!e->outpost.enabled && e->has_prev_raw_tof && descent_kinematically_ok && e->terrain_z_m > 0.02f &&
                       raw_jump > slope_raw_thr_down && slope_err > slope_err_thr_down) {
                e->terrain_z_m = clipf(e->terrain_z_m - slope_err, 0.0f, 2.20f);
                e->terrain_ascent_streak = 0;
                e->terrain_ascent_accum_m = 0.0f;
            } else if (slope_ascent_ok) {
                float next_tz = clipf(e->terrain_z_m - slope_err, 0.0f, terrain_ascent_cap);
                e->terrain_ascent_accum_m += fmaxf(0.0f, next_tz - e->terrain_z_m);
                e->terrain_z_m = next_tz;
                ++e->terrain_ascent_streak;
            } else {
                e->terrain_ascent_streak = 0;
                e->terrain_ascent_accum_m = 0.0f;
                /* Continuous surface: fuse height + vertical velocity cleanly.
                 *  1) Low-AGL desync recovery: if airborne off launch pad and dangerously close to
                 *     the floor (raw_h < 0.24 m), NEVER stay deadlocked on a stale elevated
                 *     terrain_z_m — decay it rapidly so the altitude loop climbs away immediately!
                 *  2) Normal flat-floor decay when backed past the 0.72 m Base plinth or unlocked.
                 *  3) Reconcile with 4-pt PnP when over a real raised Base plinth. */
                float r_anchor = e->target_anchored ? hypotf(e->x[0], e->x[1]) : 0.0f;
                if (airborne && off_launch_pad && e->terrain_z_m > 0.0f && raw_h < 0.24f) {
                    float old_tz_dec = e->terrain_z_m;
                    e->terrain_z_m *= 0.70f;
                    if (e->terrain_z_m < 0.01f) e->terrain_z_m = 0.0f;
                    outpost_shift_z_datum(&e->outpost, e->terrain_z_m - old_tz_dec);
                } else if (!e->outpost.enabled && e->terrain_z_m > 0.0f && e->target_anchored &&
                           r_anchor > 0.72f && raw_h > 0.45f && fabsf(raw_jump) < 0.06f) {
                    e->terrain_z_m *= 0.85f;
                    if (e->terrain_z_m < 0.01f) e->terrain_z_m = 0.0f;
                } else if (!e->outpost.enabled && e->terrain_z_m > 0.0f && !e->target_locked &&
                           ((off_launch_pad && fabsf(raw_jump) < 0.06f) ||
                            (e->terrain_z_m < 0.18f && raw_h > 0.35f))) {
                    e->terrain_z_m *= 0.92f;
                    if (e->terrain_z_m < 0.01f) e->terrain_z_m = 0.0f;
                }
                /* Only reconcile terrain_z_m from 4-pt PnP in Base mode when actually over a
                 * raised plinth/skirt (Outpost has 3 stepped heights +-10 cm and sits on a real
                 * elevated highland deck, so single-height Base PnP reconciliation is invalid). */
                if (!e->outpost.enabled && e->aim_altitude_m >= 0.30f && raw_h > 0.25f &&
                    e->target_locked && e->last_vis_kind == VISION_LAMP_PAIR &&
                    e->last_vis_range_m > 0.45f && r_anchor > 0.35f &&
                    e->vis_updates >= 4 && e->vis_streak >= 3 && now_ms <= e->last_vis_ms + 250 &&
                    (e->terrain_z_m > 0.02f || raw_h < e->aim_altitude_m - 0.32f)) {
                    float z_pnp = clipf(e->aim_altitude_m - e->x[2], 0.15f, 3.60f);
                    float terr_pnp = clipf(z_pnp - raw_h, 0.0f, 2.20f);
                    if (fabsf(terr_pnp - e->terrain_z_m) > 0.03f &&
                        fabsf(terr_pnp - e->terrain_z_m) < 0.50f) {
                        e->terrain_z_m += 0.45f * (terr_pnp - e->terrain_z_m);
                    }
                }
                float z_meas = raw_h + e->terrain_z_m;
                float z_err = z_meas - e->z_arena_m;
                float vz_raw = e->has_prev_raw_tof ? (raw_jump / fmaxf(0.015f, tof_dt)) : e->vz_m_s;
                if (e->has_prev_raw_tof && z_err > 0.015f && vz_raw < -0.15f) {
                    /* Position lags below ToF while raw ToF is actively decreasing (descending):
                     * catch z_arena_m up quickly and track actual descent rate instead of pumping
                     * a false positive climb velocity that would cut throttle near the floor! */
                    e->z_arena_m += 0.55f * z_err;
                    e->vz_m_s = 0.70f * e->vz_m_s + 0.30f * clipf(vz_raw, -4.0f, 0.0f);
                } else {
                    e->z_arena_m += 0.30f * z_err;
                    e->vz_m_s += (0.55f / fmaxf(0.015f, tof_dt)) * (0.28f * z_err);
                }
                e->vz_m_s = clipf(e->vz_m_s, -4.0f, 4.0f);
                e->ego_pos[2] = e->z_arena_m;

                /* When vision is absent/stale and ToF is healthy, keep relative target height
                 * x[2] anchored to the known target world altitude (~aim_altitude_m) so slight
                 * vertical velocity bias can NEVER decouple x[2] from z_arena_m and cause slow
                 * runaway climbs! */
                if (e->target_locked && now_ms > e->last_vis_ms + 250) {
                    float z_anc;
                    if (e->outpost.enabled && e->outpost.mean_z_m >= 0.50f) {
                        z_anc = e->outpost.mean_z_m;
                    } else {
                        z_anc = (e->target_world_anchor[2] >= 0.30f)
                                    ? e->target_world_anchor[2]
                                    : e->aim_altitude_m;
                        if (e->aim_altitude_m >= 0.30f && z_anc >= 0.30f)
                            z_anc = clipf(z_anc, e->aim_altitude_m - 0.25f, e->aim_altitude_m + 0.25f);
                    }
                    if (z_anc >= 0.30f) {
                        float rel_z_ref = z_anc - e->z_arena_m;
                        float az_pull = tof_dt / (0.28f + tof_dt);
                        e->x[2] += az_pull * (rel_z_ref - e->x[2]);
                    }
                }

                /* Fuse vz into ESKF v_ego[2] */
                float Hz[ESKF_DIM] = {0};
                Hz[5] = 1.0f;
                eskf_scalar_update(e, Hz, e->vz_m_s - e->x[5], 0.18f * 0.18f, 3.0f, 0.0f, 0);

                /* Online steady-hover propwash + thermal drift baro bias tracking:
                 * Pause when over a raised plinth (terrain_z_m > 0.02) or during sharp throttle
                 * transients so plinth steps & suction spikes never corrupt baro_bias_m. */
                if (airborne && baro_fresh && e->baro_zero_valid && baro_calm &&
                    raw_h > 0.30f && cos_tilt > 0.85f &&
                    e->terrain_z_m <= 0.02f && fabsf(raw_jump) < 0.03f) {
                    float bias_meas = z_baro_raw_now - e->z_arena_m;
                    if (isfinite(bias_meas) && fabsf(bias_meas) < 5.0f) {
                        float tau_b = e->baro_bias_locked ? 3.5f : 0.50f;
                        float ab = tof_dt / (tau_b + tof_dt);
                        e->baro_bias_m += ab * (bias_meas - e->baro_bias_m);
                        e->baro_z_m = z_baro_raw_now - e->baro_bias_m;
                        if (fabsf(bias_meas - e->baro_bias_m) < 0.08f)
                            e->baro_bias_locked = 1;
                    }
                }
            }
            e->prev_raw_tof_m = raw_h;
            e->has_prev_raw_tof = 1;
            e->last_tof_ms = mtf->range_received_ms;
        }
    } else if (now_ms > e->last_tof_ms + 250) {
        e->tof_valid = 0;
    }

    /* ---- 2B. Weak-ToF Fallback Height Maintenance (NEVER freeze h_agl_m at 0.033 m!) ---- */
    if (!e->tof_valid && airborne) {
        int tight_armor = e->target_locked && e->last_vis_kind == VISION_LAMP_PAIR &&
                          e->vis_updates >= 3 && now_ms <= e->last_vis_ms + 300;
        if (tight_armor && e->aim_altitude_m >= 0.30f) {
            /* 4-point armor PnP provides exact +-1.5 cm relative altitude with zero ToF! */
            float z_ref_pnp = (e->outpost.enabled && e->outpost.mean_z_m >= 0.50f)
                                  ? e->outpost.mean_z_m
                                  : e->aim_altitude_m;
            float z_pnp = clipf(z_ref_pnp - e->x[2], 0.05f, 3.60f);
            e->z_arena_m += 0.45f * (z_pnp - e->z_arena_m);
            e->vz_m_s = e->x[5];
        } else if (e->baro_valid && e->baro_zero_valid) {
            /* Barometer backup during ToF dropout / steep tilt: keeps altitude & vz bounded
             * without open-loop inertial runaway (down-weighted during throttle punches). */
            float z_b = clipf(e->baro_z_m, 0.05f, 4.50f);
            float g_z = baro_calm ? 0.14f : 0.04f;
            float g_v = baro_calm ? 0.18f : 0.05f;
            e->z_arena_m += g_z * (z_b - e->z_arena_m);
            e->vz_m_s = (1.0f - g_v) * e->vz_m_s + g_v * e->baro_vario_m_s;
            e->vz_m_s = clipf(e->vz_m_s, -4.0f, 4.0f);
            float Hz[ESKF_DIM] = {0};
            Hz[5] = 1.0f;
            float r_v = baro_calm ? (0.35f * 0.35f) : (0.90f * 0.90f);
            eskf_scalar_update(e, Hz, e->baro_vario_m_s - e->x[5], r_v, 3.0f, 0.0f, 0);
        } else if (e->green_locked && e->green_streak >= 2 &&
                   now_ms <= e->last_green_ms + 500 && e->aim_altitude_m >= 0.30f) {
            /* Base green beacon sits ~10-20 cm above armor (Z_green ~ aim_altitude + 0.15 m).
             * Gently pull z_arena_m toward elevation-consistent band to prevent unbounded
             * open-loop Z drift while autopilot uses pure scale-free r_w_z elevation PD. */
            float z_green_nom = e->aim_altitude_m + 0.15f;
            float d_soft = clipf(5.5f / sqrtf(fmaxf(1.0f, e->green_area_px) / 25.0f), 1.8f, 14.0f);
            float z_grn_est = clipf(z_green_nom - d_soft * e->green_ray_w[2], 0.18f, 3.40f);
            e->z_arena_m += 0.05f * (z_grn_est - e->z_arena_m);
            /* Sync vz gently with ESKF vertical velocity */
            e->vz_m_s = 0.70f * e->vz_m_s + 0.30f * e->x[5];
        } else {
            /* Pure inertial climb/hold without ToF or visual height anchor: damp vz gently
             * so small uncompensated accel bias never runs away into ceiling or floor. */
            e->x[5] *= fmaxf(0.80f, 1.0f - 0.65f * dt_s);
            e->vz_m_s = e->x[5];
        }
        e->ego_pos[2] = e->z_arena_m;
        /* Off elevated launch pad (e.g. Pad 2 at 1.67 m), terrain_z_m cannot stay pinned at
         * launch pad elevation once ToF is absent, otherwise h_agl_m clamps to 0.033 m and
         * freezes hover_az_trim & k_hat learning whenever z_arena_m < z_launch_m! */
        if (e->terrain_z_m > (e->outpost.enabled ? 0.65f : 0.10f) &&
            (e->z_arena_m < e->terrain_z_m - 0.05f ||
             hypotf(e->ego_pos[0], e->ego_pos[1]) > 0.85f)) {
            float old_tz_rst = e->terrain_z_m;
            e->terrain_z_m = 0.0f;
            outpost_shift_z_datum(&e->outpost, -old_tz_rst);
        }
        e->h_agl_m = fmaxf(0.033f, e->z_arena_m - e->terrain_z_m);
    }

    /* ---- 3. Soft X/Y Calibrated Optical Flow Fusion (optional helper, never hard-required) ----
     * Decoupled from hard tof_valid gating: uses ToF AGL when healthy, or soft z_arena_m
     * height fallback with inflated variance during brief ToF dropouts.
     * Blank flow fusion for 150 ms post-impact and during violent roll/pitch rate shocks (>3.5 rad/s)
     * or extreme angular-rate slew (w_span > 2.2 rad/s), and inflate sigma_v with physics-based
     * rotation/slew uncertainty so gyro-derotation mismatch NEVER injects phantom velocity spikes! */
    int impact_flow_blank = (e->last_impact_ms != 0 && now_ms >= e->last_impact_ms &&
                             now_ms <= e->last_impact_ms + 150) ||
                            (fabsf(msp->rates_rad_s[0]) > 3.5f || fabsf(msp->rates_rad_s[1]) > 3.5f);
    if (mtf && mtf->valid && mtf->received_ms != e->last_flow_ms &&
        cos_tilt > 0.65f &&
        ((e->tof_valid && e->h_agl_m >= 0.07f) || (!e->tof_valid && airborne && e->z_arena_m >= 0.18f))) {
        e->last_flow_ms = mtf->received_ms;
        e->last_flow_quality = mtf->flow_quality;
        if (impact_flow_blank) {
            /* Consume stale impact-window packet without corrupting velocity or dropping flow_valid */
            e->last_flow_integ_ms = mtf->received_ms;
        } else if (mtf->flow_quality >= 38) {
            float delay_ms = mtf->has_flow_delay ? mtf->flow_delay_ms : MTF02_DEFAULT_FLOW_DELAY_MS;
            float g_xyz[3];
            float w_span = 0.0f;
            integrate_delayed_gyro_xyz(msp, mtf, delay_ms, e->gyro_bias, g_xyz, &w_span);

            float w_xy_now = hypotf(msp->rates_rad_s[0] - e->gyro_bias[0],
                                    msp->rates_rad_s[1] - e->gyro_bias[1]);
            if (w_span > 1.35f || (w_xy_now > 1.60f && w_span > 0.75f)) {
                /* Rapid angular slew across the flow integration window: small delay/scale
                 * mismatch leaks huge rotational flow (w * h) into translational velocity,
                 * so rely on clean tilt-thrust ESKF dynamics through the ~200 ms pitch step! */
                e->last_flow_integ_ms = mtf->received_ms;
            } else {
                float fx_b, fy_b;
                apply_mtf_alignment(mtf_alignment, mtf_rotation_deg,
                                    mtf->flow_rate_x_rad_s, mtf->flow_rate_y_rad_s,
                                    &fx_b, &fy_b);
                float h_surf = e->tof_valid
                                   ? fmaxf(0.08f, e->h_agl_m)
                                   : clipf(e->z_arena_m - e->terrain_z_m, 0.20f, 3.00f);
                /* Subtract sensor lever-arm lateral velocity (omega x r_mtf)_y = wz * MTF02_OFFSET_X_M */
                float v_fwd_b = -(fy_b - g_xyz[1]) * h_surf;
                float v_left_b = (fx_b - g_xyz[0]) * h_surf - g_xyz[2] * MTF02_OFFSET_X_M;

                /* Rotate body horizontal velocity into Launch-Local FLU */
                float cy = cosf(rel_yaw_rad), sy = sinf(rel_yaw_rad);
                float vx_meas = cy * v_fwd_b - sy * v_left_b;
                float vy_meas = sy * v_fwd_b + cy * v_left_b;

                float q_norm = clipf((float)(mtf->flow_quality - 35) / 80.0f, 0.0f, 1.0f);
                if (e->flow_vel_valid && mtf->received_ms > e->last_flow_integ_ms &&
                    mtf->received_ms - e->last_flow_integ_ms <= 120) {
                    float fdt = (float)(mtf->received_ms - e->last_flow_integ_ms) * 0.001f;
                    float v_tau = 0.060f + 0.055f * (1.0f - q_norm) + 0.10f * w_span;
                    float alpha = fdt / (v_tau + fdt);
                    float old_vx = e->flow_vel[0];
                    float old_vy = e->flow_vel[1];
                    e->flow_vel[0] += alpha * (vx_meas - e->flow_vel[0]);
                    e->flow_vel[1] += alpha * (vy_meas - e->flow_vel[1]);
                    if (armed && airborne && !e->outpost.enabled) {
                        e->ego_pos[0] += 0.5f * (old_vx + e->flow_vel[0]) * fdt;
                        e->ego_pos[1] += 0.5f * (old_vy + e->flow_vel[1]) * fdt;
                    }
                } else {
                    e->flow_vel[0] = vx_meas;
                    e->flow_vel[1] = vy_meas;
                    e->flow_vel_valid = 1;
                }
                e->last_flow_integ_ms = mtf->received_ms;

                /* Softened optical-flow noise with physics-based gyro-derotation uncertainty
                 * (lens scale error ~14% * |w_xy| + timing/window mismatch ~0.55 * w_span) * h_surf. */
                float w_xy_norm = fmaxf(hypotf(g_xyz[0], g_xyz[1]), w_xy_now);
                float sigma_rot = (0.14f * w_xy_norm + 0.55f * w_span) * h_surf;
                float sigma_v = (0.34f - 0.14f * q_norm) + (e->tof_valid ? 0.0f : 0.22f) + sigma_rot;
                float r_var = sigma_v * sigma_v;

                float Hx[ESKF_DIM] = {0}; Hx[3] = 1.0f;
                float Hy[ESKF_DIM] = {0}; Hy[4] = 1.0f;
                eskf_scalar_update(e, Hx, vx_meas - e->x[3], r_var, 3.0f, 6.5f, 1);
                eskf_scalar_update(e, Hy, vy_meas - e->x[4], r_var, 3.0f, 6.5f, 1);
                e->flow_valid = 1;
            }
        } else {
            e->flow_valid = 0;
            if (now_ms > e->last_flow_integ_ms + 200) e->flow_vel_valid = 0;
        }
    } else if (now_ms > e->last_flow_ms + 200) {
        e->flow_valid = 0;
        e->flow_vel_valid = 0;
    }

    /* ---- 3B. Weak Horizontal Rotor-Drag Velocity Cue from 0x2F31 (Zero-Flow Safety Net) ----
     * Quadrotor body horizontal specific force obeys f_h ~ -c_drag * v_h.
     * CRITICAL PHYSICAL MODEL & OBSERVABILITY GUARD:
     *  - World-frame horizontal accel bias b_a (x[6..7]) is dominated by Betaflight AHRS
     *    roll/pitch zero-offset (e.g. ~3 deg -> ~0.55 m/s^2) and CG asymmetry, which produce
     *    ZERO body-frame horizontal specific force in stationary hover (f_body[0..1] == 0).
     *    Coupling H[6..7]=1 into f_w therefore pulls b_a back to 0 at 70 Hz, fighting optical
     *    flow & vision and leaving a permanent ~20 cm lateral standoff offset!
     *  - When flow_valid || tight_armor: optical flow & 4-pt PnP directly observe both v and
     *    b_a cleanly via dynamics propagation — NEVER inject f_w = b_a!
     *  - Only when !flow_valid && !tight_armor: observe velocity directly (H[3..4]=1, H[6..7]=0)
     *    as a zero-flow safety net and gently decay unobservable b_a toward 0. */
    {
        int tight_armor = e->target_locked && e->last_vis_kind == VISION_LAMP_PAIR &&
                          e->vis_updates >= 5 && now_ms <= e->last_vis_ms + 250;
        if (!e->flow_valid && !tight_armor && armed && airborne) {
            float ba_decay = fmaxf(0.85f, 1.0f - 0.60f * dt_s);
            e->x[6] *= ba_decay;
            e->x[7] *= ba_decay;
            /* Hard safety gate (Bug #008):
             *  - NEVER invert raw horizontal accel into velocity on the floor (h_agl < 0.18 m),
             *    where ground contact tilt/spool vibration immediately pumps +-3.9 m/s phantom drift.
             *  - NEVER invert raw horizontal accel when preflight static acc_bias_g calibration
             *    did not run (e.g. airborne_start hand-release), where a small uncalibrated mount
             *    offset pumps +-3.5 m/s phantom velocity into a full-tilt wall crash! */
            int lift_off_clear = (!e->tof_valid) || (e->h_agl_m >= 0.18f);
            if (e->acc_calib_done && lift_off_clear &&
                msp->mission_supported && now_ms <= msp->last_mission_ms + 120 &&
                cos_tilt > 0.85f && msp->mission_impact_peak_g < 1.45f &&
                fabsf(msp->rates_rad_s[0]) < 1.4f && fabsf(msp->rates_rad_s[1]) < 1.4f) {
                float fx_b = (msp->mission_accel_g[0] - e->acc_bias_g[0]) * G_ACC;
                float fy_b = (msp->mission_accel_g[1] - e->acc_bias_g[1]) * G_ACC;
                if (hypotf(fx_b, fy_b) < 2.6f) {
                    float cy = cosf(rel_yaw_rad), sy = sinf(rel_yaw_rad);
                    float f_wx = cy * fx_b - sy * fy_b;
                    float f_wy = sy * fx_b + cy * fy_b;
                    const float c_drag_obs = 0.78f;
                    float vx_drag = clipf(-f_wx / c_drag_obs, -2.2f, 2.2f);
                    float vy_drag = clipf(-f_wy / c_drag_obs, -2.2f, 2.2f);
                    float r_v = 2.2f * 2.2f;
                    eskf_vel_only_update(e, 3, vx_drag - e->x[3], r_v);
                    eskf_vel_only_update(e, 4, vy_drag - e->x[4], r_v);
                }
            } else {
                /* On-ground spool-up or uncalibrated airborne no-flow: gently damp open-loop
                 * velocity toward zero without touching b_a (x[6..7]). */
                float r_damp = lift_off_clear ? (2.8f * 2.8f) : (0.65f * 0.65f);
                eskf_vel_only_update(e, 3, -e->x[3], r_damp);
                eskf_vel_only_update(e, 4, -e->x[4], r_damp);
            }
        }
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
        float fz_meas = (msp->mission_accel_g[2] - e->acc_bias_g[2]) * G_ACC - drag_zb;
        float fz_pred = e->x[8] * (T_use / mass);
        float res = clipf(fz_meas - fz_pred, -3.5f, 3.5f);
        float Hk[ESKF_DIM] = {0};
        Hk[8] = T_use / mass;
        if (eskf_scalar_update(e, Hk, res, 3.2f * 3.2f, 2.0f, 5.0f, 1))
            ++e->k_hat_updates;
    }

    clamp_state_bounds(e);
}

/* Evaluate candidate Outpost plate-0 phase `phi` at `t_obs_s` with exact closed-form
 * weighted axis center (cx, cy) and anisotropic bearing-dominant cost (e_lat^2 + 0.15*e_rad^2). */
static float eval_outpost_phase(const OutpostTracker *ot, const unsigned *act_idx,
                                const float *act_w, const float *act_psi_o,
                                const float *act_sx, const float *act_sy,
                                unsigned n_act, float mw_p, double t_obs_s,
                                float omega, float phi,
                                float *cx_out, float *cy_out,
                                float *lat2_out, float *rad2_out)
{
    float cx_s = 0.0f, cy_s = 0.0f;
    float dx_k[OUTPOST_OBS_CAP], dy_k[OUTPOST_OBS_CAP];
    for (unsigned j = 0; j < n_act; ++j) {
        const OutpostObs *ob = &ot->obs[act_idx[j]];
        float base_ang = phi + omega * (float)(ob->t_s - t_obs_s);
        int bk = 0;
        float bc = -2.0f;
        for (int k = 0; k < 3; ++k) {
            float ang = base_ang + (float)k * OUTPOST_PLATE_STEP_RAD;
            float c = cosf(ang - act_psi_o[j]);
            if (c > bc) { bc = c; bk = k; }
        }
        float ang_b = base_ang + (float)bk * OUTPOST_PLATE_STEP_RAD;
        dx_k[j] = OUTPOST_RADIUS_M * cosf(ang_b);
        dy_k[j] = OUTPOST_RADIUS_M * sinf(ang_b);
        cx_s += act_w[j] * (ob->pos_w[0] - dx_k[j]);
        cy_s += act_w[j] * (ob->pos_w[1] - dy_k[j]);
    }
    float cx = cx_s / mw_p;
    float cy = cy_s / mw_p;
    float lat2 = 0.0f, rad2 = 0.0f;
    for (unsigned j = 0; j < n_act; ++j) {
        const OutpostObs *ob = &ot->obs[act_idx[j]];
        float ex = ob->pos_w[0] - cx - dx_k[j];
        float ey = ob->pos_w[1] - cy - dy_k[j];
        float er = ex * act_sx[j] + ey * act_sy[j];
        float el = -ex * act_sy[j] + ey * act_sx[j];
        lat2 += act_w[j] * (el * el);
        rad2 += act_w[j] * (er * er);
    }
    *cx_out = cx;
    *cy_out = cy;
    *lat2_out = lat2 / mw_p;
    *rad2_out = rad2 / mw_p;
    return (lat2 + 0.15f * rad2) / mw_p;
}

int target_eskf_update_vision(TargetEskf *e, uint64_t now_ms,
                              const MspClient *msp, const TargetMeasurement *meas)
{
    if (!e || !msp || !meas) return 0;

    float rel_yaw_rad = -wrap_deg(msp->yaw_deg - e->launch_yaw_cw_deg) * DEG2RAD;
    float R_wb[9], R_cb[9];
    build_R_wb(msp->roll_deg, msp->pitch_deg, rel_yaw_rad, R_wb);
    build_R_cb(R_wb, R_cb);

    /* Update Base / Outpost green guide beacon bearing & filtered optical rates (works 20+ m away!) */
    int green_this_frame = 0;
    float green_ray_w_now[3] = {1.0f, 0.0f, 0.0f};
    if (meas->green_valid && isfinite(meas->green_norm[0]) && isfinite(meas->green_norm[1])) {
        float gc[3] = {meas->green_norm[0], meas->green_norm[1], 1.0f};
        float glen = sqrtf(gc[0] * gc[0] + gc[1] * gc[1] + 1.0f);
        gc[0] /= glen; gc[1] /= glen; gc[2] /= glen;
        float gb[3];
        cam_to_body_vec(gc, gb);
        for (int i = 0; i < 3; ++i)
            green_ray_w_now[i] = R_wb[i * 3 + 0] * gb[0] + R_wb[i * 3 + 1] * gb[1] + R_wb[i * 3 + 2] * gb[2];
        green_this_frame = 1;
        /* Only latch enemy-Base green homing when in forward hemisphere (or already anchored).
         * Apply 3D world-ray spatial continuity gating so competing background green lamps
         * cannot cause +-10..45 deg single-frame ping-pong jumps in green_yaw_rad / PN rate! */
        if (green_ray_w_now[0] > 0.20f || e->target_anchored) {
            int recent_lock = (e->green_locked && e->green_streak >= 2 &&
                               now_ms > e->last_green_ms && now_ms <= e->last_green_ms + 380);
            float dt_g = (e->green_locked && now_ms > e->last_green_ms)
                             ? (float)(now_ms - e->last_green_ms) * 0.001f
                             : 0.0142857f;
            int accept_green = 1;
            int switched_cluster = 0;
            if (recent_lock) {
                float cos_g = clipf(green_ray_w_now[0] * e->green_ray_w[0] +
                                    green_ray_w_now[1] * e->green_ray_w[1] +
                                    green_ray_w_now[2] * e->green_ray_w[2], -1.0f, 1.0f);
                float max_ang = 0.14f + 0.50f * fminf(dt_g, 0.35f); /* ~8 deg @ 70 Hz */
                if (cos_g < cosf(max_ang)) {
                    /* Outlier / competing green source: require >= 18 consistent frames (~250 ms)
                     * to switch while current lock is active so intermittent competing room lights
                     * or wall reflections cannot hijack the forward green beacon (Bug #009). */
                    if (e->green_cand_streak > 0 && now_ms <= e->green_cand_ms + 250) {
                        float cos_c = clipf(green_ray_w_now[0] * e->green_cand_ray_w[0] +
                                            green_ray_w_now[1] * e->green_cand_ray_w[1] +
                                            green_ray_w_now[2] * e->green_cand_ray_w[2], -1.0f, 1.0f);
                        if (cos_c >= 0.990f) {
                            ++e->green_cand_streak;
                            float clen = 0.0f;
                            for (int i = 0; i < 3; ++i) {
                                e->green_cand_ray_w[i] = 0.70f * e->green_cand_ray_w[i] + 0.30f * green_ray_w_now[i];
                                clen += e->green_cand_ray_w[i] * e->green_cand_ray_w[i];
                            }
                            if (clen > 1e-6f) {
                                float inv = 1.0f / sqrtf(clen);
                                for (int i = 0; i < 3; ++i) e->green_cand_ray_w[i] *= inv;
                            }
                        } else {
                            e->green_cand_streak = 1;
                            memcpy(e->green_cand_ray_w, green_ray_w_now, sizeof(green_ray_w_now));
                        }
                    } else {
                        e->green_cand_streak = 1;
                        memcpy(e->green_cand_ray_w, green_ray_w_now, sizeof(green_ray_w_now));
                    }
                    e->green_cand_ms = now_ms;
                    if (e->green_cand_streak >= 18) {
                        switched_cluster = 1;
                        e->green_cand_streak = 0;
                    } else {
                        accept_green = 0;
                        green_this_frame = 0;
                    }
                } else {
                    e->green_cand_streak = 0;
                }
            } else {
                e->green_cand_streak = 0;
            }

            if (accept_green) {
                if (e->green_locked && !switched_cluster &&
                    now_ms > e->last_green_ms && now_ms <= e->last_green_ms + 500) {
                    float prev_yaw = e->green_yaw_rad;
                    float prev_rz = e->green_ray_w[2];
                    float a_ray = (dt_g >= 0.005f && dt_g <= 0.25f) ? (dt_g / (0.045f + dt_g)) : 1.0f;
                    float rlen2 = 0.0f;
                    for (int i = 0; i < 3; ++i) {
                        e->green_ray_w[i] += a_ray * (green_ray_w_now[i] - e->green_ray_w[i]);
                        rlen2 += e->green_ray_w[i] * e->green_ray_w[i];
                    }
                    if (rlen2 > 1e-6f) {
                        float inv = 1.0f / sqrtf(rlen2);
                        for (int i = 0; i < 3; ++i) e->green_ray_w[i] *= inv;
                    }
                    float filt_yaw = atan2f(e->green_ray_w[1], e->green_ray_w[0]);
                    float filt_elev = asinf(clipf(e->green_ray_w[2], -0.99f, 0.99f));
                    if (dt_g >= 0.008f && dt_g <= 0.25f) {
                        float raw_dyaw = clipf(wrap_rad(filt_yaw - prev_yaw) / dt_g, -2.0f, 2.0f);
                        float raw_drz = clipf((e->green_ray_w[2] - prev_rz) / dt_g, -2.0f, 2.0f);
                        float alpha = dt_g / (0.14f + dt_g);
                        e->green_yaw_rate_rad_s += alpha * (raw_dyaw - e->green_yaw_rate_rad_s);
                        e->green_elev_rate += alpha * (raw_drz - e->green_elev_rate);
                    }
                    float a_area = (dt_g >= 0.005f && dt_g <= 0.25f) ? (dt_g / (0.12f + dt_g)) : 1.0f;
                    e->green_area_px += a_area * (meas->green_area_px - e->green_area_px);
                    e->green_yaw_rad = filt_yaw;
                    e->green_elev_rad = filt_elev;
                    ++e->green_streak;
                } else {
                    e->green_streak = switched_cluster ? 2 : 1;
                    e->green_yaw_rate_rad_s = 0.0f;
                    e->green_elev_rate = 0.0f;
                    memcpy(e->green_ray_w, green_ray_w_now, sizeof(green_ray_w_now));
                    e->green_yaw_rad = atan2f(green_ray_w_now[1], green_ray_w_now[0]);
                    e->green_elev_rad = asinf(clipf(green_ray_w_now[2], -0.99f, 0.99f));
                    e->green_area_px = meas->green_area_px;
                }
                e->green_locked = 1;
                e->green_ever_seen = 1;
                e->last_green_ms = now_ms;
            }
        }
    }

    if (!meas->valid ||
        (meas->kind != VISION_LAMP_PAIR && meas->kind != VISION_POINT_PAIR))
        return 0;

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

    /* In Outpost mode, reject distant background Base armor (> 5.8 m, or > 1.25 m off recently
     * locked axis) so inter-plate blind gaps NEVER pull the drone toward the far Base!
     * Expire stale axis_valid after 3.0 s without observations so post-impact reacquisition
     * never deadlocks against a drifted pre-bounce axis estimate. */
    if (e->outpost.enabled) {
        if (e->outpost.axis_valid && now_ms > e->outpost.last_obs_ms + 3000ULL) {
            e->outpost.axis_valid = 0;
            e->outpost.locked = 0;
            e->outpost.has_prior_lock = 0;
            e->outpost.obs_count = 0;
            e->outpost.obs_head = 0;
        }
        int recent_axis = e->outpost.axis_valid && (now_ms <= e->outpost.last_obs_ms + 2500ULL);
        float max_op_r = recent_axis ? 4.6f : 5.8f;
        if (r_geom > max_op_r) {
            ++e->vis_rejects;
            return 0;
        }
        if (recent_axis) {
            float cand_x = e->ego_pos[0] + t_bc_w[0] + r_geom * ray_w[0];
            float cand_y = e->ego_pos[1] + t_bc_w[1] + r_geom * ray_w[1];
            if (hypotf(cand_x - e->outpost.axis_xy[0], cand_y - e->outpost.axis_xy[1]) > 1.25f) {
                ++e->vis_rejects;
                return 0;
            }
        }
    }

    /* ToF-Free Primary Distractor Gate via Base Green Guide Beacon (Base mode only;
     * Outpost mode uses its own axis/range/height gates so 3 stepped plates +-10 cm
     * below the Outpost top green light are never spuriously rejected!). */
    if (!e->outpost.enabled && green_this_frame && r_geom > 1.05f) {
        float cos_ag = clipf(ray_w[0] * green_ray_w_now[0] +
                             ray_w[1] * green_ray_w_now[1] +
                             ray_w[2] * green_ray_w_now[2], -1.0f, 1.0f);
        float sin_ag = sqrtf(fmaxf(0.0f, 1.0f - cos_ag * cos_ag));
        float r_check = fminf(r_geom, r_for_gate);
        float d_perp_m = r_check * sin_ag;
        if (d_perp_m > 1.45f && sin_ag > 0.19f) {
            ++e->vis_rejects;
            return 0;
        }
        if (r_check >= 1.40f) {
            float dz_est = r_check * (green_ray_w_now[2] - ray_w[2]);
            float par_margin = 1.05f * fabsf(green_ray_w_now[2]);
            if (dz_est > 0.38f + par_margin || dz_est < -0.22f - par_margin) {
                ++e->vis_rejects;
                return 0;
            }
        }
    } else if (!e->outpost.enabled && !green_this_frame && !e->target_locked && e->green_locked &&
               e->green_streak >= 2 && now_ms <= e->last_green_ms + 1200 && r_geom > 1.50f) {
        float cos_ag = clipf(ray_w[0] * e->green_ray_w[0] +
                             ray_w[1] * e->green_ray_w[1] +
                             ray_w[2] * e->green_ray_w[2], -1.0f, 1.0f);
        float sin_ag = sqrtf(fmaxf(0.0f, 1.0f - cos_ag * cos_ag));
        float d_perp_m = r_geom * sin_ag;
        if (d_perp_m > 1.85f && sin_ag > 0.42f) {
            ++e->vis_rejects;
            return 0;
        }
        if (now_ms <= e->last_green_ms + 800 && r_geom >= 1.80f) {
            float dz_est = r_geom * (e->green_ray_w[2] - ray_w[2]);
            float par_margin = 1.10f * fabsf(e->green_ray_w[2]);
            if (dz_est > 0.46f + par_margin || dz_est < -0.28f - par_margin) {
                ++e->vis_rejects;
                return 0;
            }
        }
    }

    /* Ground robot armor & ceiling glare height gate (works with ToF OR green-anchored Z!).
     * Rejects Z_proj < 0.64..0.68 m (ground robot armor at Z=0.30..0.42 m) or Z_proj > 2.05 m
     * when outside close terminal range (> 0.85 m) and nominal armor height is configured. */
    if (e->aim_altitude_m >= 0.30f && r_for_gate > 0.85f && (e->tof_initialized || e->green_ever_seen)) {
        float z_proj = e->z_arena_m + t_bc_w[2] + ray_w[2] * r_for_gate;
        float z_ref_gate = (e->outpost.enabled && e->outpost.mean_z_m >= 0.50f)
                               ? e->outpost.mean_z_m
                               : e->aim_altitude_m;
        float z_lo_margin = e->outpost.enabled ? 0.52f : 0.36f;
        float z_lo = e->tof_initialized ? fmaxf(0.64f, z_ref_gate - z_lo_margin)
                                        : fmaxf(0.58f, z_ref_gate - (z_lo_margin + 0.08f));
        float z_hi = e->tof_initialized ? fminf(2.10f, z_ref_gate + 0.78f)
                                        : fminf(2.25f, z_ref_gate + 0.92f);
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

    /* Rotating Outpost 3-plate circular phase & axis observer */
    if (e->outpost.enabled && meas->kind == VISION_LAMP_PAIR && r_geom >= 0.35f && r_geom <= 4.6f) {
        OutpostTracker *ot = &e->outpost;
        /* Use true exposure timestamp when available (real hardware capture_age_ms ~30-50 ms);
         * otherwise subtract nominal 28 ms V2 SC3336 pipeline latency for zero-lag phase lock. */
        double t_obs_s;
        if (isfinite(meas->t_exp_ms) && meas->t_exp_ms > 0.0 &&
            (double)now_ms - meas->t_exp_ms >= 5.0 && (double)now_ms - meas->t_exp_ms <= 120.0) {
            t_obs_s = meas->t_exp_ms * 0.001;
        } else {
            t_obs_s = (now_ms > 28ULL) ? ((double)(now_ms - 28ULL) * 0.001) : 0.0;
        }
        float dv_l = meas->pts_norm[1][1] - meas->pts_norm[0][1];
        float dv_r = meas->pts_norm[3][1] - meas->pts_norm[2][1];
        float dv_avg = 0.5f * (dv_l + dv_r);
        float du_avg = 0.5f * ((meas->pts_norm[2][0] + meas->pts_norm[3][0]) -
                               (meas->pts_norm[0][0] + meas->pts_norm[1][0]));
        float cos_ob = (dv_avg > 1e-4f) ? clipf(du_avg / (dv_avg * 2.20f), 0.35f, 1.0f) : 0.6f;
        float w_q = 0.35f + 0.65f * cos_ob * cos_ob;

        /* Back-project ego_pos to exact camera exposure timestamp t_obs_s so moving
         * approach / retreat / commit observations have zero pipeline-latency smear! */
        float dt_cam_exp = clipf((float)((double)now_ms * 0.001 - t_obs_s), 0.0f, 0.08f);
        float ego_exp_x = e->ego_pos[0] - e->x[3] * dt_cam_exp;
        float ego_exp_y = e->ego_pos[1] - e->x[4] * dt_cam_exp;
        float ego_exp_z = e->z_arena_m - e->x[5] * dt_cam_exp;
        float p_arm[3] = {
            ego_exp_x + t_bc_w[0] + r_geom * ray_w[0],
            ego_exp_y + t_bc_w[1] + r_geom * ray_w[1],
            ego_exp_z + t_bc_w[2] + r_geom * ray_w[2]
        };

        /* Direction & rotation-vs-stationary vote from consecutive same-plate sweeps (runs every frame) */
        if (ot->has_last_vote) {
            double dt_obs = t_obs_s - ot->last_vote_t_s;
            if (dt_obs >= 0.008 && dt_obs <= 0.16) {
                float dx = p_arm[0] - ot->last_vote_pos[0];
                float dy = p_arm[1] - ot->last_vote_pos[1];
                float dz = p_arm[2] - ot->last_vote_pos[2];
                if (hypotf(dx, dy) < 0.16f && fabsf(dz) < 0.065f) {
                    float sx = p_arm[0] - e->ego_pos[0];
                    float sy = p_arm[1] - e->ego_pos[1];
                    float sn = hypotf(sx, sy);
                    if (sn > 0.25f) {
                        /* Left unit vector relative to sightline from drone -> outpost */
                        float lx = -sy / sn;
                        float ly = sx / sn;
                        float d_lat = dx * lx + dy * ly;
                        if (ot->vote_dt_s > 2.2f) {
                            ot->vote_ccw_score *= 0.85f;
                            ot->vote_abs_lat_m *= 0.85f;
                            ot->vote_dt_s *= 0.85f;
                        }
                        /* Sweeping left->right (d_lat < 0) => CCW (omega > 0) */
                        ot->vote_ccw_score += -d_lat;
                        ot->vote_abs_lat_m += fabsf(d_lat);
                        ot->vote_dt_s += (float)dt_obs;
                        if (ot->vote_dt_s >= 0.09f) {
                            float v_lat_avg = ot->vote_ccw_score / ot->vote_dt_s;
                            if (fabsf(v_lat_avg) >= 0.22f) {
                                ot->omega_sign = (v_lat_avg > 0.0f) ? 1 : -1;
                                ot->omega_rad_s = (float)ot->omega_sign * OUTPOST_OMEGA_MAG_RAD_S;
                                ot->stationary = 0;
                            } else if (ot->vote_dt_s >= 0.40f && fabsf(v_lat_avg) < 0.10f &&
                                       (ot->vote_abs_lat_m / ot->vote_dt_s) < 0.14f) {
                                ot->omega_sign = 0;
                                ot->omega_rad_s = 0.0f;
                                ot->stationary = 1;
                            }
                        }
                    }
                }
            }
        }
        ot->last_vote_t_s = t_obs_s;
        ot->last_vote_pos[0] = p_arm[0];
        ot->last_vote_pos[1] = p_arm[1];
        ot->last_vote_pos[2] = p_arm[2];
        ot->has_last_vote = 1;

        /* Push observation into ring buffer at <= ~45 Hz (22 ms spacing) so 128 slots span
         * >= 2.8 s (> 1 full 2.5 s revolution across all 3 plates) with crisp timing resolution. */
        int should_push = (ot->obs_count == 0) || (t_obs_s - ot->last_push_s >= 0.022) ||
                          (t_obs_s < ot->last_push_s);
        if (should_push) {
            if (ot->obs_count == 0) ot->first_obs_s = t_obs_s;
            ot->obs[ot->obs_head].t_s = t_obs_s;
            ot->obs[ot->obs_head].pos_w[0] = p_arm[0];
            ot->obs[ot->obs_head].pos_w[1] = p_arm[1];
            ot->obs[ot->obs_head].pos_w[2] = p_arm[2];
            ot->obs[ot->obs_head].ego_xy[0] = ego_exp_x;
            ot->obs[ot->obs_head].ego_xy[1] = ego_exp_y;
            ot->obs[ot->obs_head].weight = w_q;
            ot->obs[ot->obs_head].r_geom_m = r_geom;
            ot->obs[ot->obs_head].cos_ob = cos_ob;
            ot->obs_head = (ot->obs_head + 1U) % OUTPOST_OBS_CAP;
            if (ot->obs_count < OUTPOST_OBS_CAP) ++ot->obs_count;
            ot->last_push_s = t_obs_s;
        }
        ot->last_obs_ms = now_ms;

        /* Collect recent observations (<= 2.75 s = >1 full revolution).
         * Weight by inverse range squared, time decay, AND ego-position proximity
         * exp(-d_ego / 0.42 m) so approach / standoff frames smoothly hand off to crisp
         * close-range frames, canceling mtf_scale odometry drift without waiting idly! */
        unsigned act_idx[OUTPOST_OBS_CAP];
        float act_w[OUTPOST_OBS_CAP];
        float act_psi_o[OUTPOST_OBS_CAP];
        float act_sx[OUTPOST_OBS_CAP], act_sy[OUTPOST_OBS_CAP];
        unsigned n_act = 0;
        unsigned n_near = 0;
        double t_oldest = t_obs_s;
        float mx_p = 0.0f, my_p = 0.0f, mz_p = 0.0f, mw_p = 0.0f;
        float me_x = 0.0f, me_y = 0.0f;
        for (unsigned i = 0; i < ot->obs_count; ++i) {
            double age = t_obs_s - ot->obs[i].t_s;
            if (age < -0.05 || age > 2.75) continue;
            float r_ob = hypotf(ot->obs[i].pos_w[0] - ot->obs[i].ego_xy[0],
                                ot->obs[i].pos_w[1] - ot->obs[i].ego_xy[1]);
            float d_ego = hypotf(e->ego_pos[0] - ot->obs[i].ego_xy[0],
                                 e->ego_pos[1] - ot->obs[i].ego_xy[1]);
            float r_inv = 1.25f / fmaxf(0.65f, r_ob);
            float w_ego = expf(-d_ego / 0.42f);
            float w = ot->obs[i].weight * (r_inv * r_inv) * expf(-(float)fmax(0.0, age) / 1.75f) * w_ego;
            act_idx[n_act] = i;
            act_w[n_act] = w;
            ++n_act;
            if (ot->obs[i].t_s < t_oldest) t_oldest = ot->obs[i].t_s;
            if (ot->obs[i].r_geom_m <= 2.40f && d_ego <= 0.70f) {
                ++n_near;
            }
            mx_p += w * ot->obs[i].pos_w[0];
            my_p += w * ot->obs[i].pos_w[1];
            mz_p += w * ot->obs[i].pos_w[2];
            me_x += w * ot->obs[i].ego_xy[0];
            me_y += w * ot->obs[i].ego_xy[1];
            mw_p += w;
        }
        if (n_act > 0 && mw_p > 1e-5f) {
            mx_p /= mw_p; my_p /= mw_p; mz_p /= mw_p;
            me_x /= mw_p; me_y /= mw_p;
            if (!ot->layout_complete) ot->mean_z_m = mz_p;
            float rough_ax = ot->axis_valid ? ot->axis_xy[0] : mx_p;
            float rough_ay = ot->axis_valid ? ot->axis_xy[1] : my_p;
            if (!ot->axis_valid) {
                float dx_s = mx_p - me_x, dy_s = my_p - me_y;
                float dn_s = hypotf(dx_s, dy_s);
                if (dn_s > 0.25f) {
                    rough_ax = mx_p + OUTPOST_RADIUS_M * (dx_s / dn_s);
                    rough_ay = my_p + OUTPOST_RADIUS_M * (dy_s / dn_s);
                }
                ot->axis_xy[0] = rough_ax;
                ot->axis_xy[1] = rough_ay;
                ot->axis_valid = 1;
            }

            /* Two-mode 1D phase + closed-form axis solver:
             *  - Fast post-impact local re-anchor (n_act >= 3, prior lock known): +-22 deg local
             *    search around predicted phase absorbs mag-less yaw shock and re-locks axis_xy
             *    in ~60-80 ms during retreat while preserving plate IDs & stepped Z layout!
             *  - Global 1D phase search (n_act >= 6): 36-step sweep across [0, 2*pi/3) + 2-stage
             *    fine refinement down to ~0.1 deg using bearing-dominant weighting. */
            double obs_span = t_obs_s - t_oldest;
            int fast_reanchor = (ot->has_prior_lock && ot->t_ref_s > 0.0 && n_act >= 4U &&
                                 (n_act < 7U || obs_span < 0.22));
            if (ot->omega_sign != 0 && !ot->stationary && (n_act >= 6U || fast_reanchor)) {
                for (unsigned j = 0; j < n_act; ++j) {
                    const OutpostObs *ob = &ot->obs[act_idx[j]];
                    float dxs = rough_ax - ob->ego_xy[0];
                    float dys = rough_ay - ob->ego_xy[1];
                    float dns = fmaxf(0.25f, hypotf(dxs, dys));
                    act_sx[j] = dxs / dns;
                    act_sy[j] = dys / dns;
                    act_psi_o[j] = atan2f(-act_sy[j], -act_sx[j]);
                }
                float omega = ot->omega_rad_s;
                float best_phi = 0.0f;
                float best_cx = rough_ax, best_cy = rough_ay;
                float best_cost = 1e9f;
                float best_lat2 = 1e9f;
                float best_rad2 = 1e9f;
                float fine_span = 0.0f;

                if (fast_reanchor) {
                    float pred_phi = wrap_rad(ot->phase0_rad + omega * (float)(t_obs_s - ot->t_ref_s));
                    const float half_win = 0.26f; /* +-15 deg covers post-impact yaw shock cleanly */
                    const int N_LOC = 24;
                    for (int gi = -N_LOC / 2; gi <= N_LOC / 2; ++gi) {
                        float phi = pred_phi + (float)gi * (half_win / (float)(N_LOC / 2));
                        float cx, cy, l2, r2;
                        float cost = eval_outpost_phase(ot, act_idx, act_w, act_psi_o, act_sx, act_sy,
                                                        n_act, mw_p, t_obs_s, omega, phi,
                                                        &cx, &cy, &l2, &r2);
                        if (cost < best_cost) {
                            best_cost = cost; best_lat2 = l2; best_rad2 = r2;
                            best_phi = phi; best_cx = cx; best_cy = cy;
                        }
                    }
                    fine_span = half_win / (float)(N_LOC / 2);
                } else {
                    const int N_COARSE = 36;
                    for (int gi = 0; gi < N_COARSE; ++gi) {
                        float phi = ((float)gi + 0.5f) * (OUTPOST_PLATE_STEP_RAD / (float)N_COARSE);
                        float cx, cy, l2, r2;
                        float cost = eval_outpost_phase(ot, act_idx, act_w, act_psi_o, act_sx, act_sy,
                                                        n_act, mw_p, t_obs_s, omega, phi,
                                                        &cx, &cy, &l2, &r2);
                        if (cost < best_cost) {
                            best_cost = cost; best_lat2 = l2; best_rad2 = r2;
                            best_phi = phi; best_cx = cx; best_cy = cy;
                        }
                    }
                    fine_span = OUTPOST_PLATE_STEP_RAD / (float)N_COARSE;
                }

                /* Two-stage fine refinement down to ~0.1 deg */
                float span = fine_span;
                for (int stage = 0; stage < 2; ++stage) {
                    float center_phi = best_phi;
                    for (int gi = -5; gi <= 5; ++gi) {
                        float phi = center_phi + (float)gi * (span * 0.2f);
                        float cx, cy, l2, r2;
                        float cost = eval_outpost_phase(ot, act_idx, act_w, act_psi_o, act_sx, act_sy,
                                                        n_act, mw_p, t_obs_s, omega, phi,
                                                        &cx, &cy, &l2, &r2);
                        if (cost < best_cost) {
                            best_cost = cost; best_lat2 = l2; best_rad2 = r2;
                            best_phi = phi; best_cx = cx; best_cy = cy;
                        }
                    }
                    span *= 0.2f;
                }

                /* Preserve plate index continuity (0/1/2) by choosing m in {0,1,2} closest to predicted phase0 */
                if (!fast_reanchor && ot->t_ref_s > 0.0) {
                    float pred_phi = wrap_rad(ot->phase0_rad + omega * (float)(t_obs_s - ot->t_ref_s));
                    float best_d = 1e9f;
                    float aligned_phi = best_phi;
                    for (int m = 0; m < 3; ++m) {
                        float cand = wrap_rad(best_phi + (float)m * OUTPOST_PLATE_STEP_RAD);
                        float d = fabsf(wrap_rad(cand - pred_phi));
                        if (d < best_d) { best_d = d; aligned_phi = cand; }
                    }
                    best_phi = aligned_phi;
                } else {
                    best_phi = wrap_rad(best_phi);
                }

                ot->axis_xy[0] = best_cx;
                ot->axis_xy[1] = best_cy;
                ot->axis_valid = 1;
                ot->phase0_rad = best_phi;
                ot->t_ref_s = t_obs_s;
                ot->fit_rms_m = sqrtf(fmaxf(0.0f, best_lat2));
                float rad_rms_m = sqrtf(fmaxf(0.0f, best_rad2));

                /* Stepped 3-Plate Height Layout Identification (inspired by pvision):
                 * Retroactively project ALL valid ring-buffer observations (including approach
                 * frames at r <= 3.35 m) into plate buckets {0, 1, 2} weighted by (1/r^2)*cos_ob^2
                 * so 2-3 plates are identified immediately upon initial lock without wasting a
                 * full extra 2.5 s revolution! Once confirmed, preserve layout across impacts
                 * while gently tracking mean_z_m to absorb gradual baro/ToF drift. */
                static const int LAYOUTS[6][3] = {
                    {-1,  0,  1},
                    {-1,  1,  0},
                    { 0, -1,  1},
                    { 0,  1, -1},
                    { 1, -1,  0},
                    { 1,  0, -1}
                };
                int n_obs_plates = 0;
                int obs_k[3] = {0, 0, 0};
                if (!ot->layout_confirmed && ot->fit_rms_m < 0.060f) {
                    /* Ring-buffer-primary stepped height projection:
                     *  - Uses 1/r^4 inverse-distance weighting across r <= 2.35 m so approach
                     *    frames allow fast first-hit lock while standoff frames (0.75 m) outweigh
                     *    2.2 m frames by >70x (eliminating +-1.5 deg camera-tilt Z error!).
                     *  - Separately tracks strict near-range counts (r <= 1.65 m) for persistent
                     *    layout_confirmed = 1 so far-range tilt bias can never lock a wrong layout. */
                    float buf_z_sum[3] = {0.0f, 0.0f, 0.0f};
                    float buf_w_sum[3] = {0.0f, 0.0f, 0.0f};
                    unsigned buf_cnt[3] = {0U, 0U, 0U};
                    unsigned near_cnt[3] = {0U, 0U, 0U};
                    for (unsigned j = 0; j < n_act; ++j) {
                        const OutpostObs *ob = &ot->obs[act_idx[j]];
                        if (ob->r_geom_m > 2.35f || ob->cos_ob < 0.50f) continue;
                        float base_ang = best_phi + omega * (float)(ob->t_s - t_obs_s);
                        int bk = 0;
                        float bc = -2.0f;
                        for (int k = 0; k < 3; ++k) {
                            float ang = base_ang + (float)k * OUTPOST_PLATE_STEP_RAD;
                            float c = cosf(ang - act_psi_o[j]);
                            if (c > bc) { bc = c; bk = k; }
                        }
                        if (bc < 0.65f) continue;
                        float rz = 1.25f / fmaxf(0.60f, ob->r_geom_m);
                        float rz2 = rz * rz;
                        float age_z = (float)fmax(0.0, t_obs_s - ob->t_s);
                        float wz = (rz2 * rz2) * (ob->cos_ob * ob->cos_ob) * bc * expf(-age_z / 2.20f);
                        buf_z_sum[bk] += wz * ob->pos_w[2];
                        buf_w_sum[bk] += wz;
                        ++buf_cnt[bk];
                        if (ob->r_geom_m <= 1.65f) ++near_cnt[bk];
                    }

                    float z_use[3] = {mz_p, mz_p, mz_p};
                    int n_strong_plates = 0;
                    int n_near_strong = 0;
                    for (int k = 0; k < 3; ++k) {
                        if (buf_cnt[k] > 0U && buf_w_sum[k] > 1e-5f) {
                            ot->plate_z_meas[k] = buf_z_sum[k] / buf_w_sum[k];
                            ot->plate_hits[k] = (buf_cnt[k] < OUTPOST_HEIGHT_WINDOW)
                                                    ? buf_cnt[k] : OUTPOST_HEIGHT_WINDOW;
                        } else if (!ot->locked) {
                            ot->plate_hits[k] = 0U;
                        }
                        if (ot->plate_hits[k] >= OUTPOST_MIN_PLATE_Z_OBS) {
                            z_use[k] = ot->plate_z_meas[k];
                            obs_k[n_obs_plates++] = k;
                            if (ot->plate_hits[k] >= 3U) ++n_strong_plates;
                            if (near_cnt[k] >= 3U) ++n_near_strong;
                        }
                    }

                    int layout_unique = 0;
                    if (n_obs_plates == 3) {
                        float z_mn = fminf(z_use[0], fminf(z_use[1], z_use[2]));
                        float z_mx = fmaxf(z_use[0], fmaxf(z_use[1], z_use[2]));
                        if (z_mx - z_mn >= 1.45f * OUTPOST_HEIGHT_STEP_M &&
                            z_mx - z_mn <= 2.65f * OUTPOST_HEIGHT_STEP_M)
                            layout_unique = 1;
                    } else if (n_obs_plates == 2 && n_strong_plates == 2) {
                        /* Only infer the 3rd plate from 2 plates when BOTH plates have >= 3
                         * hits and separation clearly exceeds 1.68*STEP! */
                        float dz_ab = fabsf(z_use[obs_k[0]] - z_use[obs_k[1]]);
                        if (dz_ab >= 1.68f * OUTPOST_HEIGHT_STEP_M && dz_ab <= 2.38f * OUTPOST_HEIGHT_STEP_M)
                            layout_unique = 1;
                    }
                    if (layout_unique) {
                        int best_li = 0;
                        float best_lcost = 1e9f;
                        float best_zmid = mz_p;
                        for (int li = 0; li < 6; ++li) {
                            float zmid = 0.0f;
                            for (int oi = 0; oi < n_obs_plates; ++oi) {
                                int k = obs_k[oi];
                                zmid += z_use[k] - (float)LAYOUTS[li][k] * OUTPOST_HEIGHT_STEP_M;
                            }
                            zmid /= (float)n_obs_plates;
                            float lcost = 0.0f;
                            for (int oi = 0; oi < n_obs_plates; ++oi) {
                                int k = obs_k[oi];
                                float err = z_use[k] - (zmid + (float)LAYOUTS[li][k] * OUTPOST_HEIGHT_STEP_M);
                                lcost += err * err;
                            }
                            if (lcost < best_lcost) {
                                best_lcost = lcost;
                                best_li = li;
                                best_zmid = zmid;
                            }
                        }
                        float rms_z = sqrtf(best_lcost / (float)n_obs_plates);
                        if (rms_z < 0.032f) {
                            ot->layout_index = best_li;
                            ot->layout_complete = 1;
                            ot->mean_z_m = best_zmid;
                            for (int k = 0; k < 3; ++k) {
                                ot->plate_z[k] = best_zmid + (float)LAYOUTS[best_li][k] * OUTPOST_HEIGHT_STEP_M;
                            }
                            /* Confirm persistent layout ONLY when ALL 3 plates have >= 3 close-range
                             * (r <= 1.65 m) observations and tight 6-permutation residual! */
                            if (n_obs_plates == 3 && n_near_strong == 3 && rms_z < 0.025f) {
                                ot->layout_confirmed = 1;
                                ot->z_mismatch_streak = 0;
                            }
                        }
                    }
                    if (!ot->layout_complete) {
                        for (int k = 0; k < 3; ++k) {
                            ot->plate_z[k] = (ot->plate_hits[k] > 0U) ? ot->plate_z_meas[k] : mz_p;
                        }
                    }
                } else if (ot->layout_confirmed) {
                    n_obs_plates = 3;
                    /* Self-healing verification & close-range mean_z_m tracking (r <= 1.35 m):
                     * close-range frames minimize +-1.5 deg camera tilt bias (< 2 cm)! */
                    if (should_push && r_geom <= 1.35f && cos_ob >= 0.55f && ot->fit_rms_m < 0.050f) {
                        float psi_cur = atan2f(e->ego_pos[1] - best_cy, e->ego_pos[0] - best_cx);
                        int cur_k = 0;
                        float cur_c = -2.0f;
                        for (int k = 0; k < 3; ++k) {
                            float ang = best_phi + (float)k * OUTPOST_PLATE_STEP_RAD;
                            float c = cosf(ang - psi_cur);
                            if (c > cur_c) { cur_c = c; cur_k = k; }
                        }
                        if (cur_c >= 0.72f) {
                            float z_err_pl = p_arm[2] - ot->plate_z[cur_k];
                            if (fabsf(z_err_pl) > 0.085f && cos_ob >= 0.60f) {
                                ++ot->z_mismatch_streak;
                                if (ot->z_mismatch_streak >= 6U) {
                                    ot->layout_confirmed = 0;
                                    ot->layout_complete = 0;
                                    ot->plate_hits[0] = ot->plate_hits[1] = ot->plate_hits[2] = 0U;
                                    ot->z_mismatch_streak = 0;
                                }
                            } else if (fabsf(z_err_pl) <= 0.075f) {
                                ot->z_mismatch_streak = 0;
                                float zmid_obs = p_arm[2] - (float)LAYOUTS[ot->layout_index][cur_k] * OUTPOST_HEIGHT_STEP_M;
                                float dz_m = clipf(zmid_obs - ot->mean_z_m, -0.05f, 0.05f);
                                float alpha_z = (r_geom <= 0.95f) ? 0.25f : 0.15f;
                                ot->mean_z_m += alpha_z * dz_m;
                                for (int k = 0; k < 3; ++k) {
                                    ot->plate_z[k] = ot->mean_z_m + (float)LAYOUTS[ot->layout_index][k] * OUTPOST_HEIGHT_STEP_M;
                                }
                            }
                        }
                    }
                } else {
                    for (int k = 0; k < 3; ++k) {
                        if (ot->plate_hits[k] >= OUTPOST_MIN_PLATE_Z_OBS) ++n_obs_plates;
                    }
                }

                int any_plate_ready = ot->layout_complete || (n_obs_plates >= 1);
                if (ot->has_prior_lock) {
                    /* Require >= 5 frames / 110 ms sweep after impact to break (phase, axis_lat)
                     * collinearity so post-impact strikes never launch with a 15 deg phase bias! */
                    if (n_near >= 5U && obs_span >= 0.11 &&
                        ot->fit_rms_m < 0.055f && rad_rms_m < 0.25f && any_plate_ready) {
                        ot->locked = 1;
                    }
                } else {
                    if (n_near >= 4U && obs_span >= 0.28 &&
                        ot->fit_rms_m < 0.055f && rad_rms_m < 0.25f && any_plate_ready) {
                        ot->locked = 1;
                        ot->has_prior_lock = 1;
                    }
                }
            }
        }

        /* When rotating Outpost is detected, anchor ESKF target state cleanly to the fixed
         * rotation axis front point. CRITICAL: clear off-diagonal P[0..2][*] cross-covariances
         * before resetting P[0..2][0..2] so P stays strictly positive-definite! */
        if (!ot->stationary && ot->axis_valid) {
            float dx_a = ot->axis_xy[0] - e->ego_pos[0];
            float dy_a = ot->axis_xy[1] - e->ego_pos[1];
            float d_a = hypotf(dx_a, dy_a);
            float ux = (d_a > 0.1f) ? (dx_a / d_a) : 1.0f;
            float uy = (d_a > 0.1f) ? (dy_a / d_a) : 0.0f;
            float r_front = fmaxf(0.10f, d_a - OUTPOST_RADIUS_M);
            e->x[0] = r_front * ux;
            e->x[1] = r_front * uy;
            e->x[2] = ot->mean_z_m - e->z_arena_m;
            e->armor_yaw_rad = atan2f(-uy, -ux);
            e->x[9] = e->armor_yaw_rad;
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < ESKF_DIM; ++j)
                    e->P[i][j] = e->P[j][i] = 0.0f;
                e->P[i][i] = 0.01f;
            }
            e->target_locked = 1;
            e->last_vis_ms = now_ms;
            e->last_vis_range_m = r_geom;
            e->last_vis_kind = meas->kind;
            ++e->vis_updates;
            ++e->vis_streak;
            return 1;
        }
    }

    /* Initialize (or cleanly re-initialize after prolonged visual loss / post-impact bounce) */
    int vis_stale = (now_ms > e->last_vis_ms + (e->target_anchored ? 2000 : 1800));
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
        if (!e->target_anchored) {
            e->armor_yaw_rad = atan2f(-p_rel0[1], -p_rel0[0]);
            e->P[9][9] = 0.20f;
        }
        e->x[9] = wrap_rad(e->armor_yaw_rad);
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

    /* Sync x[9] with armor_yaw_rad (in case caller/test initialized armor_yaw_rad directly).
     * At far range (> 1.80 m) or initial lock (< 12 updates) before impact anchor, perspective
     * normal signal is weak so gently align armor_yaw_rad with the horizontal sightline;
     * inside 1.80 m, 4-endpoint perspective geometry (x[9]) owns the true armor face normal! */
    e->x[9] = wrap_rad(e->armor_yaw_rad);
    if (!e->target_anchored) {
        float r_xy_cur = hypotf(e->x[0], e->x[1]);
        if (e->vis_updates < 12 || r_xy_cur > 1.80f) {
            float bear_n = atan2f(-e->x[1], -e->x[0]);
            float d_ang = wrap_rad(bear_n - e->x[9]);
            float alpha_yaw = (e->vis_updates < 12) ? 0.15f : 0.04f;
            e->x[9] = wrap_rad(e->x[9] + alpha_yaw * d_ang);
            e->armor_yaw_rad = e->x[9];
        }
    }

    /* Build armor-frame basis in Launch-Local FLU:
     * n_a = [cos(armor_yaw), sin(armor_yaw), 0] (outward normal toward drone)
     * u_a = [0, 0, 1]
     * r_a = cross(u_a, n_a) = [-sin(armor_yaw), cos(armor_yaw), 0] (camera RIGHT) */
    float yaw_before = e->x[9];
    float ca = cosf(yaw_before), sa = sinf(yaw_before);
    float r_a[3] = {-sa, ca, 0.0f};
    float hw = 0.5f * e->board_width_m;
    float hl = 0.5f * e->lamp_length_m;

    int n_pts = (meas->kind == VISION_LAMP_PAIR) ? 4 : 2;
    float q_pts[4][3];
    const float sx[4] = {-1.0f, -1.0f, +1.0f, +1.0f};
    const float sz[4] = {+1.0f, -1.0f, +1.0f, -1.0f};
    if (meas->kind == VISION_LAMP_PAIR) {
        /* [0]=L-top, [1]=L-bot, [2]=R-top, [3]=R-bot */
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
    float gyro_norm_vis = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                                msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                                msp->rates_rad_s[2] * msp->rates_rad_s[2]);
    int obs_yaw = (meas->kind == VISION_LAMP_PAIR &&
                   e->vis_updates >= 3 &&
                   r_geom > 0.42f && r_geom < 2.20f &&
                   gyro_norm_vis < 2.2f &&
                   hypotf(e->x[3], e->x[4]) < 0.70f &&
                   e->P[9][9] > 1e-5f);
    float bear_n_vis = atan2f(-e->x[1], -e->x[0]);
    float obliq_signed = wrap_rad(yaw_before - bear_n_vis);
    float abs_obliq = fabsf(obliq_signed);
    /* Bloom-safe outward horizontal weight on the SYMMETRIC lamp separation d_u:
     *  - Differential lamp height d_h = (L_len - R_len) cancels symmetric LED bloom identically
     *    to 0.0 and gives unambiguous sign through theta=0.
     *  - Horizontal separation d_u = u_R - u_L is 100% L/R symmetric; pulling |theta| inward
     *    toward 0 uses full weight (1.0), while pushing outward ramps in only for |theta| > 8 deg
     *    so a 3-4% vertical LED bloom can NEVER bifurcate head-on hover! */
    float w_hx_outward = clipf((abs_obliq - 0.14f) / 0.16f, 0.0f, 1.0f);

    /* Batch-linearize all 4 endpoints at (x_before, yaw_before) for zero L/R order bias
     * on armor_yaw_rad (x[9]) before updating p_rel[0..2]. */
    if (obs_yaw) {
        float rx4[4] = {0}, ry4[4] = {0};
        float Hx4[4][4] = {{0}}; /* cols: 0..2 -> p_rel, 3 -> x[9] */
        float Hy4[4][4] = {{0}};
        int all_ok = 1;
        for (int k = 0; k < 4; ++k) {
            float pw[3] = {
                e->x[0] + q_pts[k][0],
                e->x[1] + q_pts[k][1],
                e->x[2] + q_pts[k][2]
            };
            float pc[3];
            for (int r = 0; r < 3; ++r)
                pc[r] = R_cb[r * 3 + 0] * pw[0] + R_cb[r * 3 + 1] * pw[1] + R_cb[r * 3 + 2] * pw[2] - t_cb_c[r];
            if (pc[2] < 0.14f) { all_ok = 0; break; }
            float inv_z = 1.0f / pc[2];
            float inv_z2 = inv_z * inv_z;
            rx4[k] = (meas->pts_norm[k][0] - pc[0] * inv_z) * e->cam_fx;
            ry4[k] = (meas->pts_norm[k][1] - pc[1] * inv_z) * e->cam_fy;
            for (int c = 0; c < 3; ++c) {
                Hx4[k][c] = e->cam_fx * (R_cb[0 * 3 + c] * inv_z - pc[0] * R_cb[2 * 3 + c] * inv_z2);
                Hy4[k][c] = e->cam_fy * (R_cb[1 * 3 + c] * inv_z - pc[1] * R_cb[2 * 3 + c] * inv_z2);
            }
            float dq0 = -sx[k] * hw * ca;
            float dq1 = -sx[k] * hw * sa;
            float dpc0 = R_cb[0] * dq0 + R_cb[1] * dq1;
            float dpc1 = R_cb[3] * dq0 + R_cb[4] * dq1;
            float dpc2 = R_cb[6] * dq0 + R_cb[7] * dq1;
            Hx4[k][3] = e->cam_fx * (dpc0 * inv_z - pc[0] * dpc2 * inv_z2);
            Hy4[k][3] = e->cam_fy * (dpc1 * inv_z - pc[1] * dpc2 * inv_z2);
        }
        if (all_ok) {
            /* 1) Symmetric differential lamp height: d_h = (y_Lbot - y_Ltop) - (y_Rbot - y_Rtop).
             *    Identically invariant to range r AND symmetric vertical LED bloom!
             *    Use 9*r_var to reflect 1.5x vertical subsampling quantization (VISION_Y_SCALE). */
            float res_dh = (ry4[1] - ry4[0]) - (ry4[3] - ry4[2]);
            float H_dh[ESKF_DIM] = {0};
            H_dh[9] = (Hy4[1][3] - Hy4[0][3]) - (Hy4[3][3] - Hy4[2][3]);
            eskf_scalar_update(e, H_dh, res_dh, 9.0f * r_var, 3.0f, 10.0f, mature);

            /* 2) Range-canceled horizontal aspect foreshortening:
             *    res_asp = res_du - (du_pred / Lavg_pred) * res_Lavg
             *    Cancels range error dr identically while isolating cos(theta) foreshortening! */
            float du_pred = 0.5f * ((meas->pts_norm[2][0] + meas->pts_norm[3][0]) -
                                    (meas->pts_norm[0][0] + meas->pts_norm[1][0])) * e->cam_fx -
                            (0.5f * (rx4[2] + rx4[3]) - 0.5f * (rx4[0] + rx4[1]));
            float lavg_pred = 0.5f * (((meas->pts_norm[1][1] - meas->pts_norm[0][1]) +
                                       (meas->pts_norm[3][1] - meas->pts_norm[2][1])) * e->cam_fy -
                                      ((ry4[1] - ry4[0]) + (ry4[3] - ry4[2])));
            float res_du = 0.5f * (rx4[2] + rx4[3]) - 0.5f * (rx4[0] + rx4[1]);
            float res_lavg = 0.5f * ((ry4[1] - ry4[0]) + (ry4[3] - ry4[2]));
            if (du_pred > 6.0f && lavg_pred > 4.0f) {
                float rho = du_pred / lavg_pred;
                float res_asp = res_du - rho * res_lavg;
                float h_du_yaw = 0.5f * (Hx4[2][3] + Hx4[3][3]) - 0.5f * (Hx4[0][3] + Hx4[1][3]);
                float h_lavg_yaw = 0.5f * ((Hy4[1][3] - Hy4[0][3]) + (Hy4[3][3] - Hy4[2][3]));
                float h_asp_yaw = h_du_yaw - rho * h_lavg_yaw;
                int pulls_inward = (h_asp_yaw * res_asp * obliq_signed < 0.0f);
                float H_asp[ESKF_DIM] = {0};
                H_asp[9] = (pulls_inward ? 1.0f : w_hx_outward) * h_asp_yaw;
                float r_asp = r_var * (1.0f + rho * rho);
                if (fabsf(H_asp[9]) > 1e-4f)
                    eskf_scalar_update(e, H_asp, res_asp, r_asp, 3.0f, 10.0f, mature);
            }

            /* Bound per-frame armor_yaw step (+-7 deg) and keep within front +-70 deg hemisphere */
            float d_yaw = clipf(wrap_rad(e->x[9] - yaw_before), -0.12f, 0.12f);
            float yaw_new = wrap_rad(yaw_before + d_yaw);
            float obliq_new = clipf(wrap_rad(yaw_new - bear_n_vis), -1.22f, 1.22f);
            e->x[9] = wrap_rad(bear_n_vis + obliq_new);
            e->armor_yaw_rad = e->x[9];

            /* Rebuild armor endpoints with updated armor_yaw_rad for crisp position update */
            ca = cosf(e->x[9]); sa = sinf(e->x[9]);
            r_a[0] = -sa; r_a[1] = ca;
            for (int k = 0; k < 4; ++k) {
                q_pts[k][0] = sx[k] * hw * r_a[0];
                q_pts[k][1] = sx[k] * hw * r_a[1];
                q_pts[k][2] = sz[k] * hl;
            }
        }
    }

    /* Orthogonalized, globally inverse-span-linearized 4-point / 2-point position update:
     *  1) Armor center bearing (u_c, v_c) — invariant to roll lag, rolling shutter, bloom, & scale.
     *  2) Horizontal lamp separation d_u (135 mm baseline) using exact inverse-span linearization
     *     du_pred * (1 - du_pred / du_meas) — 100% linear in depth Z, eliminates sequential
     *     L-top -> L-bot near-singular roll-tilt blowups (+-1.2 m jumps & right-lamp rejection!).
     *  3) Average vertical lamp height d_v (56 mm, 1.5x subsampled) with edge-clip weighting. */
    float x_save[ESKF_DIM];
    float P_save[ESKF_DIM][ESKF_DIM];
    memcpy(x_save, e->x, sizeof(x_save));
    memcpy(P_save, e->P, sizeof(P_save));

    int accepted = 0;
    {
        float ux_p[4], uy_p[4], rx[4], ry[4];
        float Hx_p[4][3], Hy_p[4][3];
        int ok_eval = 1;

        /* Stage 1: Center bearing (u_c, v_c) */
        for (int k = 0; k < n_pts; ++k) {
            float pw[3] = {e->x[0] + q_pts[k][0], e->x[1] + q_pts[k][1], e->x[2] + q_pts[k][2]};
            float pc[3];
            for (int r = 0; r < 3; ++r)
                pc[r] = R_cb[r * 3 + 0] * pw[0] + R_cb[r * 3 + 1] * pw[1] + R_cb[r * 3 + 2] * pw[2] - t_cb_c[r];
            if (pc[2] < 0.14f) { ok_eval = 0; break; }
            float inv_z = 1.0f / pc[2];
            float inv_z2 = inv_z * inv_z;
            ux_p[k] = pc[0] * inv_z * e->cam_fx;
            uy_p[k] = pc[1] * inv_z * e->cam_fy;
            rx[k] = meas->pts_norm[k][0] * e->cam_fx - ux_p[k];
            ry[k] = meas->pts_norm[k][1] * e->cam_fy - uy_p[k];
            for (int c = 0; c < 3; ++c) {
                Hx_p[k][c] = e->cam_fx * (R_cb[0 * 3 + c] * inv_z - pc[0] * R_cb[2 * 3 + c] * inv_z2);
                Hy_p[k][c] = e->cam_fy * (R_cb[1 * 3 + c] * inv_z - pc[1] * R_cb[2 * 3 + c] * inv_z2);
            }
        }
        if (ok_eval) {
            float inv_n = 1.0f / (float)n_pts;
            float H_uc[ESKF_DIM] = {0}, H_vc[ESKF_DIM] = {0};
            float res_uc = 0.0f, res_vc = 0.0f;
            for (int k = 0; k < n_pts; ++k) {
                res_uc += rx[k] * inv_n;
                res_vc += ry[k] * inv_n;
                for (int c = 0; c < 3; ++c) {
                    H_uc[c] += Hx_p[k][c] * inv_n;
                    H_vc[c] += Hy_p[k][c] * inv_n;
                }
            }
            float r_center = r_var * inv_n;
            int ok_u = eskf_scalar_update(e, H_uc, res_uc, r_center, 3.5f, 12.0f, mature);
            int ok_v = eskf_scalar_update(e, H_vc, res_vc, r_center, 3.5f, 12.0f, mature);
            accepted += (ok_u || ok_v);
        }

        /* Stage 2: Re-evaluate at bearing-locked x, then fuse horizontal baseline d_u */
        ok_eval = 1;
        for (int k = 0; k < n_pts; ++k) {
            float pw[3] = {e->x[0] + q_pts[k][0], e->x[1] + q_pts[k][1], e->x[2] + q_pts[k][2]};
            float pc[3];
            for (int r = 0; r < 3; ++r)
                pc[r] = R_cb[r * 3 + 0] * pw[0] + R_cb[r * 3 + 1] * pw[1] + R_cb[r * 3 + 2] * pw[2] - t_cb_c[r];
            if (pc[2] < 0.14f) { ok_eval = 0; break; }
            float inv_z = 1.0f / pc[2];
            float inv_z2 = inv_z * inv_z;
            ux_p[k] = pc[0] * inv_z * e->cam_fx;
            uy_p[k] = pc[1] * inv_z * e->cam_fy;
            for (int c = 0; c < 3; ++c) {
                Hx_p[k][c] = e->cam_fx * (R_cb[0 * 3 + c] * inv_z - pc[0] * R_cb[2 * 3 + c] * inv_z2);
                Hy_p[k][c] = e->cam_fy * (R_cb[1 * 3 + c] * inv_z - pc[1] * R_cb[2 * 3 + c] * inv_z2);
            }
        }
        if (ok_eval) {
            float du_pred, du_meas, r_du_base;
            float H_du[ESKF_DIM] = {0};
            if (n_pts == 4) {
                du_pred = 0.5f * (ux_p[2] + ux_p[3]) - 0.5f * (ux_p[0] + ux_p[1]);
                du_meas = (0.5f * (meas->pts_norm[2][0] + meas->pts_norm[3][0]) -
                           0.5f * (meas->pts_norm[0][0] + meas->pts_norm[1][0])) * e->cam_fx;
                for (int c = 0; c < 3; ++c)
                    H_du[c] = 0.5f * (Hx_p[2][c] + Hx_p[3][c]) - 0.5f * (Hx_p[0][c] + Hx_p[1][c]);
                r_du_base = r_var;
            } else {
                du_pred = ux_p[1] - ux_p[0];
                du_meas = (meas->pts_norm[1][0] - meas->pts_norm[0][0]) * e->cam_fx;
                for (int c = 0; c < 3; ++c)
                    H_du[c] = Hx_p[1][c] - Hx_p[0][c];
                r_du_base = 2.0f * r_var;
            }
            if (du_pred > 4.0f && du_meas > 4.0f) {
                float ratio_u = clipf(du_pred / du_meas, 0.35f, 2.80f);
                float res_du = du_pred * (1.0f - ratio_u);
                float r2 = ratio_u * ratio_u;
                float r_du = r_du_base * clipf(r2 * r2, 0.25f, 16.0f);
                if (eskf_scalar_update(e, H_du, res_du, r_du, 3.5f, 12.0f, mature))
                    ++accepted;
            }
        }

        /* Stage 3: For 4-point lamp pair, re-evaluate and fuse average vertical lamp height d_v */
        if (n_pts == 4) {
            ok_eval = 1;
            for (int k = 0; k < 4; ++k) {
                float pw[3] = {e->x[0] + q_pts[k][0], e->x[1] + q_pts[k][1], e->x[2] + q_pts[k][2]};
                float pc[3];
                for (int r = 0; r < 3; ++r)
                    pc[r] = R_cb[r * 3 + 0] * pw[0] + R_cb[r * 3 + 1] * pw[1] + R_cb[r * 3 + 2] * pw[2] - t_cb_c[r];
                if (pc[2] < 0.14f) { ok_eval = 0; break; }
                float inv_z = 1.0f / pc[2];
                float inv_z2 = inv_z * inv_z;
                uy_p[k] = pc[1] * inv_z * e->cam_fy;
                for (int c = 0; c < 3; ++c)
                    Hy_p[k][c] = e->cam_fy * (R_cb[1 * 3 + c] * inv_z - pc[1] * R_cb[2 * 3 + c] * inv_z2);
            }
            if (ok_eval) {
                float dv_pred = 0.5f * ((uy_p[1] - uy_p[0]) + (uy_p[3] - uy_p[2]));
                float dv_meas = 0.5f * ((meas->pts_norm[1][1] - meas->pts_norm[0][1]) +
                                        (meas->pts_norm[3][1] - meas->pts_norm[2][1])) * e->cam_fy;
                float H_dv[ESKF_DIM] = {0};
                for (int c = 0; c < 3; ++c)
                    H_dv[c] = 0.5f * ((Hy_p[1][c] - Hy_p[0][c]) + (Hy_p[3][c] - Hy_p[2][c]));
                if (dv_pred > 3.0f && dv_meas > 3.0f) {
                    float ratio_v = clipf(dv_pred / dv_meas, 0.35f, 2.80f);
                    float res_dv = dv_pred * (1.0f - ratio_v);
                    float r2 = ratio_v * ratio_v;
                    /* Reflect 1.5x vertical subsampling + deweight when near top/bottom image edge */
                    float edge_scale = (fabsf(meas->uv[1]) > 0.55f) ? 2.25f : 1.0f;
                    float r_dv = 2.25f * edge_scale * r_var * clipf(r2 * r2, 0.25f, 16.0f);
                    if (eskf_scalar_update(e, H_dv, res_dv, r_dv, 3.0f, 12.0f, mature))
                        ++accepted;
                }
            }
        }
    }

    if (accepted > 0) {
        /* Sanity guard: NEVER let a single frame collapse p_rel behind/inside the camera! */
        float pc_chk_z = R_cb[6] * e->x[0] + R_cb[7] * e->x[1] + R_cb[8] * e->x[2] - t_cb_c[2];
        if (!isfinite(pc_chk_z) || pc_chk_z < 0.18f) {
            memcpy(e->x, x_save, sizeof(x_save));
            memcpy(e->P, P_save, sizeof(P_save));
            ++e->vis_rejects;
            return 0;
        }
        clamp_state_bounds(e);
        e->last_vis_ms = now_ms;
        e->last_vis_range_m = r_geom;
        e->last_vis_kind = meas->kind;
        ++e->vis_updates;
        ++e->vis_streak;
        /* Gently track true physical target altitude anchor during steady 4-pt lock */
        if (meas->kind == VISION_LAMP_PAIR && e->vis_streak >= 3 && e->tof_valid && r_geom > 0.45f) {
            float z_obs = e->z_arena_m + e->x[2];
            if (e->aim_altitude_m >= 0.30f)
                z_obs = clipf(z_obs, e->aim_altitude_m - 0.25f, e->aim_altitude_m + 0.25f);
            if (e->target_world_anchor[2] >= 0.30f)
                e->target_world_anchor[2] += 0.08f * (z_obs - e->target_world_anchor[2]);
            else
                e->target_world_anchor[2] = z_obs;
        }
        return 1;
    }
    ++e->vis_rejects;
    return 0;
}

void target_eskf_on_impact(TargetEskf *e, float yaw_cw_deg)
{
    if (!e) return;
    /* Impact = high-confidence geometric landmark event:
     * Re-anchor target position 0.14 m in front of current ego pose along impact axis,
     * reset pre-impact forward phantom velocity to a conservative bounce estimate,
     * inflate p_rel & v_ego covariances so the first post-impact flow/PnP frame snaps
     * immediately, and NEVER teleport ego_pos or reset/halve b_a or k_hat! */
    float attack_yaw_rad;
    if (e->target_locked) {
        attack_yaw_rad = wrap_rad(e->armor_yaw_rad + 3.14159265f);
    } else {
        attack_yaw_rad = -wrap_deg(yaw_cw_deg - e->launch_yaw_cw_deg) * DEG2RAD;
        e->armor_yaw_rad = wrap_rad(attack_yaw_rad + 3.14159265f);
    }
    float fx = cosf(attack_yaw_rad), fy = sinf(attack_yaw_rad);
    float lx = -fy, ly = fx;
    e->x[0] = 0.14f * fx;
    e->x[1] = 0.14f * fy;

    /* Reset pre-impact forward momentum in the estimator: hitting the armor plate
     * immediately destroys forward speed (+1.2..+2.4 m/s) and induces a small rebound.
     * Keeping stale +2.0 m/s while optical flow is gated at high tilt would otherwise
     * integrate p_rel negative (phantom flight through the Base!). */
    float v_fwd = e->x[3] * fx + e->x[4] * fy;
    float v_left = e->x[3] * lx + e->x[4] * ly;
    float v_fwd_post = (v_fwd > 0.15f) ? (-0.25f * clipf(v_fwd, 0.15f, 2.20f)) : v_fwd;
    float v_left_post = 0.65f * v_left;
    e->x[3] = v_fwd_post * fx + v_left_post * lx;
    e->x[4] = v_fwd_post * fy + v_left_post * ly;
    if (e->flow_vel_valid) {
        e->flow_vel[0] = e->x[3];
        e->flow_vel[1] = e->x[4];
    }

    float z_imp_ref = (e->outpost.enabled && e->outpost.mean_z_m >= 0.50f)
                          ? e->outpost.mean_z_m
                          : e->aim_altitude_m;
    if (!e->tof_valid) {
        /* Post-impact bounce impulse is unobservable without ToF; clear any corrupted
         * vertical velocity spike and gently anchor height to the armor we just struck. */
        e->vz_m_s = 0.0f;
        e->x[5] *= 0.20f;
        if (z_imp_ref >= 0.30f) {
            e->z_arena_m = 0.40f * e->z_arena_m + 0.60f * z_imp_ref;
            e->ego_pos[2] = e->z_arena_m;
        }
    }
    if (z_imp_ref >= 0.30f) {
        e->x[2] = clipf(z_imp_ref - e->z_arena_m, -0.35f, 0.35f);
    }
    /* Inflate target relative position & velocity covariance generously so first
     * post-impact flow/visual frames immediately lock true bounce state, while
     * keeping b_a (6..7) & k_hat (8) estimates and covariance intact. */
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < ESKF_DIM; ++j)
            e->P[i][j] = e->P[j][i] = 0.0f;
    }
    e->P[0][0] = 0.36f;
    e->P[1][1] = 0.36f;
    e->P[2][2] = 0.16f;
    e->P[3][3] = 0.30f;
    e->P[4][4] = 0.30f;
    e->P[5][5] = 0.40f;
    /* Mag-less Betaflight AHRS yaw drifts 2-6 deg per violent 9-14 g impact:
     * inflate armor_yaw covariance P[9][9] so post-impact 4-pt PnP immediately
     * re-locks the true physical armor face normal and prevents multi-hit orbit drift! */
    for (int j = 0; j < 9; ++j)
        e->P[9][j] = e->P[j][9] = 0.0f;
    e->P[9][9] = fminf(0.25f, e->P[9][9] + 0.045f);
    e->x[9] = wrap_rad(e->armor_yaw_rad);
    e->last_impact_ms = e->last_ms;
    e->terrain_ascent_streak = 0;
    e->terrain_ascent_accum_m = 0.0f;
    e->target_locked = 1;
    e->target_anchored = 1;
    e->vis_streak = 0;
    e->target_world_anchor[0] = e->ego_pos[0] + e->x[0];
    e->target_world_anchor[1] = e->ego_pos[1] + e->x[1];
    e->target_world_anchor[2] = e->z_arena_m + e->x[2];
    if (e->outpost.enabled && e->outpost.axis_valid && !e->outpost.stationary) {
        /* Preserve learned rotation direction, phase continuity, AND stepped Z layout
         * across impact (physical constants of the rigid Outpost!), while clearing only
         * pre-impact XY observations so post-bounce ego_pos re-anchors cleanly in 3-4 frames. */
        e->outpost.axis_xy[0] = e->ego_pos[0] + (OUTPOST_RADIUS_M + 0.08f) * fx;
        e->outpost.axis_xy[1] = e->ego_pos[1] + (OUTPOST_RADIUS_M + 0.08f) * fy;
        e->outpost.obs_count = 0;
        e->outpost.obs_head = 0;
        e->outpost.has_last_vote = 0;
        e->outpost.locked = 0;
        if (!e->outpost.layout_confirmed) {
            e->outpost.layout_complete = 0;
            e->outpost.plate_hits[0] = 0;
            e->outpost.plate_hits[1] = 0;
            e->outpost.plate_hits[2] = 0;
        }
    }
}

void target_eskf_set_outpost_mode(TargetEskf *e, int enabled)
{
    if (!e) return;
    int en = enabled ? 1 : 0;
    if (e->outpost.enabled != en) {
        memset(&e->outpost, 0, sizeof(e->outpost));
        e->outpost.enabled = en;
    }
}

void target_eskf_outpost_axis_frame(const TargetEskf *e, float atk_yaw_rad,
                                    float *r_axis_m, float *lat_axis_m,
                                    float *v_fwd_m_s, float *v_left_m_s, float *v_z_m_s)
{
    if (!e) return;
    float ax = cosf(atk_yaw_rad), ay = sinf(atk_yaw_rad);
    float lx = -ay, ly = ax;
    float dx = e->outpost.axis_xy[0] - e->ego_pos[0];
    float dy = e->outpost.axis_xy[1] - e->ego_pos[1];
    if (r_axis_m)   *r_axis_m   = dx * ax + dy * ay;
    if (lat_axis_m) *lat_axis_m = dx * lx + dy * ly;
    if (v_fwd_m_s)  *v_fwd_m_s  = e->x[3] * ax + e->x[4] * ay;
    if (v_left_m_s) *v_left_m_s = e->x[3] * lx + e->x[4] * ly;
    if (v_z_m_s)    *v_z_m_s    = e->x[5];
}

int target_eskf_outpost_next_intercept(const TargetEskf *e, uint64_t now_ms,
                                       float atk_yaw_rad, float min_tgo_s,
                                       int *plate_idx_out, float *tgo_out, float *plate_z_out)
{
    if (!e || !e->outpost.enabled || !e->outpost.locked || e->outpost.omega_sign == 0)
        return 0;
    const OutpostTracker *ot = &e->outpost;
    double t_now = (double)now_ms * 0.001;
    float omega = ot->omega_rad_s;
    float abs_w = fabsf(omega);
    if (abs_w < 0.5f) return 0;
    float period_s = 6.28318531f / abs_w;
    /* Outward angle from outpost axis toward drone */
    float psi_out = wrap_rad(atk_yaw_rad + 3.14159265f);

    int best_k = -1;
    float best_tgo = 1e9f;
    for (int k = 0; k < 3; ++k) {
        if (!ot->layout_complete && ot->plate_hits[k] < OUTPOST_MIN_PLATE_Z_OBS) continue;
        float phi_k = wrap_rad(ot->phase0_rad + omega * (float)(t_now - ot->t_ref_s) +
                               (float)k * OUTPOST_PLATE_STEP_RAD);
        float dphi = (omega > 0.0f) ? (psi_out - phi_k) : (phi_k - psi_out);
        while (dphi < 0.0f) dphi += 6.28318531f;
        while (dphi >= 6.28318531f) dphi -= 6.28318531f;
        float tgo = dphi / abs_w;
        while (tgo < min_tgo_s) tgo += period_s;
        if (tgo < best_tgo) {
            best_tgo = tgo;
            best_k = k;
        }
    }
    if (best_k < 0) return 0;
    if (plate_idx_out) *plate_idx_out = best_k;
    if (tgo_out)       *tgo_out       = best_tgo;
    if (plate_z_out)   *plate_z_out   = ot->plate_z[best_k];
    return 1;
}

int target_eskf_outpost_plate_state(const TargetEskf *e, uint64_t now_ms,
                                    float atk_yaw_rad, int plate_idx,
                                    float *tgo_out, float *dphi_rad_out, float *plate_z_out)
{
    if (!e || !e->outpost.enabled || e->outpost.omega_sign == 0 ||
        plate_idx < 0 || plate_idx > 2)
        return 0;
    const OutpostTracker *ot = &e->outpost;
    double t_now = (double)now_ms * 0.001;
    float omega = ot->omega_rad_s;
    if (fabsf(omega) < 0.5f) return 0;
    float psi_out = wrap_rad(atk_yaw_rad + 3.14159265f);
    float phi_k = wrap_rad(ot->phase0_rad + omega * (float)(t_now - ot->t_ref_s) +
                           (float)plate_idx * OUTPOST_PLATE_STEP_RAD);
    float dphi = wrap_rad(phi_k - psi_out);
    float tgo = -dphi / omega;
    if (tgo_out)      *tgo_out      = tgo;
    if (dphi_rad_out) *dphi_rad_out = dphi;
    if (plate_z_out)  *plate_z_out  = ot->plate_z[plate_idx];
    return 1;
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
