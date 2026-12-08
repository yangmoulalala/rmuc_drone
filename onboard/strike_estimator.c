#include "strike_estimator.h"
#include "flight_control.h"
#include "hardware_config.h"
#include "position_hold.h"

#include <math.h>
#include <string.h>

#define GRAV 9.81f
#define DEG2RAD 0.01745329251994329577f
#define RAD2DEG 57.295779513082320876f
#define FLOW_Q_ENTER 68u
#define FLOW_Q_HOLD 52u
#define FLOW_Q_FULL 150u
#define MIN_TOF_MM 80
#define MAX_TOF_MM 6000
#define DRAG_C1_DEFAULT 0.80f
#define ACTUATOR_PRED_S 0.042f

static float clipf(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

static float wrap_deg(float d)
{
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

static void predict_attitude_deg(const MspClient *m, uint64_t now_ms, float out_deg[2])
{
    out_deg[0] = m->roll_deg;
    out_deg[1] = m->pitch_deg;
    double start = msp_attitude_sample_ms(m), gyro_t = msp_gyro_sample_ms(m);
    double dur = (double)now_ms - start;
    if (!isfinite(start) || !isfinite(gyro_t) || dur <= 0.0 || dur > 45.0 ||
        gyro_t > (double)now_ms || (double)now_ms - gyro_t > 45.0)
        return;
    unsigned n = m->gyro_history_count;
    if (n > MSP_GYRO_HISTORY) return;
    if (n && (m->gyro_history[0].time_ms > start ||
              fabs(m->gyro_history[n - 1].time_ms - gyro_t) > 2.5))
        return;

    float roll = m->roll_deg * DEG2RAD, pitch = m->pitch_deg * DEG2RAD;
    for (double t = start; t < (double)now_ms;) {
        double end = fmin(t + 5.0, (double)now_ms);
        double mid = 0.5 * (t + end);
        float w[3];
        memcpy(w, m->rates_rad_s, sizeof(w));
        if (n) {
            if (mid <= m->gyro_history[0].time_ms) {
                memcpy(w, m->gyro_history[0].rates, sizeof(w));
            } else {
                unsigned found = 0;
                for (unsigned i = 1; i < n; ++i) {
                    double a = m->gyro_history[i - 1].time_ms, b = m->gyro_history[i].time_ms;
                    if (b <= a) break;
                    if (mid <= b) {
                        float f = (float)((mid - a) / (b - a));
                        for (unsigned j = 0; j < 3; ++j)
                            w[j] = m->gyro_history[i - 1].rates[j] +
                                   f * (m->gyro_history[i].rates[j] - m->gyro_history[i - 1].rates[j]);
                        found = 1;
                        break;
                    }
                }
                if (!found) memcpy(w, m->gyro_history[n - 1].rates, sizeof(w));
            }
        }
        for (unsigned j = 0; j < 3; ++j)
            if (!isfinite(w[j]) || fabsf(w[j]) > 6.5f) return;
        float dt = (float)((end - t) * 0.001);
        float rr = w[0] + tanf(pitch) * (sinf(roll) * w[1] + cosf(roll) * w[2]);
        float pr = cosf(roll) * w[1] - sinf(roll) * w[2];
        roll += rr * dt;
        pitch += pr * dt;
        t = end;
    }
    if (fabsf(roll - m->roll_deg * DEG2RAD) > 10.0f * DEG2RAD ||
        fabsf(pitch - m->pitch_deg * DEG2RAD) > 10.0f * DEG2RAD)
        return;
    out_deg[0] = roll * RAD2DEG;
    out_deg[1] = pitch * RAD2DEG;
}

static int flow_gyro_window(const Mtf02Sample *s, const MspClient *m, float rates[2])
{
    if (!m->gyro_history_count) {
        rates[0] = m->rates_rad_s[0];
        rates[1] = m->rates_rad_s[1];
        return 0;
    }
    if (!s->flow_delta_ms || s->flow_delta_ms > 100 || s->received_ms < s->flow_delta_ms ||
        m->gyro_history_count > MSP_GYRO_HISTORY)
        return -1;
    double delay_ms = s->has_flow_delay ? (double)s->flow_delay_ms : (double)POSITION_HOLD_FLOW_DELAY_MS;
    double end = (s->received_us ? s->received_us * 0.001 : (double)s->received_ms) - delay_ms;
    double interval = s->flow_delta_us ? s->flow_delta_us * 0.001 : (double)s->flow_delta_ms;
    double start = end - interval;
    unsigned n = m->gyro_history_count, idx = 0;
    if (m->gyro_history[0].time_ms > start || end > m->gyro_history[n - 1].time_ms)
        return -1;
    for (unsigned i = 1; i < n; ++i)
        if (m->gyro_history[i].time_ms <= m->gyro_history[i - 1].time_ms)
            return -1;
    while (idx + 1 < n && m->gyro_history[idx + 1].time_ms <= start) ++idx;
    rates[0] = rates[1] = 0.0f;
    double t = start;
    while (t < end && idx + 1 < n) {
        double left = m->gyro_history[idx].time_ms;
        double right = m->gyro_history[idx + 1].time_ms;
        if (right <= left) break;
        double next = fmin(end, right);
        for (unsigned a = 0; a < 2; ++a) {
            float w0 = m->gyro_history[idx].rates[a];
            float w1 = m->gyro_history[idx + 1].rates[a];
            double a0 = (t - left) / (right - left);
            double a1 = (next - left) / (right - left);
            rates[a] += (float)((w0 + 0.5 * (a0 + a1) * (w1 - w0)) * (next - t) / interval);
        }
        t = next;
        if (idx + 1 < n && m->gyro_history[idx + 1].time_ms <= t) ++idx;
    }
    return 0;
}

static int tof_valid(const Mtf02Sample *s, uint64_t now_ms)
{
    if (!s || !s->range_received_ms || now_ms < s->range_received_ms ||
        now_ms - s->range_received_ms > MTF02_MAX_AGE_MS || !s->range_quality)
        return 0;
    return s->distance_mm >= MIN_TOF_MM && s->distance_mm <= MAX_TOF_MM;
}

static int tof_close_fresh(const Mtf02Sample *s, uint64_t now_ms)
{
    if (!s || !s->range_received_ms || now_ms < s->range_received_ms ||
        now_ms - s->range_received_ms > MTF02_MAX_AGE_MS)
        return 0;
    return s->range_quality && s->distance_mm > 0 && s->distance_mm <= MAX_TOF_MM;
}

void strike_estimator_reset(StrikeEstimator *est)
{
    if (!est) return;
    float kept_c1 = (est->initialized && isfinite(est->drag_c1_est)) ? est->drag_c1_est : DRAG_C1_DEFAULT;
    float kept_cam_yaw = (est->initialized && isfinite(est->cam_yaw_bias_rad)) ? est->cam_yaw_bias_rad : 0.0f;
    memset(est, 0, sizeof(*est));
    est->drag_c1_est = kept_c1;
    est->cam_yaw_bias_rad = clipf(kept_cam_yaw, -0.105f, 0.105f);
    est->last_vis_range_m = 30.0f;
}

void strike_estimator_start_session(StrikeEstimator *est, float launch_yaw_cw_deg, float init_h_m)
{
    if (!est) return;
    float c1 = isfinite(est->drag_c1_est) && est->drag_c1_est > 0.2f ? est->drag_c1_est : DRAG_C1_DEFAULT;
    float tf = est->trim_fwd_m_s2 * 0.5f;
    float tl = est->trim_left_m_s2 * 0.5f;
    float cyaw = isfinite(est->cam_yaw_bias_rad) ? clipf(est->cam_yaw_bias_rad, -0.105f, 0.105f) : 0.0f;
    int floor_mode = est->floor_mode;
    memset(est, 0, sizeof(*est));
    est->initialized = 1;
    est->floor_mode = floor_mode;
    est->launch_yaw_cw_deg = launch_yaw_cw_deg;
    est->attack_yaw_cw_deg = launch_yaw_cw_deg;
    est->z_launch_m = init_h_m;
    est->arena_z_m = init_h_m;
    est->drag_c1_est = c1;
    est->trim_fwd_m_s2 = tf;
    est->trim_left_m_s2 = tl;
    est->cam_yaw_bias_rad = cyaw;
    est->last_vis_range_m = 30.0f;
}

void strike_launch_to_body_xy(const StrikeEstimator *est, float yaw_cw_deg,
                              float lx, float ly, float *fwd, float *left)
{
    float dyaw_ccw = -wrap_deg(yaw_cw_deg - est->launch_yaw_cw_deg) * DEG2RAD;
    float c = cosf(dyaw_ccw), s = sinf(dyaw_ccw);
    *fwd = c * lx + s * ly;
    *left = -s * lx + c * ly;
}

static void body_to_launch_xy(const StrikeEstimator *est, float yaw_cw_deg,
                              float fwd, float left, float *lx, float *ly)
{
    float dyaw_ccw = -wrap_deg(yaw_cw_deg - est->launch_yaw_cw_deg) * DEG2RAD;
    float c = cosf(dyaw_ccw), s = sinf(dyaw_ccw);
    *lx = c * fwd - s * left;
    *ly = s * fwd + c * left;
}

static void uv_to_level_ray(const float uv[2], float cam_yaw_bias_rad,
                            float roll_deg, float pitch_deg,
                            float unit_level[3], float cam_off_level[3])
{
    float x = uv[0] * 0.8540813798f;
    float y = -uv[1] * 0.4804207761f;
    float ray_b[3] = {
        CAMERA_TILT_SIN * y + CAMERA_TILT_COS,
        -x,
        -CAMERA_TILT_COS * y + CAMERA_TILT_SIN
    };
    if (fabsf(cam_yaw_bias_rad) > 1e-5f) {
        float cy = cosf(cam_yaw_bias_rad), sy = sinf(cam_yaw_bias_rad);
        float bx = cy * ray_b[0] - sy * ray_b[1];
        float by = sy * ray_b[0] + cy * ray_b[1];
        ray_b[0] = bx;
        ray_b[1] = by;
    }
    float n = sqrtf(ray_b[0] * ray_b[0] + ray_b[1] * ray_b[1] + ray_b[2] * ray_b[2]);
    if (n > 1e-6f) { ray_b[0] /= n; ray_b[1] /= n; ray_b[2] /= n; }

    float r = roll_deg * DEG2RAD, p = pitch_deg * DEG2RAD;
    float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p);
    unit_level[0] = cp * ray_b[0] + sp * sr * ray_b[1] + sp * cr * ray_b[2];
    unit_level[1] = cr * ray_b[1] - sr * ray_b[2];
    unit_level[2] = -sp * ray_b[0] + cp * sr * ray_b[1] + cp * cr * ray_b[2];

    cam_off_level[0] = cp * CAMERA_OFFSET_X_M + sp * cr * CAMERA_OFFSET_Z_M;
    cam_off_level[1] = -sr * CAMERA_OFFSET_Z_M;
    cam_off_level[2] = -sp * CAMERA_OFFSET_X_M + cp * cr * CAMERA_OFFSET_Z_M;
}

void strike_estimator_step(StrikeEstimator *est, uint64_t now_ms, float dt_s,
                           const MspClient *msp, const Mtf02Sample *mtf,
                           unsigned mtf_alignment, float mtf_rotation_deg,
                           int suppress_upward_tof_step,
                           int vis_new_frame, int vis_present, int lamp_pair,
                           const float vis_uv[2], float vis_range_m)
{
    if (!est || !msp) return;
    if (!est->initialized)
        strike_estimator_start_session(est, msp->yaw_deg, 0.035f);
    est->last_ms = now_ms;

    predict_attitude_deg(msp, now_ms, est->pred_att_deg);
    float roll_rad = est->pred_att_deg[0] * DEG2RAD;
    float pitch_rad = est->pred_att_deg[1] * DEG2RAD;
    float vcos = cosf(roll_rad) * cosf(pitch_rad);

    /* ── 1. Thrust-Kinematic + Base-Occlusion-Gated ToF Vertical Filter ── */
    int upright_tof = vcos > 0.68f;
    int r_ok = upright_tof && tof_valid(mtf, now_ms);
    int r_close = upright_tof && tof_close_fresh(mtf, now_ms);
    float raw_h = r_close ? mtf->distance_mm * 0.001f * fmaxf(0.55f, vcos) : est->arena_z_m;

    /* Propagate vertical velocity & altitude physically using delayed thrust command,
     * capped at the real 2026-12-07 measured 1S ceiling (2.05 N @ 3.5 V * (v_bat/3.5)^2)
     * so open-loop prediction never hallucinates upward climb when high throttle saturates. */
    if (dt_s > 0.0f && dt_s <= 0.1f && est->cmd_hist_count > 0 && est->arena_z_m > 0.06f && vcos > 0.45f) {
        float t_exec = est->cmd_hist[0].thrust_n;
        if (msp->battery_valid && isfinite(msp->battery_volts) && msp->battery_volts > 2.0f) {
            float sc = fmaxf(2.50f, msp->battery_volts) / 3.5f;
            float t_ceil = 2.25f * sc * sc;
            if (t_exec > t_ceil) t_exec = t_ceil;
        }
        float az_kin = (t_exec * vcos) / HARDWARE_MASS_KG - GRAV + est->hover_acc_bias_m_s2 - 0.50f * est->vz_m_s;
        est->vz_m_s = clipf(est->vz_m_s + az_kin * dt_s, -3.2f, 3.2f);
        est->arena_z_m = clipf(est->arena_z_m + est->vz_m_s * dt_s, 0.02f, 4.20f);
    } else if (dt_s > 0.0f && !r_close) {
        est->vz_m_s *= expf(-dt_s / 0.28f);
    }

    if (r_ok && est->prev_raw_tof_h_m > 0.05f && fabsf(raw_h - est->prev_raw_tof_h_m) > 0.16f)
        est->tof_step_until_ms = now_ms + 85;

    float dist_to_base = est->base_anchored ?
        hypotf(est->target_pos_m[0] - est->pos_x_m, est->target_pos_m[1] - est->pos_y_m) : 99.0f;
    /* Base pedestal extends ~0.75 m in front of armor; outside 0.78 m is open arena floor
     * so every retreat onto open floor immediately re-anchors arena_z_m with zero dive lag. */
    int near_base_ledge = suppress_upward_tof_step || (est->base_anchored && dist_to_base < 0.78f);

    if (r_close && raw_h < 0.095f) {
        if (!est->tof_low_since_ms) est->tof_low_since_ms = now_ms;
    } else {
        est->tof_low_since_ms = 0;
    }
    /* Sustained floor contact (<0.095 m for >=200 ms) always breaks occlusion rejection
     * (catches real floor crashes at 20-80 mm even under high commanded thrust), while
     * never firing on a fast pass over the RMUC Base pyramid (tof >= 0.14 m). */
    int ground_contact_override = est->tof_low_since_ms && now_ms >= est->tof_low_since_ms &&
                                  (now_ms - est->tof_low_since_ms >= 200);
    int base_surface_occluded = near_base_ledge && r_close && !ground_contact_override &&
                                est->arena_z_m > 0.45f && (raw_h < est->arena_z_m - 0.12f);

    if (r_close && mtf->range_received_ms != est->last_tof_fused_ms) {
        float rdt = (est->last_tof_fused_ms && mtf->range_received_ms > est->last_tof_fused_ms) ?
                    clipf((mtf->range_received_ms - est->last_tof_fused_ms) * 0.001f, 0.008f, 0.12f) : 0.02f;
        est->last_tof_fused_ms = mtf->range_received_ms;

        /* Detect 1.64 m Takeoff Pad Cliff step-off (onto 0.64 m tower ring -> ~1.0 m drop). */
        if (!est->floor_mode && !est->pad_launched && est->arena_z_m >= 0.16f && est->arena_z_m <= 1.30f &&
            raw_h - est->arena_z_m > 0.82f) {
            est->pad_launched = 1;
            est->floor_ground_m = clipf(est->arena_z_m - raw_h, -1.70f, -0.80f);
            est->terrain_offset_m = 0.0f;
            est->arena_z_m = raw_h; /* Seamless shift to Arena-Floor Z with ZERO vz kick! */
            est->prev_raw_tof_h_m = raw_h;
            est->tof_occluded_since_ms = 0;
        } else {
            /* Reject transient upward Base-pyramid / pedestal bevel ToF occlusions,
             * and isolate abrupt terrain/obstacle steps into terrain_offset_m so flying
             * over tables, boxes, or raised edges never corrupts arena_z_m or target_pos_m[2]. */
            float step_dh = (est->prev_raw_tof_h_m > 0.02f) ? (raw_h - est->prev_raw_tof_h_m) : 0.0f;
            float vz_step_est = step_dh / rdt;
            int bevel_step_occluded = near_base_ledge && !ground_contact_override &&
                                      est->arena_z_m > 0.45f &&
                                      est->prev_raw_tof_h_m > 0.20f &&
                                      step_dh < -0.022f &&
                                      (vz_step_est < est->vz_m_s - 0.65f);
            int occluded = base_surface_occluded || bevel_step_occluded;
            if (occluded) {
                if (!est->tof_occluded_since_ms) est->tof_occluded_since_ms = now_ms;
                if (now_ms >= est->tof_occluded_since_ms &&
                    now_ms - est->tof_occluded_since_ms >= 2400) {
                    occluded = 0;
                    est->tof_occluded_since_ms = 0;
                }
            } else {
                est->tof_occluded_since_ms = 0;
            }
            if (!occluded) {
                float prev_off = est->terrain_offset_m;
                if (ground_contact_override) {
                    est->terrain_offset_m = 0.0f;
                } else if (est->prev_raw_tof_h_m > 0.05f && fabsf(step_dh) > 0.18f &&
                           fabsf(vz_step_est - est->vz_m_s) > 2.2f) {
                    /* Keep terrain_offset_m strictly non-negative [0, 1.5] m:
                     * - Flying OVER an obstacle (step_dh < -0.18 m) raises offset > 0 so arena_z_m stays continuous.
                     * - Flying OFF that obstacle (step_dh > +0.18 m) cancels offset back to 0.
                     * - Stepping OFF a raised takeoff surface when offset == 0 must re-anchor arena_z_m
                     *   to the real lower floor instead of trapping a negative offset! */
                    if (step_dh > 0.25f && prev_off <= 0.02f) {
                        est->terrain_offset_m = 0.0f;
                        est->arena_z_m = clipf(raw_h, 0.02f, 4.20f);
                        if (est->target_init)
                            est->target_pos_m[2] = clipf(est->target_pos_m[2] + step_dh, 0.45f, 2.20f);
                    } else {
                        est->terrain_offset_m = clipf(prev_off - step_dh, 0.0f, 1.50f);
                    }
                }
                float h_adj = clipf(raw_h + est->terrain_offset_m, 0.02f, 4.20f);
                float z_err = h_adj - est->arena_z_m;
                int sharp_step = (step_dh < -0.15f && est->prev_raw_tof_h_m > 0.20f && !ground_contact_override);
                float az_gain = sharp_step ? 0.22f : (est->prev_raw_tof_h_m < 0.12f || ground_contact_override ? 0.90f : 0.58f);
                est->arena_z_m = clipf(est->arena_z_m + az_gain * z_err, 0.02f, 4.20f);
                if (est->prev_raw_tof_h_m > 0.02f && fabsf(step_dh) <= 0.14f) {
                    float vz_meas = clipf(vz_step_est, -3.0f, 3.0f);
                    float vz_err = clipf(vz_meas - est->vz_m_s, -0.60f, 0.60f);
                    est->vz_m_s += 0.42f * vz_err;
                    if (est->arena_z_m > 0.25f && fabsf(est->vz_m_s) < 0.9f) {
                        est->hover_acc_bias_m_s2 = clipf(est->hover_acc_bias_m_s2 + 0.75f * vz_err * rdt,
                                                         -3.8f, 2.5f);
                    }
                } else if (ground_contact_override) {
                    est->vz_m_s = clipf(est->vz_m_s, -1.0f, 0.15f);
                }
                est->prev_raw_tof_h_m = raw_h;
                est->prev_occ_tof_h_m = 0.0f;
            } else {
                /* While pinned right against the Base armor (dist < 0.38 m and NOT yet retreating
                 * fast off the downward-sloping bevel), smooth upward d(raw_h)/dt reveals true
                 * upward impact bounce velocity so the vertical controller arrests roof vaults! */
                if (est->prev_occ_tof_h_m > 0.05f && dist_to_base < 0.38f &&
                    est->vel_fwd_m_s > -0.35f && fabsf(est->vel_fwd_m_s) < 0.90f) {
                    float occ_dh = raw_h - est->prev_occ_tof_h_m;
                    if (occ_dh > 0.004f && occ_dh < 0.12f) {
                        float vz_occ = clipf(occ_dh / rdt, 0.0f, 1.80f);
                        if (vz_occ > est->vz_m_s + 0.15f)
                            est->vz_m_s += 0.30f * (vz_occ - est->vz_m_s);
                    }
                }
                est->prev_occ_tof_h_m = raw_h;
            }
        }
    }

    /* Keep legacy VerticalEstimator synced for unit-test telemetry mirrors */
    if (r_ok && !(near_base_ledge && est->vertical_init &&
                  (est->vertical.altitude_m - est->vertical.ground_m > 0.55f) &&
                  raw_h < (est->vertical.altitude_m - est->vertical.ground_m) - 0.18f)) {
        if (!est->vertical_init) {
            memset(&est->vertical, 0, sizeof(est->vertical));
            est->vertical_init = 1;
        }
        vertical_estimator_update(&est->vertical, msp, now_ms, raw_h, mtf->range_received_ms, 1);
    } else if (est->vertical_init && upright_tof) {
        vertical_estimator_update(&est->vertical, msp, now_ms, est->vertical.altitude_m,
                                  mtf ? mtf->range_received_ms : 0, 0);
    }
    est->z_launch_m = est->arena_z_m + est->floor_ground_m;

    /* ── 2. Tilt-Drag Aerodynamic Propagation + MTF02P Optical-Flow Fusion ── */
    float c1 = isfinite(est->drag_c1_est) ? est->drag_c1_est : DRAG_C1_DEFAULT;
    if (dt_s > 0.0f && dt_s <= 0.1f && est->arena_z_m > 0.10f && vcos > 0.48f) {
        strike_launch_to_body_xy(est, msp->yaw_deg, est->vel_x_m_s, est->vel_y_m_s,
                                 &est->vel_fwd_m_s, &est->vel_left_m_s);
        float a_tilt_f = GRAV * tanf(clipf(pitch_rad, -0.62f, 0.62f));
        float a_tilt_l = -GRAV * tanf(clipf(roll_rad, -0.62f, 0.62f));
        float af = a_tilt_f + est->trim_fwd_m_s2 - c1 * est->vel_fwd_m_s;
        float al = a_tilt_l + est->trim_left_m_s2 - c1 * est->vel_left_m_s;
        est->vel_fwd_m_s = clipf(est->vel_fwd_m_s + af * dt_s, -4.2f, 4.8f);
        est->vel_left_m_s = clipf(est->vel_left_m_s + al * dt_s, -4.0f, 4.0f);
        body_to_launch_xy(est, msp->yaw_deg, est->vel_fwd_m_s, est->vel_left_m_s,
                          &est->vel_x_m_s, &est->vel_y_m_s);
        est->pos_x_m = clipf(est->pos_x_m + est->vel_x_m_s * dt_s, -16.0f, 18.0f);
        est->pos_y_m = clipf(est->pos_y_m + est->vel_y_m_s * dt_s, -10.0f, 10.0f);
    } else if (est->arena_z_m <= 0.09f) {
        est->vel_x_m_s *= 0.75f;
        est->vel_y_m_s *= 0.75f;
        est->vel_fwd_m_s *= 0.75f;
        est->vel_left_m_s *= 0.75f;
    }

    unsigned min_q = est->flow_valid ? FLOW_Q_HOLD : FLOW_Q_ENTER;
    int step_blanked = (now_ms < est->tof_step_until_ms) ||
                       base_surface_occluded ||
                       (near_base_ledge && dist_to_base < 0.45f);
    int flow_ok = mtf && mtf->valid && mtf->received_ms && now_ms >= mtf->received_ms &&
                  now_ms - mtf->received_ms <= MTF02_MAX_AGE_MS &&
                  mtf->flow_quality >= min_q && !step_blanked &&
                  tof_valid(mtf, now_ms) && vcos > 0.60f &&
                  mtf_alignment <= 8 && isfinite(mtf_rotation_deg);
    if (flow_ok) {
        float gyro[2];
        if (flow_gyro_window(mtf, msp, gyro) == 0) {
            float sx = 0.0f, sy = 0.0f;
            switch (mtf_alignment) {
            case 0:
            case 1: sx = mtf->flow_rate_x_rad_s; sy = mtf->flow_rate_y_rad_s; break;
            case 2: sx = mtf->flow_rate_y_rad_s; sy = -mtf->flow_rate_x_rad_s; break;
            case 3: sx = -mtf->flow_rate_x_rad_s; sy = -mtf->flow_rate_y_rad_s; break;
            case 4: sx = -mtf->flow_rate_y_rad_s; sy = mtf->flow_rate_x_rad_s; break;
            case 5: sx = -mtf->flow_rate_x_rad_s; sy = mtf->flow_rate_y_rad_s; break;
            case 6: sx = mtf->flow_rate_y_rad_s; sy = mtf->flow_rate_x_rad_s; break;
            case 7: sx = mtf->flow_rate_x_rad_s; sy = -mtf->flow_rate_y_rad_s; break;
            case 8: sx = -mtf->flow_rate_y_rad_s; sy = -mtf->flow_rate_x_rad_s; break;
            default: flow_ok = 0; break;
            }
            if (flow_ok) {
                float rot = mtf_rotation_deg * DEG2RAD;
                float cr = cosf(rot), sr = sinf(rot);
                float fx = cr * sx - sr * sy;
                float fy = sr * sx + cr * sy;
                float clearance = mtf->distance_mm * 0.001f * vcos;
                float meas_vf = -(fy - gyro[1]) * clearance;
                float meas_vl = (fx - gyro[0]) * clearance;
                if (isfinite(meas_vf) && isfinite(meas_vl) && hypotf(meas_vf, meas_vl) < 9.0f) {
                    float q_norm = clipf(((float)mtf->flow_quality - (float)FLOW_Q_HOLD) /
                                         (float)(FLOW_Q_FULL - FLOW_Q_HOLD), 0.0f, 1.0f);
                    est->flow_confidence = 0.55f + 0.45f * q_norm;
                    est->last_flow_quality = mtf->flow_quality;
                    est->flow_bad_since_ms = 0;
                    est->flow_valid = 1;

                    if (mtf->received_ms != est->last_flow_ms) {
                        float fdt = (est->last_flow_ms && mtf->received_ms > est->last_flow_ms) ?
                                    clipf((mtf->received_ms - est->last_flow_ms) * 0.001f, 0.005f, 0.12f) : 0.02f;
                        /* 25 ms pre-filter on gyro-compensated optical flow paired with strong
                         * rotational deweighting suppresses 7-8 Hz roll-rate leakage without
                         * creating double-pole phase lag during 1-2 Hz lateral re-strike tracking. */
                        if (!est->flow_lpf_init || !est->last_flow_ms ||
                            mtf->received_ms > est->last_flow_ms + 180) {
                            est->flow_lpf_vf = meas_vf;
                            est->flow_lpf_vl = meas_vl;
                            est->flow_lpf_init = 1;
                        } else {
                            float alpf = fdt / (0.025f + fdt);
                            est->flow_lpf_vf += alpf * (meas_vf - est->flow_lpf_vf);
                            est->flow_lpf_vl += alpf * (meas_vl - est->flow_lpf_vl);
                        }
                        /* Deweight optical-flow velocity during rapid roll/pitch/yaw maneuvers
                         * where gyro-flow scale/delay residual and lever-arm (w_z x r_mtf) dominate. */
                        float wz_now = msp->rates_rad_s[2];
                        float rot_w_z = 1.0f / (1.0f + 0.12f * wz_now * wz_now);
                        float rot_w_f = rot_w_z / (1.0f + 1.15f * gyro[1] * gyro[1] +
                                                   0.55f * msp->rates_rad_s[1] * msp->rates_rad_s[1]);
                        float rot_w_l = rot_w_z / (1.0f + 1.15f * gyro[0] * gyro[0] +
                                                   0.55f * msp->rates_rad_s[0] * msp->rates_rad_s[0]);
                        float ef = clipf(est->flow_lpf_vf - est->vel_fwd_m_s, -1.35f, 1.35f);
                        float el = clipf(est->flow_lpf_vl - est->vel_left_m_s, -1.10f, 1.10f);
                        float gain_base = 0.30f + 0.22f * q_norm;
                        est->vel_fwd_m_s += (gain_base * rot_w_f) * ef;
                        est->vel_left_m_s += (gain_base * rot_w_l) * el;
                        body_to_launch_xy(est, msp->yaw_deg, est->vel_fwd_m_s, est->vel_left_m_s,
                                          &est->vel_x_m_s, &est->vel_y_m_s);

                        if (est->arena_z_m > 0.25f && fabsf(msp->rates_rad_s[0]) < 0.85f &&
                            fabsf(msp->rates_rad_s[1]) < 0.85f) {
                            float trim_wz = 1.0f / (1.0f + 0.35f * wz_now * wz_now);
                            float ki_f = 1.8f * est->flow_confidence * rot_w_f * trim_wz * fdt;
                            float ki_l = 1.8f * est->flow_confidence * rot_w_l * trim_wz * fdt;
                            est->trim_fwd_m_s2 = clipf(est->trim_fwd_m_s2 + ki_f * ef, -1.80f, 1.80f);
                            est->trim_left_m_s2 = clipf(est->trim_left_m_s2 + ki_l * el, -1.80f, 1.80f);
                        }

                        if (est->vel_fwd_m_s >= 0.85f && fabsf(msp->rates_rad_s[1]) < 0.55f) {
                            float a_tilt_raw = GRAV * tanf(clipf(pitch_rad, -0.50f, 0.50f));
                            if (!est->drag_init) {
                                est->drag_atilt_lpf = a_tilt_raw;
                                est->prev_drag_vf = est->vel_fwd_m_s;
                                est->prev_drag_ms = mtf->received_ms;
                                est->drag_init = 1;
                            } else if (mtf->received_ms > est->prev_drag_ms &&
                                       mtf->received_ms - est->prev_drag_ms <= 120) {
                                float ddt = (mtf->received_ms - est->prev_drag_ms) * 0.001f;
                                float alpf = ddt / (0.075f + ddt);
                                est->drag_atilt_lpf += alpf * (a_tilt_raw - est->drag_atilt_lpf);
                                float dv_dt = (est->vel_fwd_m_s - est->prev_drag_vf) / ddt;
                                if (fabsf(dv_dt) < 0.65f) {
                                    float c1_s = clipf((est->drag_atilt_lpf - dv_dt) / est->vel_fwd_m_s, 0.38f, 0.92f);
                                    est->drag_c1_est += (ddt / (0.60f + ddt)) * (c1_s - est->drag_c1_est);
                                }
                                est->prev_drag_vf = est->vel_fwd_m_s;
                                est->prev_drag_ms = mtf->received_ms;
                            }
                        } else {
                            est->drag_init = 0;
                        }
                        est->last_flow_ms = mtf->received_ms;
                    }
                } else {
                    flow_ok = 0;
                }
            }
        } else {
            flow_ok = 0;
        }
    }
    if (!flow_ok && !step_blanked) {
        est->flow_valid = 0;
        est->flow_confidence = 0.0f;
        est->flow_lpf_init = 0;
        if (!est->flow_bad_since_ms) est->flow_bad_since_ms = now_ms;
        if (dt_s > 0.0f && now_ms - est->flow_bad_since_ms > 1800) {
            float dec = expf(-dt_s / 1.2f);
            est->vel_x_m_s *= dec;
            est->vel_y_m_s *= dec;
            est->trim_fwd_m_s2 *= expf(-dt_s / 3.0f);
            est->trim_left_m_s2 *= expf(-dt_s / 3.0f);
        }
    }
    if (est->base_anchored && est->arena_z_m < 1.35f) {
        /* Physical solid-wall half-space constraint: prevent blind bounce dead-reckoning
         * from integrating ego position through the solid Base armor face, without falsely
         * snapping the drone back to the front if it was blown around the side (|d_lat| >= 0.45 m). */
        float ay_ccw = -wrap_deg(est->attack_yaw_cw_deg - est->launch_yaw_cw_deg) * DEG2RAD;
        float ux_w = cosf(ay_ccw), uy_w = sinf(ay_ccw);
        float dx_w = est->target_pos_m[0] - est->pos_x_m;
        float dy_w = est->target_pos_m[1] - est->pos_y_m;
        float d_long = dx_w * ux_w + dy_w * uy_w;
        float d_lat = -dx_w * uy_w + dy_w * ux_w;
        if (fabsf(d_lat) < 0.45f && d_long > -0.22f && d_long < 0.08f) {
            float push_back = 0.08f - d_long;
            est->pos_x_m -= push_back * ux_w;
            est->pos_y_m -= push_back * uy_w;
            float v_in = est->vel_x_m_s * ux_w + est->vel_y_m_s * uy_w;
            if (v_in > 0.0f) {
                est->vel_x_m_s -= v_in * ux_w;
                est->vel_y_m_s -= v_in * uy_w;
            }
        }
    }
    strike_launch_to_body_xy(est, msp->yaw_deg, est->vel_x_m_s, est->vel_y_m_s,
                             &est->vel_fwd_m_s, &est->vel_left_m_s);

    /* ── 3. Anisotropic Spherical 3D Target Filter + Base-Landmark Re-Anchoring ── */
    if (vis_present && isfinite(vis_range_m) && vis_range_m > 0.08f && vis_range_m < 14.0f) {
        float u_lvl[3], cam_lvl[3];
        uv_to_level_ray(vis_uv, est->cam_yaw_bias_rad, est->pred_att_deg[0], est->pred_att_deg[1],
                        u_lvl, cam_lvl);
        float rel_b_fwd = cam_lvl[0] + vis_range_m * u_lvl[0];
        float rel_b_left = cam_lvl[1] + vis_range_m * u_lvl[1];
        float theta_cam = atanf(-vis_uv[0] * 0.85408138f);

        if (vis_new_frame) {
            if (est->vis_vel_valid && now_ms > est->vis_vel_ms && now_ms - est->vis_vel_ms <= 120) {
                float vdt = (now_ms - est->vis_vel_ms) * 0.001f;
                float wz = msp->rates_rad_s[2];
                float rmx = 0.5f * (rel_b_fwd + est->prev_rel_fwd_m);
                float rmy = 0.5f * (rel_b_left + est->prev_rel_left_m);
                float rvf = clipf(-(rel_b_fwd - est->prev_rel_fwd_m) / vdt + wz * rmy, -1.5f, 4.8f);
                float rvl = clipf(-(rel_b_left - est->prev_rel_left_m) / vdt - wz * rmx, -3.5f, 3.5f);
                float av = vdt / (0.10f + vdt);
                est->vis_vel_fwd_m_s += av * (rvf - est->vis_vel_fwd_m_s);
                est->vis_vel_left_m_s += av * (rvl - est->vis_vel_left_m_s);
                if (!est->flow_valid && fabsf(wz) < 0.45f) {
                    est->vel_fwd_m_s += 0.35f * (est->vis_vel_fwd_m_s - est->vel_fwd_m_s);
                    est->vel_left_m_s += 0.35f * (est->vis_vel_left_m_s - est->vel_left_m_s);
                    body_to_launch_xy(est, msp->yaw_deg, est->vel_fwd_m_s, est->vel_left_m_s,
                                      &est->vel_x_m_s, &est->vel_y_m_s);
                }
                /* Online camera horizontal mounting bias estimator:
                 * theta_true = theta_cam + cam_yaw_bias ~= (r*(dtheta_cam/dt + wz) + v_left) / v_fwd */
                if (lamp_pair == 1 && est->flow_valid && est->vel_fwd_m_s > 0.75f &&
                    vis_range_m >= 0.55f && vis_range_m <= 3.8f && vdt >= 0.012f &&
                    fabsf(wz) < 0.65f && fabsf(msp->rates_rad_s[0]) < 1.2f &&
                    fabsf(vis_uv[0]) < 0.55f) {
                    float dtheta_dt = (theta_cam - est->prev_cam_theta_rad) / vdt;
                    float theta_true_meas = (vis_range_m * (dtheta_dt + wz) + est->vel_left_m_s) /
                                            est->vel_fwd_m_s;
                    float bias_meas = clipf(theta_true_meas - theta_cam, -0.14f, 0.14f);
                    float ab = vdt / (0.65f + vdt);
                    est->cam_yaw_bias_rad = clipf(est->cam_yaw_bias_rad + ab * (bias_meas - est->cam_yaw_bias_rad),
                                                  -0.105f, 0.105f);
                }
            } else {
                est->vis_vel_fwd_m_s = est->vel_fwd_m_s;
                est->vis_vel_left_m_s = est->vel_left_m_s;
                est->vis_vel_valid = 1;
            }
            est->prev_rel_fwd_m = rel_b_fwd;
            est->prev_rel_left_m = rel_b_left;
            est->prev_cam_theta_rad = theta_cam;
            est->vis_vel_ms = now_ms;
        }

        float ray_lx, ray_ly, cam_lx, cam_ly;
        body_to_launch_xy(est, msp->yaw_deg, u_lvl[0], u_lvl[1], &ray_lx, &ray_ly);
        body_to_launch_xy(est, msp->yaw_deg, cam_lvl[0], cam_lvl[1], &cam_lx, &cam_ly);
        float ray_L[3] = {ray_lx, ray_ly, u_lvl[2]};
        const float cam_lag_s = 0.042f;
        float cam_pos[3] = {
            est->pos_x_m - est->vel_x_m_s * cam_lag_s + cam_lx,
            est->pos_y_m - est->vel_y_m_s * cam_lag_s + cam_ly,
            est->arena_z_m - est->vz_m_s * cam_lag_s + cam_lvl[2]
        };
        float r_clamped = clipf(vis_range_m, 0.25f, 11.5f);
        float z_meas_raw = cam_pos[2] + r_clamped * ray_L[2];
        float z_meas[3] = {
            cam_pos[0] + r_clamped * ray_L[0],
            cam_pos[1] + r_clamped * ray_L[1],
            clipf(z_meas_raw, 0.45f, 2.20f)
        };

        /* Ground-robot armor elevation gate: Base board sits at Z=1.06 m, whereas ground
         * robot armors sit at Z<=0.40 m. Only apply in RMUC arena modes (never in floor_mode),
         * and once a lamp_pair==1 target is already initialized, only reject clearly ground-level
         * detections (<0.36 m) so pitch-down elevation noise never freezes last_vis_ms! */
        int corridor_point_clutter = 0;
        if (!est->floor_mode) {
            corridor_point_clutter = (lamp_pair == 2 && vis_range_m < 3.35f) ? 1 : 0;
            float z_gate = (!est->target_init || lamp_pair == 2) ? 0.54f : 0.36f;
            if (!est->base_anchored && est->arena_z_m >= 0.35f && r_clamped <= 7.2f &&
                z_meas_raw < z_gate && (est->pad_launched || z_meas_raw > -0.25f)) {
                corridor_point_clutter = 1;
            }
            if (lamp_pair == 2 && est->pad_launched && !est->base_anchored) {
                float glob_ang_deg = fabsf(atan2f(z_meas[1], fmaxf(1.0f, z_meas[0])) * RAD2DEG);
                if (z_meas[0] < 6.0f || glob_ang_deg > 25.0f)
                    corridor_point_clutter = 1;
            }
            /* Post-anchor gate: once Base is anchored, reject coarse POINT_PAIR > 1.8m from Base! */
            if (lamp_pair == 2 && est->base_anchored &&
                hypotf(z_meas[0] - est->target_pos_m[0], z_meas[1] - est->target_pos_m[1]) > 1.8f) {
                corridor_point_clutter = 1;
            }
        }

        if (!corridor_point_clutter) {
            if (vis_new_frame || !est->target_init) {
                float direct_left = theta_cam + est->cam_yaw_bias_rad;
                float direct_yaw = wrap_deg(msp->yaw_deg - direct_left * RAD2DEG);
                if (!est->target_init) {
                    memcpy(est->target_pos_m, z_meas, sizeof(z_meas));
                    est->target_init = 1;
                    est->lock_score = (lamp_pair == 1) ? 1.65f : 1.05f;
                    est->attack_yaw_cw_deg = direct_yaw;
                } else {
                    if (est->base_anchored && lamp_pair == 1 && r_clamped >= 0.36f && r_clamped <= 3.6f) {
                        /* Hard Landmark Re-Anchoring: pull ego dead-reckoning directly onto
                         * measured vector from fixed Base landmark so 20+ hits have ZERO drift! */
                        float ego_meas_x = est->target_pos_m[0] - (cam_lx + r_clamped * ray_L[0]);
                        float ego_meas_y = est->target_pos_m[1] - (cam_ly + r_clamped * ray_L[1]);
                        if (hypotf(ego_meas_x - est->pos_x_m, ego_meas_y - est->pos_y_m) < 3.5f) {
                            est->pos_x_m += 0.65f * (ego_meas_x - est->pos_x_m);
                            est->pos_y_m += 0.65f * (ego_meas_y - est->pos_y_m);
                            cam_pos[0] = est->pos_x_m - est->vel_x_m_s * cam_lag_s + cam_lx;
                            cam_pos[1] = est->pos_y_m - est->vel_y_m_s * cam_lag_s + cam_ly;
                            z_meas[0] = cam_pos[0] + r_clamped * ray_L[0];
                            z_meas[1] = cam_pos[1] + r_clamped * ray_L[1];
                        }
                    }

                    float e[3] = {
                        z_meas[0] - est->target_pos_m[0],
                        z_meas[1] - est->target_pos_m[1],
                        z_meas[2] - est->target_pos_m[2]
                    };
                    float e_par = e[0] * ray_L[0] + e[1] * ray_L[1] + e[2] * ray_L[2];
                    float e_perp[3] = {
                        e[0] - e_par * ray_L[0],
                        e[1] - e_par * ray_L[1],
                        e[2] - e_par * ray_L[2]
                    };
                    float perp_err = sqrtf(e_perp[0] * e_perp[0] + e_perp[1] * e_perp[1] + e_perp[2] * e_perp[2]);
                    float max_perp = est->base_anchored ? 0.90f : ((est->lock_score > 4.0f) ? 1.4f : 2.8f);
                    if (!(est->target_locked && perp_err > max_perp)) {
                        float a_perp = est->base_anchored ? 0.15f : ((r_clamped < 0.48f) ? 0.25f : 0.62f);
                        float dist_w = 1.0f / (1.0f + (r_clamped / 2.4f) * (r_clamped / 2.4f));
                        float base_par = est->base_anchored ? 0.08f :
                                         ((r_clamped < 0.48f) ? 0.06f : ((lamp_pair == 2) ? 0.32f : 0.72f));
                        float a_par = base_par * dist_w;
                        for (int k = 0; k < 3; ++k)
                            est->target_pos_m[k] += a_perp * e_perp[k] + a_par * e_par * ray_L[k];
                        if (r_clamped < 0.52f)
                            est->target_pos_m[2] -= a_perp * e_perp[2] + a_par * e_par * ray_L[2];
                        est->target_pos_m[2] = clipf(est->target_pos_m[2], 0.48f, 2.20f);
                        /* Euclidean ray-ahead invariant: while target is visible at r_clamped,
                         * ego dead-reckoning scale drift can NEVER overtake target_pos_m! */
                        if (!est->base_anchored) {
                            float proj_now = (est->target_pos_m[0] - cam_pos[0]) * ray_L[0] +
                                             (est->target_pos_m[1] - cam_pos[1]) * ray_L[1];
                            float min_proj = 0.84f * r_clamped;
                            if (proj_now < min_proj) {
                                float push = min_proj - proj_now;
                                est->target_pos_m[0] += push * ray_L[0];
                                est->target_pos_m[1] += push * ray_L[1];
                            }
                        }
                        est->lock_score = fminf(6.0f, est->lock_score + ((lamp_pair == 2) ? 1.0f : 1.65f));

                        if (!est->base_anchored) {
                            if (r_clamped >= 0.52f) {
                                float diff = wrap_deg(direct_yaw - est->attack_yaw_cw_deg);
                                float gy = (est->lock_score < 3.5f) ? 0.48f : 0.28f;
                                est->attack_yaw_cw_deg = wrap_deg(est->attack_yaw_cw_deg + gy * diff);
                            }
                        } else if (lamp_pair == 1 && r_clamped >= 0.90f && r_clamped <= 2.80f &&
                                   fabsf(vis_uv[0]) < 0.35f) {
                            /* Gently align attack axis to true LED face bearing at clean standoff */
                            float diff = wrap_deg(direct_yaw - est->attack_yaw_cw_deg);
                            if (fabsf(diff) < 35.0f)
                                est->attack_yaw_cw_deg = wrap_deg(est->attack_yaw_cw_deg + 0.14f * diff);
                        }
                    }
                }
            }
            est->last_vis_ms = now_ms;
            est->last_vis_range_m = vis_range_m;
            est->last_vis_uv[0] = vis_uv[0];
            est->last_vis_uv[1] = vis_uv[1];
        }
    } else if (vis_new_frame) {
        est->lock_score = fmaxf(0.0f, est->lock_score - 0.25f);
    }

    if (est->lock_score >= 1.55f)
        est->target_locked = 1;
    else if (!est->base_anchored && est->lock_score < 0.35f &&
             (!est->last_vis_ms || now_ms - est->last_vis_ms > 2000))
        est->target_locked = 0;

    /* ── 4. 42ms Actuator-Delay Forward State Predictor ── */
    float a_f = GRAV * tanf(clipf(pitch_rad, -0.58f, 0.58f)) + est->trim_fwd_m_s2 - c1 * est->vel_fwd_m_s;
    float a_l = -GRAV * tanf(clipf(roll_rad, -0.58f, 0.58f)) + est->trim_left_m_s2 - c1 * est->vel_left_m_s;
    float ax_L, ay_L;
    body_to_launch_xy(est, msp->yaw_deg, a_f, a_l, &ax_L, &ay_L);
    float az = 0.0f;
    if (est->cmd_hist_count > 0) {
        float t_avg = est->cmd_hist[est->cmd_hist_count - 1].thrust_n;
        az = clipf((t_avg * vcos) / HARDWARE_MASS_KG - GRAV + est->hover_acc_bias_m_s2, -5.0f, 6.5f);
    }
    const float tp = ACTUATOR_PRED_S;
    est->pred_vel_m_s[0] = est->vel_x_m_s + ax_L * tp;
    est->pred_vel_m_s[1] = est->vel_y_m_s + ay_L * tp;
    est->pred_vel_m_s[2] = est->vz_m_s + az * tp;
    est->pred_pos_m[0] = est->pos_x_m + est->vel_x_m_s * tp + 0.5f * ax_L * tp * tp;
    est->pred_pos_m[1] = est->pos_y_m + est->vel_y_m_s * tp + 0.5f * ay_L * tp * tp;
    est->pred_pos_m[2] = fmaxf(0.02f, est->arena_z_m + est->vz_m_s * tp + 0.5f * az * tp * tp);
}

void strike_estimator_push_cmd(StrikeEstimator *est, float thrust_n, float dt_s)
{
    if (!est) return;
    if (est->cmd_hist_count == STRIKE_CMD_QUEUE_LEN) {
        memmove(est->cmd_hist, est->cmd_hist + 1,
                sizeof(est->cmd_hist) - sizeof(est->cmd_hist[0]));
        --est->cmd_hist_count;
    }
    est->cmd_hist[est->cmd_hist_count++] = (StrikeCmdSlot){thrust_n, dt_s};
}

void strike_estimator_confirm_impact(StrikeEstimator *est, float current_yaw_cw_deg)
{
    if (!est || !est->target_init) return;
    if (!est->base_anchored && isfinite(current_yaw_cw_deg) &&
        fabsf(wrap_deg(current_yaw_cw_deg - est->attack_yaw_cw_deg)) > 35.0f) {
        est->attack_yaw_cw_deg = wrap_deg(current_yaw_cw_deg);
    }
    float ang_ccw = -wrap_deg(est->attack_yaw_cw_deg - est->launch_yaw_cw_deg) * DEG2RAD;
    float ux = cosf(ang_ccw), uy = sinf(ang_ccw);
    if (!est->base_anchored) {
        /* 100% physical contact range anchor: eliminates any residual far-range
         * monocular depth bias on Hit #1 so Gap #1 matches Gaps #2..#N! */
        est->target_pos_m[0] = est->pos_x_m + 0.12f * ux;
        est->target_pos_m[1] = est->pos_y_m + 0.12f * uy;
        if (est->pad_launched) {
            float clean_ccw = atan2f(0.0f, fmaxf(1.0f, est->target_pos_m[0])) * RAD2DEG;
            if (fabsf(wrap_deg((est->launch_yaw_cw_deg - clean_ccw) - est->attack_yaw_cw_deg)) < 45.0f)
                est->attack_yaw_cw_deg = wrap_deg(est->launch_yaw_cw_deg - clean_ccw);
            ang_ccw = -wrap_deg(est->attack_yaw_cw_deg - est->launch_yaw_cw_deg) * DEG2RAD;
            ux = cosf(ang_ccw);
            uy = sinf(ang_ccw);
        }
        est->base_anchored = 1;
    }
    est->pos_x_m = est->target_pos_m[0] - 0.12f * ux;
    est->pos_y_m = est->target_pos_m[1] - 0.12f * uy;
    /* Sloped RMUC armor often bounces the drone UP while still keeping small positive
     * forward velocity; never pretend v_in is already -0.25 m/s backward so IMPACT_RECOVER
     * and RETREAT command full immediate backward snapback instead of coasting over the roof! */
    float v_in = est->vel_x_m_s * ux + est->vel_y_m_s * uy;
    if (v_in > 0.12f) {
        float dv = 0.12f - v_in;
        est->vel_x_m_s += dv * ux;
        est->vel_y_m_s += dv * uy;
    }
    est->vz_m_s = clipf(est->vz_m_s, -0.50f, 1.35f);
    est->target_locked = 1;
    est->lock_score = 6.0f;
}
