#include "mission_control.h"
#include "flight_control.h"
#include "hardware_config.h"
#include "position_hold.h"

#include <math.h>
#include <string.h>

#define GRAVITY_M_S2 9.81f
#define DEG_TO_RAD 0.01745329251994329577f
#define RAD_TO_DEG 57.295779513082320876f
#define FLOW_MIN_QUALITY_ENTER POSITION_HOLD_FLOW_QUALITY_ENTER
#define FLOW_MIN_QUALITY_HOLD POSITION_HOLD_FLOW_QUALITY_HOLD
#define FLOW_FULL_QUALITY POSITION_HOLD_FLOW_QUALITY_FULL
#define FLOW_DELAY_MS POSITION_HOLD_FLOW_DELAY_MS
#define MIN_RANGE_MM 80
#define MAX_RANGE_MM 6000
#define DRAG_C1_NOMINAL 0.80f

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

static float resolve_search_altitude(const MissionConfig *cfg)
{
    if (cfg && isfinite(cfg->search_altitude_m) && cfg->search_altitude_m >= 0.25f)
        return clipf(cfg->search_altitude_m, 0.25f, 3.00f);
    float base = cfg ? cfg->takeoff_altitude_m : 1.00f;
    return fmaxf(0.65f, base - 0.16f);
}

void mission_config_default(MissionConfig *cfg)
{
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->takeoff_altitude_m = 1.00f;
    cfg->search_altitude_m = 0.0f;     /* 0 = auto max(0.65, takeoff_altitude - 0.16) */
    cfg->min_attack_height_m = 0.48f;    /* Safe clearance over low stands while still attacking mid-climb */
    cfg->approach_speed_m_s = 1.55f;     /* Target center of 1.0..2.0 m/s */
    cfg->ram_speed_m_s = 1.55f;
    cfg->retreat_speed_m_s = 0.80f;
    cfg->hit_retreat_dist_m = 1.35f;     /* Compact retreat avoids indoor rear walls while regaining >1.3 m FOV */
    cfg->miss_retreat_dist_m = 1.85f;
    cfg->miss_retreat_alt_boost_m = 0.25f;
    cfg->max_retreat_behind_origin_m = 0.55f;
    cfg->search_yaw_rate_deg_s = 50.0f;  /* 0.87 rad/s with flow (keeps flow sharp & cuts yaw torque); 68 deg/s blind */
    cfg->impact_fwd_decel_g = 2.00f;     /* Directional -X deceleration from 1 kHz pre-LPF IMU */
    cfg->impact_combo_fwd_g = 1.45f;
    cfg->impact_combo_gyro_rad_s = 2.20f;
    cfg->impact_total_fallback_g = 4.20f;/* High isotropic threshold rejects 1.2..1.5 g prop vibration */
    cfg->low_battery_volts = 3.25f;
    cfg->low_battery_confirm_ms = 1500;
    cfg->max_turtle_attempts = 3;
    cfg->turtle_pulse_ms = 320;          /* Bounded pulse prevents 110 g over-flip */
    cfg->turtle_stick_deflection = 0.48f;/* Attempt 1 starts gentle; escalates +0.14 per retry */
    cfg->use_s55_approach = 0;
}

void mission_reset(MissionController *mc, const MissionConfig *cfg)
{
    MissionConfig kept;
    if (!mc) return;
    if (cfg) kept = *cfg;
    else mission_config_default(&kept);
    memset(mc, 0, sizeof(*mc));
    mc->cfg = kept;
    mc->state = MISSION_IDLE;
    mc->reason = "idle";
    mc->height_target_m = kept.takeoff_altitude_m;
    mc->search_altitude_m = resolve_search_altitude(&kept);
    mc->last_target_z_m = kept.takeoff_altitude_m;
    mc->drag_c1_est = DRAG_C1_NOMINAL;
    mc->thrust_n = 0.0f;
    mc->turtle_direction = 1;
}

const char *mission_state_name(MissionState state)
{
    switch (state) {
    case MISSION_IDLE: return "mission_idle";
    case MISSION_TAKEOFF: return "mission_takeoff";
    case MISSION_SEARCH: return "mission_search";
    case MISSION_APPROACH: return "mission_approach";
    case MISSION_TERMINAL_RAM: return "mission_terminal_ram";
    case MISSION_IMPACT_RECOVER: return "mission_impact_recover";
    case MISSION_MISS_BRAKE: return "mission_miss_brake";
    case MISSION_RETREAT: return "mission_retreat";
    case MISSION_GROUND_RECOVER: return "mission_ground_recover";
    case MISSION_TURTLE_PREP: return "mission_turtle_prep";
    case MISSION_TURTLE_FLIP: return "mission_turtle_flip";
    case MISSION_TURTLE_SETTLE: return "mission_turtle_settle";
    case MISSION_LOW_BATTERY_LAND: return "mission_low_battery_land";
    case MISSION_LANDED_DONE: return "mission_landed_done";
    case MISSION_FAULT_DISARM: return "mission_fault_disarm";
    default: return "mission_unknown";
    }
}

static void enter_state(MissionController *mc, MissionState next,
                        uint64_t now_ms, const char *reason)
{
    mc->state = next;
    mc->state_entered_ms = now_ms;
    mc->ground_quiet_since_ms = 0;
    mc->takeoff_tof_bad_since_ms = 0;
    if (next == MISSION_GROUND_RECOVER) {
        mc->lateral_trim_m_s2 *= 0.25f;
        mc->search_trim_fwd_m_s2 *= 0.25f;
        mc->search_trim_left_m_s2 = mc->lateral_trim_m_s2;
    }
    mc->reason = reason ? reason : mission_state_name(next);
}

static int range_is_valid(const Mtf02Sample *s, uint64_t now_ms)
{
    if (!s || !s->range_received_ms || now_ms < s->range_received_ms ||
        now_ms - s->range_received_ms > MTF02_MAX_AGE_MS)
        return 0;
    if (!s->range_quality) return 0;
    return s->distance_mm >= MIN_RANGE_MM && s->distance_mm <= MAX_RANGE_MM;
}

static int range_is_close_fresh(const Mtf02Sample *s, uint64_t now_ms)
{
    if (!s || !s->range_received_ms || now_ms < s->range_received_ms ||
        now_ms - s->range_received_ms > MTF02_MAX_AGE_MS)
        return 0;
    return s->range_quality && s->distance_mm > 0 && s->distance_mm <= MAX_RANGE_MM;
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
    double end = (s->received_us ? s->received_us * 0.001 : (double)s->received_ms) - FLOW_DELAY_MS;
    double interval = s->flow_delta_us ? s->flow_delta_us * 0.001 : (double)s->flow_delta_ms;
    double start = end - interval;
    unsigned n = m->gyro_history_count, idx = 0;
    if (m->gyro_history[0].time_ms > start || end > m->gyro_history[n - 1].time_ms) {
        rates[0] = m->rates_rad_s[0];
        rates[1] = m->rates_rad_s[1];
        return 0;
    }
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

static void update_flow_velocity(MissionController *mc, const Mtf02Sample *mtf,
                                 uint64_t now_ms, const MspClient *msp,
                                 unsigned alignment, float rotation_deg,
                                 float vertical_cos, float step_dt)
{
    unsigned min_q = mc->flow_valid ? FLOW_MIN_QUALITY_HOLD : FLOW_MIN_QUALITY_ENTER;
    int ok = mtf && mtf->valid && mtf->received_ms && now_ms >= mtf->received_ms &&
             now_ms - mtf->received_ms <= MTF02_MAX_AGE_MS &&
             mtf->flow_quality >= min_q &&
             range_is_valid(mtf, now_ms) && vertical_cos > 0.65f &&
             alignment <= 8 && isfinite(rotation_deg);
    if (!ok) {
        mc->flow_valid = 0;
        mc->flow_valid_since_ms = 0;
        mc->flow_confidence = 0.0f;
        if (!mc->flow_bad_since_ms) mc->flow_bad_since_ms = now_ms;
        float decay = step_dt > 0.0f ? expf(-step_dt / 0.35f) : 1.0f;
        mc->vel_fwd_m_s *= decay;
        mc->vel_left_m_s *= decay;
        mc->vel_north_m_s *= decay;
        mc->vel_east_m_s *= decay;
        return;
    }
    float gyro[2];
    if (flow_gyro_window(mtf, msp, gyro) != 0) {
        mc->flow_valid = 0;
        mc->flow_confidence = 0.0f;
        return;
    }
    float sx, sy;
    switch (alignment) {
    case 0:
    case 1: sx = mtf->flow_rate_x_rad_s; sy = mtf->flow_rate_y_rad_s; break;
    case 2: sx = mtf->flow_rate_y_rad_s; sy = -mtf->flow_rate_x_rad_s; break;
    case 3: sx = -mtf->flow_rate_x_rad_s; sy = -mtf->flow_rate_y_rad_s; break;
    case 4: sx = -mtf->flow_rate_y_rad_s; sy = mtf->flow_rate_x_rad_s; break;
    case 5: sx = -mtf->flow_rate_x_rad_s; sy = mtf->flow_rate_y_rad_s; break;
    case 6: sx = mtf->flow_rate_y_rad_s; sy = mtf->flow_rate_x_rad_s; break;
    case 7: sx = mtf->flow_rate_x_rad_s; sy = -mtf->flow_rate_y_rad_s; break;
    case 8: sx = -mtf->flow_rate_y_rad_s; sy = -mtf->flow_rate_x_rad_s; break;
    default: mc->flow_valid = 0; mc->flow_confidence = 0.0f; return;
    }
    float rot = rotation_deg * DEG_TO_RAD;
    float c = cosf(rot), s = sinf(rot);
    float fx = c * sx - s * sy;
    float fy = s * sx + c * sy;
    float clearance = mtf->distance_mm * 0.001f * vertical_cos;
    float body_fwd = -(fy - gyro[1]) * clearance;
    float body_left = (fx - gyro[0]) * clearance;
    if (!isfinite(body_fwd) || !isfinite(body_left) || hypotf(body_fwd, body_left) > 8.0f) {
        mc->flow_valid = 0;
        mc->flow_confidence = 0.0f;
        return;
    }
    float yaw = msp->yaw_deg * DEG_TO_RAD;
    float cy = cosf(yaw), syaw = sinf(yaw);
    float vn = cy * body_fwd + syaw * body_left;
    float ve = syaw * body_fwd - cy * body_left;

    float q_norm = clipf(((float)mtf->flow_quality - (float)FLOW_MIN_QUALITY_HOLD) /
                         (float)(FLOW_FULL_QUALITY - FLOW_MIN_QUALITY_HOLD), 0.0f, 1.0f);
    mc->flow_confidence = 0.55f + 0.45f * q_norm;
    mc->last_flow_quality = mtf->flow_quality;
    mc->flow_bad_since_ms = 0;
    if (!mc->flow_valid_since_ms) mc->flow_valid_since_ms = now_ms;
    if (mtf->received_ms != mc->last_flow_ms) {
        float dt = (mc->last_flow_ms && mtf->received_ms > mc->last_flow_ms) ?
                   (mtf->received_ms - mc->last_flow_ms) * 0.001f : 0.02f;
        /* Adaptive LPF: 75 ms at full quality, up to 120 ms on low-quality floors */
        float tau = 0.075f + 0.045f * (1.0f - q_norm);
        float alpha = (dt <= 0.0f || dt > 0.12f) ? 1.0f : dt / (tau + dt);
        mc->vel_fwd_m_s += alpha * (body_fwd - mc->vel_fwd_m_s);
        mc->vel_left_m_s += alpha * (body_left - mc->vel_left_m_s);
        mc->vel_north_m_s += alpha * (vn - mc->vel_north_m_s);
        mc->vel_east_m_s += alpha * (ve - mc->vel_east_m_s);
        if (dt > 0.0f && dt <= 0.12f) {
            mc->world_pos_north_m = clipf(mc->world_pos_north_m + mc->vel_north_m_s * dt, -10.0f, 10.0f);
            mc->world_pos_east_m = clipf(mc->world_pos_east_m + mc->vel_east_m_s * dt, -10.0f, 10.0f);
            if (mc->state == MISSION_SEARCH) {
                mc->hold_pos_north_m = clipf(mc->hold_pos_north_m + mc->vel_north_m_s * dt, -2.5f, 2.5f);
                mc->hold_pos_east_m = clipf(mc->hold_pos_east_m + mc->vel_east_m_s * dt, -2.5f, 2.5f);
            }
        }
        mc->last_flow_ms = mtf->received_ms;
    }
    mc->flow_valid = 1;
}

static void update_vertical(MissionController *mc, const Mtf02Sample *mtf,
                            uint64_t now_ms, const MspClient *msp,
                            float vertical_cos, float step_dt)
{
    /* Reject ceiling/wall returns while tilted > 45 deg (cos < 0.70) or on ground recover */
    int upright_for_tof = vertical_cos > 0.70f &&
                          mc->state != MISSION_GROUND_RECOVER &&
                          mc->state != MISSION_TURTLE_PREP &&
                          mc->state != MISSION_TURTLE_FLIP &&
                          mc->state != MISSION_TURTLE_SETTLE;
    int r_ok = upright_for_tof && range_is_valid(mtf, now_ms);
    int r_close = upright_for_tof && range_is_close_fresh(mtf, now_ms);
    float raw_h = r_close ? mtf->distance_mm * 0.001f * fmaxf(0.55f, vertical_cos) : mc->height_m;

    /* Reject transient close-range ToF occlusions from the target base ledge
     * during terminal ram, impact recovery, and the first 0.55 m of retreat
     * so base geometry never rebases ground_m or triggers a climb spike. */
    if (r_ok && mc->vertical_initialized &&
        (mc->state == MISSION_TERMINAL_RAM ||
         mc->state == MISSION_IMPACT_RECOVER ||
         (mc->state == MISSION_RETREAT && mc->retreat_traveled_m < 0.55f))) {
        float expected_raw = mc->height_m - mc->vertical.ground_m;
        if (expected_raw > 0.65f && raw_h < expected_raw - 0.22f) {
            r_ok = 0;
            r_close = 0;
        }
    }

    if (r_ok) {
        if (!mc->vertical_initialized) {
            memset(&mc->vertical, 0, sizeof(mc->vertical));
            mc->vertical_initialized = 1;
        }
        if (vertical_estimator_update(&mc->vertical, msp, now_ms, raw_h,
                                      mtf->range_received_ms, 1) == 0) {
            mc->height_m = mc->vertical.altitude_m;
            mc->vertical_speed_m_s = mc->vertical.velocity_m_s;
            return;
        }
    } else if (r_close && mtf->distance_mm < MIN_RANGE_MM) {
        if (mtf->range_received_ms != mc->last_close_range_ms) {
            float prev_h = mc->height_m;
            float rdt = (mc->last_close_range_ms && mtf->range_received_ms > mc->last_close_range_ms) ?
                        clipf((mtf->range_received_ms - mc->last_close_range_ms) * 0.001f, 0.01f, 0.1f) : 0.02f;
            mc->height_m = raw_h;
            float vz = clipf((raw_h - prev_h) / rdt, -1.5f, 1.5f);
            mc->vertical_speed_m_s += 0.15f * (vz - mc->vertical_speed_m_s);
            mc->last_close_range_ms = mtf->range_received_ms;
        }
        mc->vertical_initialized = 0;
        return;
    } else if (mc->vertical_initialized && upright_for_tof) {
        vertical_estimator_update(&mc->vertical, msp, now_ms, mc->height_m,
                                  mtf ? mtf->range_received_ms : 0, 0);
        mc->height_m = mc->vertical.altitude_m;
        mc->vertical_speed_m_s = mc->vertical.velocity_m_s;
        return;
    }
    if (step_dt > 0.0f) {
        mc->vertical_speed_m_s *= expf(-step_dt / 0.30f);
    }
}

static float force_limit_for_battery(const MspClient *msp)
{
    float lim = FLIGHT_MAX_THRUST_N;
    if (msp && isfinite(msp->battery_volts) && msp->battery_volts > 0.0f) {
        float v_eff = fmaxf(2.65f, msp->battery_volts);
        float sc = v_eff / 3.5f;
        lim = fminf(lim, FLIGHT_MAX_THRUST_N * sc * sc);
    }
    return lim;
}

static float compute_vertical_thrust(MissionController *mc, const MspClient *msp,
                                     float target_vz, float vertical_cos,
                                     float step_dt, int update_integral)
{
    float flim = force_limit_for_battery(msp);
    float cos_safe = fmaxf(0.55f, vertical_cos);
    /* Freeze integral windup and cap blind climb rate whenever ToF vertical
     * tracking is coasting through a surface step or range dropout. */
    if (mc->vertical_initialized &&
        (mc->vertical.in_jump || mc->vertical.mode != VERTICAL_TRACKING)) {
        update_integral = 0;
        target_vz = clipf(target_vz, -0.30f, 0.05f);
    }
    float speed_err = target_vz - mc->vertical_speed_m_s;
    float p_acc = 5.5f * speed_err;
    float az_max = fminf(6.5f, flim * cos_safe / FLIGHT_MASS_KG - GRAVITY_M_S2);
    if (update_integral && step_dt > 0.0f && step_dt <= 0.1f) {
        float next_i = clipf(mc->vertical_integral + 3.0f * speed_err * step_dt, -4.0f, 4.5f);
        if ((p_acc + next_i <= az_max || speed_err < 0.0f) &&
            (p_acc + next_i >= -4.5f || speed_err > 0.0f)) {
            mc->vertical_integral = next_i;
        }
        if (fabsf(mc->vertical_speed_m_s) < 0.20f && fabsf(target_vz) < 0.15f && vertical_cos > 0.90f) {
            if (!mc->hover_bias_valid) {
                mc->learned_hover_bias = mc->vertical_integral;
                mc->hover_bias_valid = 1;
            } else {
                mc->learned_hover_bias += 0.04f * (mc->vertical_integral - mc->learned_hover_bias);
            }
        }
    }
    float az = clipf(p_acc + mc->vertical_integral, -4.5f, az_max);
    float wanted = clipf(FLIGHT_MASS_KG * (GRAVITY_M_S2 + az) / cos_safe, 0.0f, flim);
    float next = step_dt > 0.0f ?
                 clipf(wanted, mc->thrust_n - 7.5f * step_dt, mc->thrust_n + 5.5f * step_dt) :
                 wanted;
    mc->thrust_n = next;
    return next;
}

static void predict_attitude_deg(const MspClient *m, uint64_t now_ms, float att_deg[2])
{
    att_deg[0] = m->roll_deg;
    att_deg[1] = m->pitch_deg;
    double start = msp_attitude_sample_ms(m), gyro_time = msp_gyro_sample_ms(m);
    double duration = (double)now_ms - start;
    if (!isfinite(start) || !isfinite(gyro_time) ||
        duration <= 0.0 || duration > 40.0 ||
        gyro_time > (double)now_ms || (double)now_ms - gyro_time > 40.0)
        return;
    unsigned n = m->gyro_history_count;
    if (n > MSP_GYRO_HISTORY) return;
    if (n) {
        if (m->gyro_history[0].time_ms > start ||
            fabs(m->gyro_history[n - 1].time_ms - gyro_time) > 2.0) return;
        for (unsigned i = 0; i < n; ++i) {
            double st = m->gyro_history[i].time_ms;
            if (!isfinite(st) || st > (double)now_ms) return;
            for (unsigned a = 0; a < 3; ++a)
                if (!isfinite(m->gyro_history[i].rates[a])) return;
            if (i && (st <= m->gyro_history[i - 1].time_ms ||
                      (st > start && st - m->gyro_history[i - 1].time_ms > 25.0)))
                return;
        }
    }
    float roll = m->roll_deg * DEG_TO_RAD, pitch = m->pitch_deg * DEG_TO_RAD;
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
                        float frac = (float)((mid - a) / (b - a));
                        for (unsigned j = 0; j < 3; ++j)
                            w[j] = m->gyro_history[i - 1].rates[j] +
                                   frac * (m->gyro_history[i].rates[j] - m->gyro_history[i - 1].rates[j]);
                        found = 1;
                        break;
                    }
                }
                if (!found) memcpy(w, m->gyro_history[n - 1].rates, sizeof(w));
            }
        }
        for (unsigned i = 0; i < 3; ++i)
            if (!isfinite(w[i]) || fabsf(w[i]) > 4.0f) return;
        float dt = (float)((end - t) * 0.001);
        float rr = w[0] + tanf(pitch) * (sinf(roll) * w[1] + cosf(roll) * w[2]);
        float pr = cosf(roll) * w[1] - sinf(roll) * w[2];
        roll += rr * dt;
        pitch += pr * dt;
        t = end;
    }
    if (fabsf(roll - m->roll_deg * DEG_TO_RAD) > 8.0f * DEG_TO_RAD ||
        fabsf(pitch - m->pitch_deg * DEG_TO_RAD) > 8.0f * DEG_TO_RAD) return;
    att_deg[0] = roll * RAD_TO_DEG;
    att_deg[1] = pitch * RAD_TO_DEG;
}

static void attitude_to_rates(const MspClient *msp, uint64_t now_ms,
                              float target_roll_rad, float target_pitch_rad,
                              float target_yaw_rate, float att_kp,
                              float rate_kd, float max_rp_rate,
                              float rates_out[3])
{
    float att_deg[2];
    predict_attitude_deg(msp, now_ms, att_deg);
    float roll = att_deg[0] * DEG_TO_RAD;
    float pitch = att_deg[1] * DEG_TO_RAD;
    float err_r = target_roll_rad - roll;
    float err_p = target_pitch_rad - pitch;
    /* Keep outer-loop delayed gyro damping symmetric and low so ~65 ms
     * UART4+BF loop lag cannot excite a 4.6-7.1 Hz roll/pitch limit cycle. */
    float kd_cap = fminf(rate_kd, 0.09f);
    rates_out[0] = clipf(att_kp * err_r - kd_cap * msp->rates_rad_s[0],
                         -max_rp_rate, max_rp_rate);
    rates_out[1] = clipf(att_kp * err_p - kd_cap * msp->rates_rad_s[1],
                         -max_rp_rate, max_rp_rate);
    rates_out[2] = clipf(target_yaw_rate, -2.5f, 2.5f);
}

static void target_rel_level(const float uv[2], float range_m,
                             float roll_deg, float pitch_deg,
                             float rel_level[3])
{
    float x = uv[0] * 0.8540813798f;
    float y = -uv[1] * 0.4804207761f;
    float ray[3] = {
        CAMERA_TILT_SIN * y + CAMERA_TILT_COS,
        -x,
        -CAMERA_TILT_COS * y + CAMERA_TILT_SIN
    };
    float n = sqrtf(ray[0] * ray[0] + ray[1] * ray[1] + ray[2] * ray[2]);
    if (n > 1e-6f) { ray[0] /= n; ray[1] /= n; ray[2] /= n; }
    float rel_b[3] = {
        CAMERA_OFFSET_X_M + range_m * ray[0],
        range_m * ray[1],
        CAMERA_OFFSET_Z_M + range_m * ray[2]
    };
    float r = roll_deg * DEG_TO_RAD, p = pitch_deg * DEG_TO_RAD;
    float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p);
    rel_level[0] = cp * rel_b[0] + sp * sr * rel_b[1] + sp * cr * rel_b[2];
    rel_level[1] = cr * rel_b[1] - sr * rel_b[2];
    rel_level[2] = -sp * rel_b[0] + cp * sr * rel_b[1] + cp * cr * rel_b[2];
}

static int detect_impact(const MissionController *mc, const MspClient *msp, uint64_t now_ms)
{
    if (!msp) return 0;
    float total_peak_g = 0.0f;
    float fwd_decel_g = 0.0f;
    int fresh_mission = msp->mission_supported && msp->last_mission_ms &&
                        now_ms >= msp->last_mission_ms && now_ms - msp->last_mission_ms <= 140 &&
                        (msp->mission_fc_flags & DRONE_MISSION_FLAG_ACCEL_VALID);
    if (fresh_mission) {
        total_peak_g = msp->mission_impact_peak_g;
        fwd_decel_g = msp->mission_forward_decel_peak_g;
        float g_b[3];
        flight_gravity(msp->roll_deg, msp->pitch_deg, g_b);
        float lx = msp->mission_accel_g[0] + g_b[0];
        float ly = msp->mission_accel_g[1] + g_b[1];
        float lz = msp->mission_accel_g[2] + g_b[2];
        float lin_g = sqrtf(lx * lx + ly * ly + lz * lz);
        if (lin_g > total_peak_g) total_peak_g = lin_g;
        if (-lx > fwd_decel_g) fwd_decel_g = -lx;
    } else {
        return 0;
    }
    /* Primary directional frontal deceleration check rejects vertical prop vibration */
    if (fwd_decel_g >= mc->cfg.impact_fwd_decel_g) return 1;
    float gyro_norm = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                            msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                            msp->rates_rad_s[2] * msp->rates_rad_s[2]);
    if (fwd_decel_g >= mc->cfg.impact_combo_fwd_g && gyro_norm >= mc->cfg.impact_combo_gyro_rad_s)
        return 1;
    /* High isotropic fallback catches severe glancing side hits */
    if (total_peak_g >= mc->cfg.impact_total_fallback_g && gyro_norm >= 1.5f)
        return 1;
    return 0;
}

static void update_battery_monitor(MissionController *mc, const MspClient *msp,
                                   uint64_t now_ms, float step_dt)
{
    if (!msp || !msp->battery_valid || !isfinite(msp->battery_volts) || msp->battery_volts < 1.0f)
        return;
    /* Compensate transient IR sag above nominal hover thrust so short climb or
     * recovery bursts at 80-95% SoC do not false-latch low-battery landing. */
    float f_hov = FLIGHT_MASS_KG * GRAVITY_M_S2;
    float excess_load = (f_hov > 0.1f && mc->thrust_n > 1.12f * f_hov) ?
                        clipf((mc->thrust_n - f_hov) / f_hov, 0.0f, 1.0f) : 0.0f;
    float v_comp = msp->battery_volts + 0.34f * excess_load;
    if (!mc->battery_filter_init) {
        mc->battery_filtered_v = v_comp;
        mc->battery_filter_init = 1;
    } else if (step_dt > 0.0f) {
        float alpha = step_dt / (0.85f + step_dt);
        mc->battery_filtered_v += alpha * (v_comp - mc->battery_filtered_v);
    }
    if (mc->battery_filtered_v < mc->cfg.low_battery_volts) {
        if (!mc->low_battery_since_ms) mc->low_battery_since_ms = now_ms;
        if (now_ms >= mc->low_battery_since_ms &&
            now_ms - mc->low_battery_since_ms >= mc->cfg.low_battery_confirm_ms) {
            mc->low_battery_latched = 1;
        }
    } else {
        mc->low_battery_since_ms = 0;
    }
}

static int detect_ground_crash(MissionController *mc, uint64_t now_ms,
                               float cos_tilt, float height_m, int range_fresh,
                               int allow_flat_ground)
{
    int inverted = cos_tilt < 0.25f;
    int sideways_low = cos_tilt < 0.70f && (!range_fresh || height_m < 0.16f);
    int flat_ground = allow_flat_ground && range_fresh && height_m < 0.09f &&
                      fabsf(mc->vertical_speed_m_s) < 0.18f;

    if (inverted) {
        if (!mc->inverted_since_ms) mc->inverted_since_ms = now_ms;
    } else {
        mc->inverted_since_ms = 0;
    }
    if (sideways_low) {
        if (!mc->ground_crash_since_ms) mc->ground_crash_since_ms = now_ms;
    } else {
        mc->ground_crash_since_ms = 0;
    }
    if (flat_ground) {
        if (!mc->low_height_since_ms) mc->low_height_since_ms = now_ms;
    } else {
        mc->low_height_since_ms = 0;
    }
    if (mc->inverted_since_ms && now_ms - mc->inverted_since_ms >= 220) return 1;
    if (mc->ground_crash_since_ms && now_ms - mc->ground_crash_since_ms >= 350) return 1;
    if (mc->low_height_since_ms && now_ms - mc->low_height_since_ms >= 400) return 1;
    return 0;
}

static void pack_action_output(MissionOutput *out, float thrust_n, const float rates[3],
                               uint8_t fc_mode, int bypass_box,
                               MissionState state, const char *reason)
{
    out->rc_valid = 1;
    out->use_raw_sticks = 0;
    out->action[0] = clipf(2.0f * thrust_n / FLIGHT_MAX_THRUST_N - 1.0f, -1.0f, 1.0f);
    for (int i = 0; i < 3; ++i)
        out->action[i + 1] = clipf(rates[i] / FLIGHT_MAX_RATE_RAD_S, -1.0f, 1.0f);
    out->fc_mode = fc_mode;
    out->bypass_vision_safety_box = bypass_box;
    out->state = state;
    out->reason = reason;
}

static void pack_raw_output(MissionOutput *out, uint16_t roll, uint16_t pitch,
                            uint16_t yaw, uint16_t throttle, uint8_t fc_mode,
                            MissionState state, const char *reason)
{
    out->rc_valid = 1;
    out->use_raw_sticks = 1;
    out->raw_semantic_rc[0] = roll;
    out->raw_semantic_rc[1] = pitch;
    out->raw_semantic_rc[2] = yaw;
    out->raw_semantic_rc[3] = throttle;
    out->action[0] = -1.0f;
    out->action[1] = out->action[2] = out->action[3] = 0.0f;
    out->fc_mode = fc_mode;
    out->bypass_vision_safety_box = 1;
    out->state = state;
    out->reason = reason;
}

static void begin_landing(MissionController *mc, uint64_t now_ms, const char *reason)
{
    mc->landing_hover_force_n = fmaxf(0.65f, FLIGHT_MASS_KG * (GRAVITY_M_S2 + mc->vertical_integral));
    mc->landing_settle_force_n = mc->landing_hover_force_n;
    mc->touchdown_since_ms = 0;
    mc->land_range_bad_since_ms = 0;
    mc->land_open_quiet_since_ms = 0;
    mc->height_target_m = mc->height_m;
    enter_state(mc, MISSION_LOW_BATTERY_LAND, now_ms, reason);
}

int mission_step(MissionController *mc, uint64_t now_ms,
                 const MspClient *msp, const Mtf02Sample *mtf,
                 unsigned mtf_alignment, float mtf_rotation_deg,
                 const MissionVisionInput *vision,
                 const float s55_action[4], int s55_valid,
                 MissionOutput *out)
{
    if (!mc || !msp || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->fc_mode = DRONE_FC_MODE_NORMAL;
    out->state = mc->state;
    out->reason = mc->reason ? mc->reason : "none";

    /* P0-4: Refuse mission operation if Betaflight 0x2F31 mission telemetry is absent or stale */
    const int mission_telem_fresh = msp->mission_supported && msp->last_mission_ms &&
                                    now_ms >= msp->last_mission_ms &&
                                    now_ms - msp->last_mission_ms <= 250;
    const int override_on = msp_mode_active(msp, 50);
    const int failsafe = msp_failsafe_active(msp);
    const int fc_armed = msp_mode_active(msp, 0) ||
                         (mission_telem_fresh && (msp->mission_fc_flags & DRONE_MISSION_FLAG_ARMED));
    const int fc_crashflip = mission_telem_fresh &&
                             (msp->mission_fc_flags & DRONE_MISSION_FLAG_CRASHFLIP_ACTIVE);
    const int fc_interlock = mission_telem_fresh &&
                             (msp->mission_fc_flags & DRONE_MISSION_FLAG_INTERLOCK_OK);
    const int human_engaged = override_on && !failsafe && mission_telem_fresh &&
                              (fc_armed || fc_interlock);

    if (!human_engaged || !msp->attitude_valid || !msp->imu_valid) {
        MissionConfig kept = mc->cfg;
        mission_reset(mc, &kept);
        out->rc_valid = 0;
        out->fc_mode = DRONE_FC_MODE_NORMAL;
        out->state = MISSION_IDLE;
        out->reason = !override_on ? "manual_control" :
                      failsafe ? "fc_failsafe" :
                      !mission_telem_fresh ? "fc_mission_telemetry_required" : "disarmed";
        return 0;
    }

    float step_dt = (mc->last_step_ms && now_ms > mc->last_step_ms) ?
                    clipf((now_ms - mc->last_step_ms) * 0.001f, 0.0f, 0.1f) : 0.0142857f;
    mc->last_step_ms = now_ms;

    float g_b[3];
    flight_gravity(msp->roll_deg, msp->pitch_deg, g_b);
    float cos_tilt = -g_b[2];
    float vertical_cos = cosf(msp->roll_deg * DEG_TO_RAD) * cosf(msp->pitch_deg * DEG_TO_RAD);
    int r_close_fresh = range_is_close_fresh(mtf, now_ms) && vertical_cos > 0.70f;

    update_vertical(mc, mtf, now_ms, msp, vertical_cos, step_dt);
    update_flow_velocity(mc, mtf, now_ms, msp, mtf_alignment, mtf_rotation_deg, vertical_cos, step_dt);
    update_battery_monitor(mc, msp, now_ms, step_dt);

    MissionVisionInput vis = {0};
    if (vision) vis = *vision;
    if (vis.camera_fault) mc->camera_fault_latched = 1;
    if (mc->camera_fault_latched) { vis.present = 0; vis.stable = 0; }
    if (vis.present && isfinite(vis.range_m) && vis.range_m > 0.05f) {
        mc->last_target_uv[0] = vis.uv[0];
        mc->last_target_uv[1] = vis.uv[1];
        mc->last_target_range_m = vis.range_m;
        mc->last_target_seen_ms = now_ms;
    }

    /* Entry from IDLE */
    if (mc->state == MISSION_IDLE) {
        mc->yaw_target_deg = msp->yaw_deg;
        mc->approach_yaw_deg = msp->yaw_deg;
        mc->world_pos_north_m = 0.0f;
        mc->world_pos_east_m = 0.0f;
        mc->hold_pos_north_m = 0.0f;
        mc->hold_pos_east_m = 0.0f;
        mc->vertical_integral = mc->hover_bias_valid ? mc->learned_hover_bias : 0.0f;
        mc->thrust_n = 0.0f;
        if (mc->low_battery_latched || mc->camera_fault_latched) {
            enter_state(mc, MISSION_LANDED_DONE, now_ms,
                        mc->camera_fault_latched ? "camera_fault_at_start" : "low_battery_at_start");
        } else if (cos_tilt < 0.70f) {
            enter_state(mc, MISSION_GROUND_RECOVER, now_ms, "inverted_at_start");
        } else if (mc->height_m >= 0.35f) {
            mc->thrust_n = FLIGHT_MASS_KG * GRAVITY_M_S2 / fmaxf(0.65f, cos_tilt);
            if (vis.stable) {
                ++mc->attack_attempts;
                mc->vis_vel_valid = 0;
                enter_state(mc, MISSION_APPROACH, now_ms, "airborne_target_locked");
            } else {
                mc->search_altitude_m = resolve_search_altitude(&mc->cfg);
                mc->height_target_m = (mc->cfg.search_altitude_m >= 0.25f)
                    ? mc->search_altitude_m
                    : clipf(mc->height_m, 0.72f, mc->cfg.takeoff_altitude_m);
                if (vis.present) {
                    mc->search_paused = 1;
                    mc->search_pause_since_ms = now_ms;
                }
                enter_state(mc, MISSION_SEARCH, now_ms, "airborne_search");
            }
        } else {
            mc->vertical_initialized = 0;
            mc->height_m = 0.035f;
            mc->height_target_m = mc->cfg.takeoff_altitude_m;
            enter_state(mc, MISSION_TAKEOFF, now_ms, "takeoff_start");
        }
    }

    /* Global low-battery OR camera-fault trigger for airborne mission states (P0-6) */
    if ((mc->low_battery_latched || mc->camera_fault_latched) &&
        mc->state != MISSION_LOW_BATTERY_LAND &&
        mc->state != MISSION_LANDED_DONE &&
        mc->state != MISSION_FAULT_DISARM &&
        mc->state != MISSION_GROUND_RECOVER &&
        mc->state != MISSION_TURTLE_PREP &&
        mc->state != MISSION_TURTLE_FLIP &&
        mc->state != MISSION_TURTLE_SETTLE) {
        if (mc->state == MISSION_TAKEOFF && mc->height_m < 0.14f) {
            enter_state(mc, MISSION_LANDED_DONE, now_ms,
                        mc->camera_fault_latched ? "camera_fault_ground_stop" : "low_battery_ground_stop");
        } else {
            mc->yaw_target_deg = msp->yaw_deg;
            begin_landing(mc, now_ms,
                          mc->camera_fault_latched ? "camera_fault_landing" : "low_battery_landing");
        }
    }

    /* Ground crash check for airborne states */
    if (mc->state == MISSION_SEARCH || mc->state == MISSION_APPROACH ||
        mc->state == MISSION_TERMINAL_RAM || mc->state == MISSION_IMPACT_RECOVER ||
        mc->state == MISSION_MISS_BRAKE || mc->state == MISSION_RETREAT) {
        int allow_flat = (mc->state == MISSION_IMPACT_RECOVER ||
                          (now_ms - mc->state_entered_ms >= 600));
        if (detect_ground_crash(mc, now_ms, cos_tilt, mc->height_m, r_close_fresh, allow_flat)) {
            mc->ground_crash_since_ms = mc->inverted_since_ms = mc->low_height_since_ms = 0;
            if (mc->state == MISSION_APPROACH || mc->state == MISSION_TERMINAL_RAM ||
                mc->state == MISSION_IMPACT_RECOVER) {
                mc->crashed_near_target = 1;
            }
            enter_state(mc, MISSION_GROUND_RECOVER, now_ms, "ground_crash_detected");
        }
    }

    float rates[3] = {0.0f, 0.0f, 0.0f};
    uint64_t elapsed = now_ms >= mc->state_entered_ms ? now_ms - mc->state_entered_ms : 0;

    switch (mc->state) {
    case MISSION_TAKEOFF: {
        if (!fc_armed || fc_crashflip) {
            mc->thrust_n = 0.0f;
            mc->state_entered_ms = now_ms;
            pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_NORMAL,
                            MISSION_TAKEOFF, "waiting_fc_arm");
            return 0;
        }
        if (mc->height_m >= 0.30f) mc->takeoff_failures = 0;

        /* P0: Never blind-climb at 1.8*mg into the ceiling if ToF is dead during takeoff!
         * Distinguish a totally disconnected MTF (abort before liftoff in 250 ms) from a
         * near-ground ToF blind zone (quality=0 below ~25 cm: allow liftoff past 1.15*mg,
         * then abort if valid range still hasn't appeared within 550 ms). */
        if (!r_close_fresh) {
            int mtf_absent = !mtf || !mtf->range_received_ms ||
                             now_ms < mtf->range_received_ms ||
                             now_ms - mtf->range_received_ms > MTF02_MAX_AGE_MS;
            int past_liftoff = mc->thrust_n >= 1.15f * FLIGHT_MASS_KG * GRAVITY_M_S2;
            if (mtf_absent || past_liftoff) {
                if (!mc->takeoff_tof_bad_since_ms) mc->takeoff_tof_bad_since_ms = now_ms;
                uint64_t limit_ms = mtf_absent ? 250 : 420;
                if (now_ms >= mc->takeoff_tof_bad_since_ms &&
                    now_ms - mc->takeoff_tof_bad_since_ms >= limit_ms) {
                    enter_state(mc, MISSION_FAULT_DISARM, now_ms, "takeoff_tof_missing");
                    pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                                    mc->state, mc->reason);
                    return 0;
                }
            }
        } else {
            mc->takeoff_tof_bad_since_ms = 0;
        }

        /* Check tip-over or failed liftoff during takeoff (P0-5: cap retries) */
        if (detect_ground_crash(mc, now_ms, cos_tilt, mc->height_m, r_close_fresh, 0) ||
            (elapsed > 2800 && mc->height_m < 0.14f)) {
            mc->ground_crash_since_ms = mc->inverted_since_ms = mc->low_height_since_ms = 0;
            ++mc->takeoff_failures;
            if (mc->takeoff_failures >= 2 && cos_tilt >= 0.70f) {
                enter_state(mc, MISSION_FAULT_DISARM, now_ms, "takeoff_liftoff_failed");
            } else {
                enter_state(mc, MISSION_GROUND_RECOVER, now_ms, "takeoff_tipover");
            }
            pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                            mc->state, mc->reason);
            return 0;
        }
        /* Early target acquisition during climb once safely above low stands
         * (after a crash near the target, require >=1.1 m runway so we back off first) */
        if (vis.stable && mc->height_m >= mc->cfg.min_attack_height_m &&
            (!mc->crashed_near_target || vis.range_m >= 1.10f)) {
            mc->crashed_near_target = 0;
            float rel[3];
            target_rel_level(vis.uv, vis.range_m, msp->roll_deg, msp->pitch_deg, rel);
            mc->last_target_z_m = clipf(mc->height_m + rel[2], 0.45f, 1.80f);
            mc->approach_yaw_deg = wrap_deg(msp->yaw_deg - atan2f(rel[1], fmaxf(rel[0], 0.2f)) * RAD_TO_DEG);
            mc->vis_vel_valid = 0;
            ++mc->attack_attempts;
            enter_state(mc, MISSION_APPROACH, now_ms, "takeoff_early_target_attack");
        } else if (mc->height_m >= mc->cfg.takeoff_altitude_m - 0.08f &&
                   fabsf(mc->vertical_speed_m_s) < 0.45f) {
            if (mc->crashed_near_target) {
                mc->crashed_near_target = 0;
                mc->retreat_target_dist_m = mc->cfg.hit_retreat_dist_m;
                mc->retreat_min_early_dist_m = 1.00f;
                mc->retreat_traveled_m = 0.0f;
                mc->retreat_height_m = mc->cfg.takeoff_altitude_m;
                mc->yaw_target_deg = mc->approach_yaw_deg;
                enter_state(mc, MISSION_RETREAT, now_ms, "post_crash_standoff_retreat");
            } else {
                mc->height_target_m = mc->cfg.takeoff_altitude_m;
                /* Slightly below nominal 1.0 m target keeps target comfortably inside +14 deg camera VFOV */
                mc->search_altitude_m = resolve_search_altitude(&mc->cfg);
                mc->yaw_target_deg = msp->yaw_deg;
                mc->hold_pos_north_m = 0.0f;
                mc->hold_pos_east_m = 0.0f;
                mc->search_paused = 0;
                mc->search_swept_deg = 0.0f;
                enter_state(mc, MISSION_SEARCH, now_ms, "takeoff_complete_search");
            }
        }

        if (mc->state == MISSION_TAKEOFF) {
            float thrust;
            float att_kp = 5.0f;
            float yaw_rate = 0.0f;
            if (mc->height_m < 0.14f) {
                /* P0-5: Adaptive ramp up to 1.80*mg handles +15% mass / -15% thrust DR cleanly,
                 * while soft ground attitude gain prevents AirMode floor hopping. */
                float flim = force_limit_for_battery(msp);
                float lift_force = fminf(flim, 1.80f * FLIGHT_MASS_KG * GRAVITY_M_S2);
                mc->thrust_n = clipf(mc->thrust_n + 2.35f * step_dt, 0.0f, lift_force);
                thrust = mc->thrust_n;
                att_kp = 2.0f;
                yaw_rate = 0.0f;
            } else {
                float target_vz = clipf(1.8f * (mc->cfg.takeoff_altitude_m - mc->height_m), -0.4f, 0.70f);
                thrust = compute_vertical_thrust(mc, msp, target_vz, vertical_cos, step_dt, 1);
                yaw_rate = -2.5f * wrap_deg(mc->yaw_target_deg - msp->yaw_deg) * DEG_TO_RAD -
                           0.30f * msp->rates_rad_s[2];
            }
            float target_pitch = 0.0f, target_roll = 0.0f;
            if (mc->flow_valid && mc->height_m >= 0.18f) {
                float a_fwd = clipf(-2.0f * mc->vel_fwd_m_s, -1.5f, 1.5f);
                float a_left = clipf(-2.0f * mc->vel_left_m_s, -1.5f, 1.5f);
                target_pitch = clipf(atan2f(a_fwd, GRAVITY_M_S2), -0.14f, 0.14f);
                target_roll = clipf(atan2f(-a_left, GRAVITY_M_S2), -0.14f, 0.14f);
            }
            attitude_to_rates(msp, now_ms, target_roll, target_pitch, yaw_rate, att_kp, 0.30f, 2.0f, rates);
            pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                               MISSION_TAKEOFF, "takeoff_climbing");
            return 0;
        }
        break;
    }

    case MISSION_SEARCH: {
        if (vis.stable) {
            float rel[3];
            target_rel_level(vis.uv, vis.range_m, msp->roll_deg, msp->pitch_deg, rel);
            mc->last_target_z_m = clipf(mc->height_m + rel[2], 0.45f, 1.80f);
            mc->approach_yaw_deg = wrap_deg(msp->yaw_deg - atan2f(rel[1], fmaxf(rel[0], 0.2f)) * RAD_TO_DEG);
            mc->vis_vel_valid = 0;
            ++mc->attack_attempts;
            enter_state(mc, MISSION_APPROACH, now_ms, "search_target_locked");
            break;
        }
        /* Pause yaw sweep on any valid detection and center yaw smoothly
         * so 5-frame/160 ms stability locks cleanly on the first pass */
        if (vis.present) {
            float rel[3];
            target_rel_level(vis.uv, isfinite(vis.range_m) && vis.range_m > 0.1f ? vis.range_m : 2.0f,
                             msp->roll_deg, msp->pitch_deg, rel);
            float bearing_left_deg = atan2f(rel[1], fmaxf(rel[0], 0.2f)) * RAD_TO_DEG;
            mc->search_paused = 1;
            mc->search_pause_since_ms = now_ms;
            mc->yaw_target_deg = wrap_deg(msp->yaw_deg - bearing_left_deg);
        } else if (mc->search_paused && now_ms - mc->search_pause_since_ms >= 420) {
            mc->search_paused = 0;
        }

        if (!mc->search_paused && mc->cfg.search_yaw_rate_deg_s > 0.0f) {
            /* Gentle 50 deg/s when optical flow is active (sharp flow & low yaw torque);
             * brisker 68 deg/s when totally blind on a dark floor to spot target before drifting. */
            float yaw_deg_s = mc->flow_valid ? mc->cfg.search_yaw_rate_deg_s :
                              fmaxf(mc->cfg.search_yaw_rate_deg_s, 68.0f);
            float dyaw = yaw_deg_s * step_dt;
            mc->yaw_target_deg = wrap_deg(mc->yaw_target_deg + dyaw);
            mc->search_swept_deg += dyaw;
            if (mc->search_swept_deg >= 370.0f) {
                mc->search_swept_deg = 0.0f;
                if (mc->cfg.search_altitude_m >= 0.25f) {
                    mc->search_altitude_m = resolve_search_altitude(&mc->cfg);
                } else {
                    mc->search_altitude_m = (mc->search_altitude_m > 0.90f) ? 0.65f :
                                            (mc->search_altitude_m < 0.75f) ? 0.84f : 1.05f;
                }
            }
        }
        float search_z = mc->search_altitude_m >= 0.25f ? mc->search_altitude_m : mc->cfg.takeoff_altitude_m;
        float target_vz = clipf(2.0f * (search_z - mc->height_m), -0.55f, 0.65f);
        float thrust = compute_vertical_thrust(mc, msp, target_vz, vertical_cos, step_dt, 1);

        float target_pitch = 0.0f, target_roll = 0.0f;
        int flow_grace = !mc->flow_valid && mc->last_flow_ms && now_ms >= mc->last_flow_ms &&
                         (now_ms - mc->last_flow_ms) < 300;
        if (mc->flow_valid || flow_grace) {
            float conf = mc->flow_valid ? mc->flow_confidence : 0.65f;
            float an = -1.2f * conf * mc->hold_pos_north_m - 2.4f * conf * mc->vel_north_m_s;
            float ae = -1.2f * conf * mc->hold_pos_east_m - 2.4f * conf * mc->vel_east_m_s;
            float yaw = msp->yaw_deg * DEG_TO_RAD, cy = cosf(yaw), sy = sinf(yaw);
            float a_fwd_pd = cy * an + sy * ae;
            float a_left_pd = sy * an - cy * ae;
            /* Learn body-fixed CG/roll/pitch trim in the rotating body frame so
             * yaw-sweeping does not spin a constant bias into an orbital drift! */
            if (mc->flow_valid && mc->last_flow_quality >= FLOW_MIN_QUALITY_ENTER &&
                step_dt > 0.0f && step_dt <= 0.1f && hypotf(a_fwd_pd, a_left_pd) < 1.35f) {
                float pos_fwd = cy * mc->hold_pos_north_m + sy * mc->hold_pos_east_m;
                float pos_left = sy * mc->hold_pos_north_m - cy * mc->hold_pos_east_m;
                float ki_body = 0.55f * conf;
                mc->search_trim_fwd_m_s2 = clipf(
                    mc->search_trim_fwd_m_s2 - ki_body * (mc->vel_fwd_m_s + 0.5f * pos_fwd) * step_dt,
                    -0.85f, 0.85f);
                mc->search_trim_left_m_s2 = clipf(
                    mc->search_trim_left_m_s2 - ki_body * (mc->vel_left_m_s + 0.5f * pos_left) * step_dt,
                    -0.85f, 0.85f);
                mc->lateral_trim_m_s2 = mc->search_trim_left_m_s2;
            }
            float a_fwd = a_fwd_pd + mc->search_trim_fwd_m_s2;
            float a_left = a_left_pd + mc->search_trim_left_m_s2;
            float mag = hypotf(a_fwd, a_left);
            if (mag > 1.5f) { a_fwd *= 1.5f / mag; a_left *= 1.5f / mag; }
            target_pitch = clipf(atan2f(a_fwd, GRAVITY_M_S2), -0.17f, 0.17f);
            target_roll = clipf(atan2f(-a_left, GRAVITY_M_S2), -0.17f, 0.17f);
        } else {
            /* Gentle trim decay during prolonged flow outage retains brief bias rejection */
            float tdec = step_dt > 0.0f ? expf(-step_dt / 1.5f) : 1.0f;
            mc->search_trim_fwd_m_s2 *= tdec;
            mc->search_trim_left_m_s2 *= tdec;
            target_pitch = clipf(atan2f(mc->search_trim_fwd_m_s2, GRAVITY_M_S2), -0.10f, 0.10f);
            target_roll = clipf(atan2f(-mc->search_trim_left_m_s2, GRAVITY_M_S2), -0.10f, 0.10f);
        }
        float yaw_rate = clipf(-2.5f * wrap_deg(mc->yaw_target_deg - msp->yaw_deg) * DEG_TO_RAD -
                               0.25f * msp->rates_rad_s[2], -1.4f, 1.4f);
        attitude_to_rates(msp, now_ms, target_roll, target_pitch, yaw_rate, 3.8f, 0.09f, 1.6f, rates);
        pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                           MISSION_SEARCH, mc->search_paused ? "search_confirming" : "search_yaw_360");
        return 0;
    }

    case MISSION_APPROACH:
    case MISSION_TERMINAL_RAM:
        break;

    case MISSION_IMPACT_RECOVER: {
        float tilt_deg = acosf(clipf(cos_tilt, -1.0f, 1.0f)) * RAD_TO_DEG;
        float gyro_norm = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                                msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                                msp->rates_rad_s[2] * msp->rates_rad_s[2]);
        if ((elapsed >= 260 && tilt_deg < 14.0f && gyro_norm < 0.90f &&
             fabsf(mc->vertical_speed_m_s) < 0.50f && mc->height_m >= 0.30f) ||
            (elapsed >= 1200 && tilt_deg < 22.0f && mc->height_m >= 0.25f)) {
            mc->retreat_target_dist_m = mc->cfg.hit_retreat_dist_m;
            mc->retreat_min_early_dist_m = 1.05f;
            mc->retreat_traveled_m = 0.0f;
            mc->retreat_height_m = mc->cfg.takeoff_altitude_m;
            mc->yaw_target_deg = mc->approach_yaw_deg;
            enter_state(mc, MISSION_RETREAT, now_ms, "impact_stabilized_retreat");
            break;
        }
        float recover_alt = clipf(mc->height_m, 0.78f, 1.20f);
        float target_vz = clipf(1.6f * (recover_alt - mc->height_m), -0.45f, 0.35f);
        float thrust = compute_vertical_thrust(mc, msp, target_vz, vertical_cos, step_dt, 0);
        float target_pitch = 0.0f, target_roll = 0.0f;
        if (tilt_deg < 22.0f && mc->flow_valid) {
            float a_fwd = clipf(-2.6f * mc->vel_fwd_m_s, -2.5f, 2.5f);
            float a_left = clipf(-2.6f * mc->vel_left_m_s, -2.5f, 2.5f);
            target_pitch = clipf(atan2f(a_fwd, GRAVITY_M_S2), -0.22f, 0.22f);
            target_roll = clipf(atan2f(-a_left, GRAVITY_M_S2), -0.22f, 0.22f);
        }
        float roll_rate = clipf(7.0f * (target_roll + g_b[1]) - 0.35f * msp->rates_rad_s[0], -5.0f, 5.0f);
        float pitch_rate = clipf(7.0f * (target_pitch - g_b[0]) - 0.35f * msp->rates_rad_s[1], -5.0f, 5.0f);
        /* Begin slewing yaw gently back toward approach_yaw while recovering */
        float yaw_rate = clipf(-2.0f * wrap_deg(mc->approach_yaw_deg - msp->yaw_deg) * DEG_TO_RAD -
                               0.45f * msp->rates_rad_s[2], -2.2f, 2.2f);
        rates[0] = roll_rate;
        rates[1] = pitch_rate;
        rates[2] = yaw_rate;
        pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                           MISSION_IMPACT_RECOVER, "impact_stabilizing");
        return 0;
    }

    case MISSION_MISS_BRAKE: {
        float hspeed = hypotf(mc->vel_fwd_m_s, mc->vel_left_m_s);
        if ((elapsed >= 220 && mc->flow_valid && hspeed < 0.25f) || elapsed >= 850) {
            mc->retreat_target_dist_m = mc->cfg.miss_retreat_dist_m;
            mc->retreat_min_early_dist_m = 1.25f;
            mc->retreat_traveled_m = 0.0f;
            mc->retreat_height_m = clipf(mc->last_target_z_m + mc->cfg.miss_retreat_alt_boost_m,
                                         1.00f, 1.45f);
            mc->yaw_target_deg = mc->approach_yaw_deg;
            enter_state(mc, MISSION_RETREAT, now_ms, "miss_braked_retreat");
            break;
        }
        float climb_z = clipf(mc->last_target_z_m + mc->cfg.miss_retreat_alt_boost_m, 1.00f, 1.45f);
        float target_vz = clipf(2.2f * (climb_z - mc->height_m), -0.45f, 0.70f);
        float thrust = compute_vertical_thrust(mc, msp, target_vz, vertical_cos, step_dt, 1);
        float target_pitch = -0.16f;
        float target_roll = 0.0f;
        if (mc->flow_valid) {
            float a_fwd = clipf(-3.2f * mc->vel_fwd_m_s, -3.5f, 3.5f);
            float a_left = clipf(-2.8f * mc->vel_left_m_s, -2.8f, 2.8f);
            target_pitch = clipf(atan2f(a_fwd, GRAVITY_M_S2), -0.34f, 0.34f);
            target_roll = clipf(atan2f(-a_left, GRAVITY_M_S2), -0.30f, 0.30f);
        }
        float yaw_rate = -2.5f * wrap_deg(mc->approach_yaw_deg - msp->yaw_deg) * DEG_TO_RAD -
                         0.30f * msp->rates_rad_s[2];
        attitude_to_rates(msp, now_ms, target_roll, target_pitch, yaw_rate, 5.5f, 0.30f, 3.0f, rates);
        pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                           MISSION_MISS_BRAKE, "miss_braking");
        return 0;
    }

    case MISSION_RETREAT: {
        /* P1-4: Project retreat velocity into the incoming approach_yaw direction!
         * If yaw spun > 55 deg on impact, brake & realign yaw FIRST so we never
         * fly backward into the target board! */
        float yaw_err_deg = wrap_deg(mc->approach_yaw_deg - msp->yaw_deg);
        float yaw_err_rad = yaw_err_deg * DEG_TO_RAD;
        int yaw_aligned = fabsf(yaw_err_deg) <= 55.0f;

        if (!mc->flow_valid) {
            /* Keep dark-floor open-loop retreat compact so blind drift cannot hit indoor walls */
            if (mc->retreat_target_dist_m > 1.00f) mc->retreat_target_dist_m = 1.00f;
            if (mc->retreat_min_early_dist_m > 0.80f) mc->retreat_min_early_dist_m = 0.80f;
        }
        if (mc->flow_valid) {
            float ay = mc->approach_yaw_deg * DEG_TO_RAD;
            float v_along_approach = cosf(ay) * mc->vel_north_m_s + sinf(ay) * mc->vel_east_m_s;
            if (v_along_approach < 0.0f) mc->retreat_traveled_m += (-v_along_approach) * step_dt;
        } else if (yaw_aligned) {
            mc->retreat_traveled_m += 0.72f * mc->cfg.retreat_speed_m_s * step_dt;
        }

        /* P1-4: Indoor rear-wall geofence — do not back more than max_retreat_behind_origin_m
         * behind the takeoff origin along -approach_yaw when flow position is known! */
        int near_rear_boundary = 0;
        if (mc->flow_valid) {
            float ay = mc->approach_yaw_deg * DEG_TO_RAD;
            float pos_along_approach = cosf(ay) * mc->world_pos_north_m + sinf(ay) * mc->world_pos_east_m;
            if (pos_along_approach <= -mc->cfg.max_retreat_behind_origin_m)
                near_rear_boundary = 1;
        }

        if ((mc->retreat_traveled_m >= mc->retreat_min_early_dist_m || near_rear_boundary) &&
            vis.stable && vis.range_m >= 1.00f && yaw_aligned) {
            float rel[3];
            target_rel_level(vis.uv, vis.range_m, msp->roll_deg, msp->pitch_deg, rel);
            mc->last_target_z_m = clipf(mc->height_m + rel[2], 0.45f, 1.80f);
            mc->approach_yaw_deg = wrap_deg(msp->yaw_deg - atan2f(rel[1], fmaxf(rel[0], 0.2f)) * RAD_TO_DEG);
            mc->vis_vel_valid = 0;
            ++mc->attack_attempts;
            enter_state(mc, MISSION_APPROACH, now_ms, "retreat_reacquired_target");
            break;
        }
        if (mc->retreat_traveled_m >= mc->retreat_target_dist_m || near_rear_boundary || elapsed >= 3600) {
            mc->hold_pos_north_m = 0.0f;
            mc->hold_pos_east_m = 0.0f;
            mc->yaw_target_deg = msp->yaw_deg;
            mc->search_altitude_m = (mc->cfg.search_altitude_m >= 0.25f)
                ? resolve_search_altitude(&mc->cfg)
                : mc->cfg.takeoff_altitude_m;
            mc->search_paused = 0;
            mc->search_swept_deg = 0.0f;
            if (vis.stable && vis.range_m >= 0.90f) {
                mc->vis_vel_valid = 0;
                ++mc->attack_attempts;
                enter_state(mc, MISSION_APPROACH, now_ms, "retreat_done_attack");
            } else {
                enter_state(mc, MISSION_SEARCH, now_ms,
                            near_rear_boundary ? "retreat_geofence_search" : "retreat_done_search");
            }
            break;
        }

        float target_vz = clipf(2.0f * (mc->retreat_height_m - mc->height_m), -0.50f, 0.65f);
        float thrust = compute_vertical_thrust(mc, msp, target_vz, vertical_cos, step_dt, 1);

        /* Desired body-level velocity along -approach_yaw (or 0 while slewing back from large yaw spin).
         * With CW yaw_deg and body_left = [sin(yaw), -cos(yaw)], projecting -v_ret*[cos(ay), sin(ay)]
         * onto body_left gives +v_ret * sin(ay - yaw) = +v_ret * sin(yaw_err_rad). */
        float v_ret = yaw_aligned ? mc->cfg.retreat_speed_m_s : 0.0f;
        float v_fwd_des = -v_ret * cosf(yaw_err_rad);
        float v_left_des = v_ret * sinf(yaw_err_rad);
        float a_fwd, a_left;
        if (mc->flow_valid) {
            a_fwd = clipf(2.5f * (v_fwd_des - mc->vel_fwd_m_s) + DRAG_C1_NOMINAL * v_fwd_des, -2.5f, 2.5f);
            a_left = clipf(2.5f * (v_left_des - mc->vel_left_m_s) + DRAG_C1_NOMINAL * v_left_des, -2.2f, 2.2f);
        } else if (yaw_aligned && mc->retreat_traveled_m >= mc->retreat_target_dist_m - 0.24f) {
            /* Dark-floor open-loop end-of-retreat counter-brake opposes (v_fwd_des, v_left_des) */
            a_fwd = 0.85f * cosf(yaw_err_rad);
            a_left = -0.85f * sinf(yaw_err_rad) + 0.80f * mc->lateral_trim_m_s2;
        } else {
            a_fwd = DRAG_C1_NOMINAL * v_fwd_des * 1.05f;
            a_left = DRAG_C1_NOMINAL * v_left_des * 1.05f + 0.80f * mc->lateral_trim_m_s2;
        }
        float target_pitch = clipf(atan2f(a_fwd, GRAVITY_M_S2), -0.22f, 0.22f);
        float target_roll = clipf(atan2f(-a_left, GRAVITY_M_S2), -0.20f, 0.20f);
        float yaw_rate = clipf(-2.8f * yaw_err_rad - 0.30f * msp->rates_rad_s[2], -2.5f, 2.5f);
        attitude_to_rates(msp, now_ms, target_roll, target_pitch, yaw_rate, 5.0f, 0.30f, 2.4f, rates);
        pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                           MISSION_RETREAT,
                           !yaw_aligned ? "retreat_realigning_yaw" :
                           mc->last_impact_succeeded ? "retreat_after_hit" : "retreat_after_miss");
        return 0;
    }

    case MISSION_GROUND_RECOVER: {
        /* P1-6: Wait >= 850 ms of CONTINUOUS quiet (gyro < 0.22 rad/s) so Betaflight Mahony
         * AHRS completes its 250 ms quiet detection + 500 ms high-gain convergence! */
        float gyro_norm = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                                msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                                msp->rates_rad_s[2] * msp->rates_rad_s[2]);
        if (mc->low_battery_latched || mc->camera_fault_latched) {
            enter_state(mc, MISSION_LANDED_DONE, now_ms, "ground_abort_done");
            pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                            mc->state, mc->reason);
            return 0;
        }
        if (gyro_norm < 0.22f) {
            if (!mc->ground_quiet_since_ms) mc->ground_quiet_since_ms = now_ms;
        } else {
            mc->ground_quiet_since_ms = 0;
        }
        uint64_t quiet_ms = mc->ground_quiet_since_ms && now_ms >= mc->ground_quiet_since_ms ?
                            now_ms - mc->ground_quiet_since_ms : 0;
        if (quiet_ms >= 850) {
            if (cos_tilt >= 0.85f) {
                int ahrs_level = (fabsf(msp->roll_deg) < 4.5f && fabsf(msp->pitch_deg) < 4.5f);
                if (!ahrs_level && quiet_ms < 1800) {
                    pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                                    MISSION_GROUND_RECOVER, "ground_ahrs_converging");
                    return 0;
                }
                mc->turtle_attempts = 0;
                mc->yaw_target_deg = msp->yaw_deg;
                mc->vertical_initialized = 0;
                mc->height_m = 0.035f;
                mc->vertical_speed_m_s = 0.0f;
                mc->height_target_m = mc->cfg.takeoff_altitude_m;
                mc->thrust_n = 0.0f;
                enter_state(mc, MISSION_TAKEOFF, now_ms, "ground_upright_retakeoff");
                pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_NORMAL,
                                mc->state, mc->reason);
                return 0;
            }
            if (mc->turtle_attempts >= mc->cfg.max_turtle_attempts) {
                enter_state(mc, MISSION_FAULT_DISARM, now_ms, "turtle_attempts_exhausted");
                pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                                mc->state, mc->reason);
                return 0;
            }
            ++mc->turtle_attempts;
            ++mc->total_turtle_flips;
            /* Select pitch vs roll axis from body gravity vector so a nose-down
             * or nose-up (~80 deg pitch) crash rights directly instead of spinning
             * around the vertical body X axis in gimbal lock. */
            if (fabsf(g_b[0]) > fabsf(g_b[1]) + 0.20f) {
                mc->turtle_use_pitch = 1;
                int natural_dir = (g_b[0] >= 0.0f) ? -1 : 1;
                mc->turtle_direction = (mc->turtle_attempts % 2 == 1) ? natural_dir : -natural_dir;
            } else {
                mc->turtle_use_pitch = (mc->turtle_attempts >= 3) ? 1 : 0;
                if (mc->turtle_use_pitch) {
                    mc->turtle_direction = (g_b[0] >= 0.0f) ? -1 : 1;
                } else if (mc->turtle_attempts == 1) {
                    mc->turtle_direction = (g_b[1] >= 0.0f) ? 1 : -1;
                } else {
                    mc->turtle_direction = -mc->turtle_direction;
                }
            }
            enter_state(mc, MISSION_TURTLE_PREP, now_ms, "turtle_mode_engaging");
            pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_CRASHFLIP,
                            mc->state, mc->reason);
            return 0;
        }
        pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                        MISSION_GROUND_RECOVER, "ground_ahrs_settling");
        return 0;
    }

    case MISSION_TURTLE_PREP: {
        if (fc_crashflip && fc_armed) {
            mc->turtle_flip_started_ms = now_ms;
            mc->turtle_entry_cos_tilt = cos_tilt;
            enter_state(mc, MISSION_TURTLE_FLIP, now_ms, "turtle_flipping");
        } else if (elapsed >= 1500) {
            enter_state(mc, MISSION_GROUND_RECOVER, now_ms, "turtle_prep_timeout");
        }
        pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_CRASHFLIP,
                        mc->state, mc->reason);
        return 0;
    }

    case MISSION_TURTLE_FLIP: {
        /* Early inertial cutoff prevents 110 g over-flip when inverted (entry cos_tilt < 0).
         * If leaning on its side (0 <= entry cos_tilt < 0.85), allow a short nudge pulse
         * (>= 60 ms) and cut off once nearly upright (cos_tilt >= 0.72) instead of 0 ms lockout. */
        float roll_rate_abs = fabsf(msp->rates_rad_s[0]);
        float pitch_rate_abs = fabsf(msp->rates_rad_s[1]);
        float flip_rate = mc->turtle_use_pitch ? pitch_rate_abs : roll_rate_abs;
        int flip_committed = 0;
        if (mc->turtle_entry_cos_tilt < 0.0f) {
            flip_committed = (cos_tilt >= 0.12f) || (cos_tilt >= -0.25f && flip_rate >= 5.5f);
        } else {
            flip_committed = (elapsed >= 60) &&
                             (cos_tilt >= 0.72f || (cos_tilt >= mc->turtle_entry_cos_tilt + 0.25f && flip_rate >= 3.5f));
        }
        if (flip_committed || elapsed >= mc->cfg.turtle_pulse_ms) {
            enter_state(mc, MISSION_TURTLE_SETTLE, now_ms,
                        flip_committed ? "turtle_inertial_cutoff" : "turtle_pulse_done");
            pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                            mc->state, mc->reason);
            return 0;
        }
        /* Progressive stick deflection: gentle on attempt 1 (0.48), escalate on retry (0.62 -> 0.76) */
        float defl = clipf(mc->cfg.turtle_stick_deflection + 0.14f * (float)(mc->turtle_attempts - 1),
                           0.38f, 0.82f);
        int delta = (int)(defl * 500.0f) * mc->turtle_direction;
        uint16_t roll_rc = 1500, pitch_rc = 1500;
        if (!mc->turtle_use_pitch) roll_rc = (uint16_t)(1500 + delta);
        else pitch_rc = (uint16_t)(1500 + delta);
        pack_raw_output(out, roll_rc, pitch_rc, 1500, 1000, DRONE_FC_MODE_CRASHFLIP,
                        MISSION_TURTLE_FLIP, "turtle_flip_burst");
        return 0;
    }

    case MISSION_TURTLE_SETTLE: {
        /* P1-6: Require >= 850 ms of CONTINUOUS quiet (gyro < 0.22 rad/s) so Mahony AHRS
         * finishes its 250 ms quiet + 500 ms high-gain convergence after the flip! */
        float gyro_norm = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                                msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                                msp->rates_rad_s[2] * msp->rates_rad_s[2]);
        if (gyro_norm < 0.22f) {
            if (!mc->ground_quiet_since_ms) mc->ground_quiet_since_ms = now_ms;
        } else {
            mc->ground_quiet_since_ms = 0;
        }
        uint64_t quiet_ms = mc->ground_quiet_since_ms && now_ms >= mc->ground_quiet_since_ms ?
                            now_ms - mc->ground_quiet_since_ms : 0;
        if (quiet_ms >= 850) {
            if (cos_tilt >= 0.85f) {
                int ahrs_level = (fabsf(msp->roll_deg) < 4.5f && fabsf(msp->pitch_deg) < 4.5f);
                if (!ahrs_level && quiet_ms < 1800) {
                    pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                                    MISSION_TURTLE_SETTLE, "turtle_ahrs_converging");
                    return 0;
                }
                mc->turtle_attempts = 0;
                mc->yaw_target_deg = msp->yaw_deg;
                mc->vertical_initialized = 0;
                mc->height_m = 0.035f;
                mc->vertical_speed_m_s = 0.0f;
                mc->height_target_m = mc->cfg.takeoff_altitude_m;
                mc->thrust_n = 0.0f;
                enter_state(mc, MISSION_TAKEOFF, now_ms, "turtle_success_retakeoff");
                pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_NORMAL,
                                mc->state, mc->reason);
                return 0;
            }
            enter_state(mc, MISSION_GROUND_RECOVER, now_ms, "turtle_retry");
        }
        pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                        MISSION_TURTLE_SETTLE, "turtle_ahrs_settling");
        return 0;
    }

    case MISSION_LOW_BATTERY_LAND: {
        int tof_ok = r_close_fresh;
        if (!tof_ok) {
            if (!mc->land_range_bad_since_ms) mc->land_range_bad_since_ms = now_ms;
        } else {
            mc->land_range_bad_since_ms = 0;
            mc->land_open_quiet_since_ms = 0;
        }
        int open_loop_descent = mc->land_range_bad_since_ms &&
                                (now_ms - mc->land_range_bad_since_ms >= 350);

        float thrust;
        if (open_loop_descent) {
            /* P0-7: Open-loop bounded descent fallback when ToF drops out near ground */
            float open_s = (now_ms - mc->land_range_bad_since_ms) * 0.001f;
            float blend = clipf(open_s / 1.5f, 0.0f, 1.0f);
            float flim = force_limit_for_battery(msp);
            float wanted = clipf(mc->landing_hover_force_n * (1.0f - 0.12f * blend) / fmaxf(0.65f, vertical_cos),
                                 0.0f, flim);
            mc->thrust_n = step_dt > 0.0f ?
                           clipf(wanted, mc->thrust_n - 2.0f * step_dt, mc->thrust_n + 2.0f * step_dt) : wanted;
            thrust = mc->thrust_n;
        } else {
            float descend_rate = mc->height_m < 0.22f ? 0.14f : 0.30f;
            mc->height_target_m = fmaxf(0.0f, fminf(mc->height_target_m, mc->height_m + 0.05f) -
                                        descend_rate * step_dt);
            float target_vz = clipf(2.2f * (mc->height_target_m - mc->height_m), -descend_rate, -0.05f);
            thrust = compute_vertical_thrust(mc, msp, target_vz, vertical_cos, step_dt, 1);
        }

        float gyro_norm = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                                msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                                msp->rates_rad_s[2] * msp->rates_rad_s[2]);
        int close_tof = tof_ok && mc->height_m <= 0.09f &&
                        fabsf(mc->vertical_speed_m_s) < 0.30f &&
                        gyro_norm < 0.50f && elapsed >= 450;
        /* Open-loop ground contact: sustained quiet attitude + 1g accel after >=1.2 s open descent */
        int close_open = 0;
        if (open_loop_descent && (now_ms - mc->land_range_bad_since_ms >= 1200)) {
            float acc_z_err = fabsf(msp->mission_accel_g[2] - 1.0f);
            int quiet = gyro_norm < 0.35f && acc_z_err < 0.18f;
            if (quiet) {
                if (!mc->land_open_quiet_since_ms) mc->land_open_quiet_since_ms = now_ms;
                if (now_ms - mc->land_open_quiet_since_ms >= 800) close_open = 1;
            } else {
                mc->land_open_quiet_since_ms = 0;
            }
            if (now_ms - mc->land_range_bad_since_ms >= 6500) close_open = 1;
        }

        if (close_tof || close_open) {
            if (!mc->touchdown_since_ms) mc->touchdown_since_ms = now_ms;
            if (now_ms - mc->touchdown_since_ms >= 350) {
                mc->landing_settle_force_n = fmaxf(0.0f, mc->landing_settle_force_n - 1.5f * step_dt);
                thrust = fminf(thrust, mc->landing_settle_force_n);
                if (mc->landing_settle_force_n <= 0.30f * mc->landing_hover_force_n ||
                    (close_tof && mc->thrust_n <= 0.45f * mc->landing_hover_force_n)) {
                    mc->landed = 1;
                    enter_state(mc, MISSION_LANDED_DONE, now_ms,
                                mc->camera_fault_latched ? "camera_fault_landed" : "low_battery_landed");
                    pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                                    mc->state, mc->reason);
                    return 0;
                }
            }
        } else {
            mc->touchdown_since_ms = 0;
            mc->landing_settle_force_n = mc->landing_hover_force_n;
        }
        float target_pitch = 0.0f, target_roll = 0.0f;
        if (mc->flow_valid && mc->height_m > 0.12f) {
            float a_fwd = clipf(-2.2f * mc->vel_fwd_m_s, -1.2f, 1.2f);
            float a_left = clipf(-2.2f * mc->vel_left_m_s, -1.2f, 1.2f);
            target_pitch = clipf(atan2f(a_fwd, GRAVITY_M_S2), -0.14f, 0.14f);
            target_roll = clipf(atan2f(-a_left, GRAVITY_M_S2), -0.14f, 0.14f);
        }
        float yaw_rate = -2.0f * wrap_deg(mc->yaw_target_deg - msp->yaw_deg) * DEG_TO_RAD -
                         0.30f * msp->rates_rad_s[2];
        attitude_to_rates(msp, now_ms, target_roll, target_pitch, yaw_rate, 4.5f, 0.30f, 1.5f, rates);
        pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                           MISSION_LOW_BATTERY_LAND,
                           open_loop_descent ? "landing_open_loop_tof_lost" :
                           mc->camera_fault_latched ? "camera_fault_descending" : "low_battery_descending");
        return 0;
    }

    case MISSION_LANDED_DONE:
    case MISSION_FAULT_DISARM:
        pack_raw_output(out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                        mc->state, mc->reason);
        return 0;

    default:
        break;
    }

    /* Shared handling for APPROACH and TERMINAL_RAM */
    elapsed = now_ms >= mc->state_entered_ms ? now_ms - mc->state_entered_ms : 0;
    if (mc->state == MISSION_APPROACH) {
        /* P0-3: Only check impact in APPROACH once close (<= 0.50 m) to prevent mid-air vibration triggers */
        if (elapsed >= 150 && mc->last_target_range_m <= 0.50f && detect_impact(mc, msp, now_ms)) {
            ++mc->impact_count;
            mc->last_impact_succeeded = 1;
            enter_state(mc, MISSION_IMPACT_RECOVER, now_ms, "impact_detected_in_approach");
            pack_action_output(out, FLIGHT_MASS_KG * GRAVITY_M_S2 / fmaxf(0.55f, cos_tilt),
                               (float[3]){0, 0, 0}, DRONE_FC_MODE_NORMAL, 1,
                               mc->state, mc->reason);
            return 0;
        }
        if (vis.present && isfinite(vis.range_m) && vis.range_m > 0.05f) {
            float rel[3], att_pred[2];
            predict_attitude_deg(msp, now_ms, att_pred);
            target_rel_level(vis.uv, vis.range_m, att_pred[0], att_pred[1], rel);
            float bearing_left = atan2f(rel[1], fmaxf(rel[0], 0.15f));
            mc->approach_yaw_deg = wrap_deg(msp->yaw_deg - bearing_left * RAD_TO_DEG);
            /* Freeze target height estimate inside 0.50 m so close-range lamp bloom
             * cannot underestimate range and pull last_target_z_m below the armor plate. */
            if (vis.range_m >= 0.50f) {
                float est_z = clipf(mc->height_m + rel[2], 0.40f, 2.00f);
                mc->last_target_z_m += 0.35f * (est_z - mc->last_target_z_m);
            }

            /* P1-1: Visual velocity estimator for dark floors (flow_quality < 90)!
             * Differentiate rel_level in the rotating yaw frame AND subtract the
             * rigid-body yaw Coriolis term (-w_z x rel) so yawing toward the target
             * never invents phantom lateral velocity or winds up lateral_trim. */
            if (vis.new_frame) {
                if (mc->vis_vel_valid && now_ms > mc->vis_vel_last_ms &&
                    now_ms - mc->vis_vel_last_ms <= 120) {
                    float vdt = (now_ms - mc->vis_vel_last_ms) * 0.001f;
                    float wz = msp->rates_rad_s[2];
                    float r_mid_x = 0.5f * (rel[0] + mc->vis_prev_rel_fwd);
                    float r_mid_y = 0.5f * (rel[1] + mc->vis_prev_rel_left);
                    float raw_vf = clipf(-(rel[0] - mc->vis_prev_rel_fwd) / vdt + wz * r_mid_y, -1.0f, 4.0f);
                    float raw_vl = clipf(-(rel[1] - mc->vis_prev_rel_left) / vdt - wz * r_mid_x, -3.0f, 3.0f);
                    float a = vdt / (0.11f + vdt);
                    mc->vis_vel_fwd_m_s += a * (raw_vf - mc->vis_vel_fwd_m_s);
                    mc->vis_vel_left_m_s += a * (raw_vl - mc->vis_vel_left_m_s);
                } else {
                    mc->vis_vel_fwd_m_s = mc->flow_valid ? mc->vel_fwd_m_s : 0.0f;
                    mc->vis_vel_left_m_s = mc->flow_valid ? mc->vel_left_m_s : 0.0f;
                    mc->vis_vel_valid = 1;
                }
                mc->vis_prev_rel_fwd = rel[0];
                mc->vis_prev_rel_left = rel[1];
                mc->vis_vel_last_ms = now_ms;
            }

            if (mc->cfg.use_s55_approach && s55_action && s55_valid) {
                float thrust_s55 = (clipf(s55_action[0], -1.0f, 1.0f) * 0.5f + 0.5f) * FLIGHT_MAX_THRUST_N;
                float r_s55[3] = {
                    s55_action[1] * FLIGHT_MAX_RATE_RAD_S,
                    s55_action[2] * FLIGHT_MAX_RATE_RAD_S,
                    s55_action[3] * FLIGHT_MAX_RATE_RAD_S
                };
                pack_action_output(out, thrust_s55, r_s55, DRONE_FC_MODE_NORMAL, 0,
                                   MISSION_APPROACH, "approach_s55");
                return 0;
            }

            float align = fmaxf(0.0f, cosf(bearing_left));
            float align_scale = (rel[0] > 0.90f) ? (0.55f + 0.45f * align * align) : (0.75f + 0.25f * align);
            float v_fwd_min = (rel[0] > 0.90f) ? 0.85f : 1.15f;
            float v_fwd_des = clipf(mc->cfg.approach_speed_m_s * align_scale, v_fwd_min, 1.85f);
            float tgo = clipf(fmaxf(rel[0], 0.25f) / fmaxf(v_fwd_des, 1.0f), 0.20f, 1.50f);
            /* Terminal fade inside 0.50 m prevents close-range pixel noise from whipping
             * lateral/yaw axes right before entering blind TERMINAL_RAM. */
            float term_fade = clipf((rel[0] - 0.25f) / 0.25f, 0.80f, 1.0f);
            float v_left_des = clipf(1.85f * term_fade * rel[1] / tgo, -1.25f, 1.25f);
            float v_up_des = clipf(2.6f * (mc->last_target_z_m - mc->height_m), -0.80f, 0.95f);

            /* Select velocity measurement: optical flow when valid, else visual derivative! */
            float vf_meas = mc->flow_valid ? mc->vel_fwd_m_s : mc->vis_vel_fwd_m_s;
            float vl_meas = mc->flow_valid ? mc->vel_left_m_s : mc->vis_vel_left_m_s;
            float kv = mc->flow_valid ? 2.6f : 1.9f;
            float kl = mc->flow_valid ? 2.8f : 2.3f;

            /* Online horizontal drag c1 estimator: update only on fresh velocity samples
             * and phase-match a_tilt with the exact same velocity LPF time constant. */
            uint64_t vel_ts = mc->flow_valid ? mc->last_flow_ms : mc->vis_vel_last_ms;
            float vel_tau = mc->flow_valid ? 0.075f : 0.11f;
            if (vf_meas >= 0.80f && fabsf(msp->rates_rad_s[1]) < 0.55f &&
                (mc->flow_valid || mc->vis_vel_valid) && vel_ts > 0) {
                float a_tilt_raw = GRAVITY_M_S2 * tanf(clipf(msp->pitch_deg * DEG_TO_RAD, -0.40f, 0.40f));
                if (!mc->drag_vel_init) {
                    mc->drag_atilt_lpf = a_tilt_raw;
                    mc->prev_drag_vel_fwd = vf_meas;
                    mc->prev_drag_vel_ms = vel_ts;
                    mc->drag_vel_init = 1;
                } else if (vel_ts > mc->prev_drag_vel_ms) {
                    if (vel_ts - mc->prev_drag_vel_ms <= 120) {
                        float ddt = (vel_ts - mc->prev_drag_vel_ms) * 0.001f;
                        float alpf = ddt / (vel_tau + ddt);
                        mc->drag_atilt_lpf += alpf * (a_tilt_raw - mc->drag_atilt_lpf);
                        float dv_dt = (vf_meas - mc->prev_drag_vel_fwd) / ddt;
                        if (fabsf(dv_dt) < 0.60f) {
                            float c1_sample = clipf((mc->drag_atilt_lpf - dv_dt) / vf_meas, 0.40f, 0.88f);
                            float ad = ddt / (0.65f + ddt);
                            mc->drag_c1_est = clipf(mc->drag_c1_est + ad * (c1_sample - mc->drag_c1_est), 0.40f, 0.88f);
                        }
                    } else {
                        mc->drag_atilt_lpf = a_tilt_raw;
                    }
                    mc->prev_drag_vel_fwd = vf_meas;
                    mc->prev_drag_vel_ms = vel_ts;
                }
            } else {
                mc->drag_vel_init = 0;
            }

            /* Lateral trim integrator cancels persistent +2 deg roll bias & indoor cross-drafts.
             * Gate visual-only trim integration during rapid yaw slews so transient
             * range/bearing noise cannot wind up open-loop terminal ram roll. */
            if (step_dt > 0.0f && step_dt <= 0.1f &&
                (mc->flow_valid || (mc->vis_vel_valid && fabsf(msp->rates_rad_s[2]) < 0.45f))) {
                float ki_lat = mc->flow_valid ? 0.85f : 1.15f;
                mc->lateral_trim_m_s2 = clipf(mc->lateral_trim_m_s2 + ki_lat * (v_left_des - vl_meas) * step_dt,
                                              -1.35f, 1.35f);
            }
            float c1_use = isfinite(mc->drag_c1_est) ? mc->drag_c1_est : DRAG_C1_NOMINAL;
            float a_fwd = clipf(kv * (v_fwd_des - vf_meas) + c1_use * v_fwd_des, -3.5f, 3.8f);
            float a_left = clipf(kl * (v_left_des - vl_meas) + c1_use * v_left_des +
                                 mc->lateral_trim_m_s2, -3.0f, 3.0f);

            float target_pitch = clipf(atan2f(a_fwd, GRAVITY_M_S2), -0.32f, 0.32f);
            float target_roll = clipf(atan2f(-a_left, GRAVITY_M_S2), -0.28f, 0.28f);
            float yaw_fade = (rel[0] < 0.45f) ? 0.55f : 1.0f;
            float yaw_rate = clipf(3.3f * yaw_fade * bearing_left - 0.35f * msp->rates_rad_s[2], -2.0f, 2.0f);
            float thrust = compute_vertical_thrust(mc, msp, v_up_des, vertical_cos, step_dt, 1);
            attitude_to_rates(msp, now_ms, target_roll, target_pitch, yaw_rate, 4.6f, 0.09f, 2.6f, rates);
            pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                               MISSION_APPROACH, mc->flow_valid ? "approach_tracking" : "approach_visual_vel");
            return 0;
        }
        uint64_t lost_ms = now_ms >= mc->last_target_seen_ms ? now_ms - mc->last_target_seen_ms : 0;
        /* Immediate blind ram inside true close cutoff (<=0.45 m); debounce mid-range
         * dropouts (0.45-0.82 m) without blindly flying >1 m on transient blur! */
        int close_commit = (mc->last_target_range_m <= 0.45f) ||
                           (mc->last_target_range_m <= 0.82f && lost_ms >= 135);
        if (close_commit && fabsf(mc->last_target_uv[0]) <= 0.85f) {
            mc->ram_entry_range_m = fmaxf(0.18f, mc->last_target_range_m);
            mc->ram_traveled_m = 0.0f;
            enter_state(mc, MISSION_TERMINAL_RAM, now_ms, "close_blind_ram");
        } else if (lost_ms >= 450 && mc->last_target_range_m <= 1.65f) {
            ++mc->miss_count;
            mc->last_impact_succeeded = 0;
            enter_state(mc, MISSION_MISS_BRAKE, now_ms, "approach_near_lost_brake");
            float thrust = compute_vertical_thrust(mc, msp, 0.2f, vertical_cos, step_dt, 0);
            attitude_to_rates(msp, now_ms, 0.0f, -0.20f, 0.0f, 5.5f, 0.30f, 3.0f, rates);
            pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                               mc->state, mc->reason);
            return 0;
        } else if (lost_ms >= 450) {
            mc->hold_pos_north_m = 0.0f;
            mc->hold_pos_east_m = 0.0f;
            mc->yaw_target_deg = msp->yaw_deg;
            mc->search_altitude_m = resolve_search_altitude(&mc->cfg);
            mc->search_paused = 0;
            enter_state(mc, MISSION_SEARCH, now_ms, "approach_target_lost_search");
            float thrust = compute_vertical_thrust(mc, msp, 0.0f, vertical_cos, step_dt, 0);
            attitude_to_rates(msp, now_ms, 0.0f, 0.0f, -0.4f * msp->rates_rad_s[2], 4.5f, 0.30f, 1.8f, rates);
            pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                               mc->state, mc->reason);
            return 0;
        } else {
            float v_fwd_des = clipf(mc->cfg.approach_speed_m_s * 0.85f, 1.0f, 1.6f);
            float vf_meas = mc->flow_valid ? mc->vel_fwd_m_s : mc->vis_vel_fwd_m_s;
            float c1_use = isfinite(mc->drag_c1_est) ? mc->drag_c1_est : DRAG_C1_NOMINAL;
            float a_fwd = clipf(2.0f * (v_fwd_des - vf_meas) + c1_use * v_fwd_des, -2.5f, 2.5f);
            float a_left = mc->flow_valid ? clipf(-2.2f * mc->vel_left_m_s + mc->lateral_trim_m_s2, -2.0f, 2.0f) :
                           mc->lateral_trim_m_s2;
            float target_pitch = clipf(atan2f(a_fwd, GRAVITY_M_S2), -0.25f, 0.25f);
            float target_roll = clipf(atan2f(-a_left, GRAVITY_M_S2), -0.20f, 0.20f);
            float yaw_rate = -2.2f * wrap_deg(mc->approach_yaw_deg - msp->yaw_deg) * DEG_TO_RAD -
                             0.30f * msp->rates_rad_s[2];
            float target_vz = clipf(2.0f * (mc->last_target_z_m - mc->height_m), -0.5f, 0.6f);
            float thrust = compute_vertical_thrust(mc, msp, target_vz, vertical_cos, step_dt, 1);
            attitude_to_rates(msp, now_ms, target_roll, target_pitch, yaw_rate, 5.0f, 0.30f, 2.5f, rates);
            pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                               MISSION_APPROACH, "approach_dropout_coast");
            return 0;
        }
    }

    if (mc->state != MISSION_TERMINAL_RAM) {
        float thrust = compute_vertical_thrust(mc, msp, 0.0f, vertical_cos, step_dt, 0);
        attitude_to_rates(msp, now_ms, 0.0f, 0.0f, -0.3f * msp->rates_rad_s[2], 4.5f, 0.30f, 2.0f, rates);
        pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                           mc->state, mc->reason);
        return 0;
    }

    /* MISSION_TERMINAL_RAM */
    elapsed = now_ms >= mc->state_entered_ms ? now_ms - mc->state_entered_ms : 0;
    if (detect_impact(mc, msp, now_ms)) {
        ++mc->impact_count;
        mc->last_impact_succeeded = 1;
        enter_state(mc, MISSION_IMPACT_RECOVER, now_ms, "impact_detected");
        float thrust = compute_vertical_thrust(mc, msp, 0.0f, vertical_cos, step_dt, 0);
        float roll_rate = clipf(7.0f * g_b[1] - 0.35f * msp->rates_rad_s[0], -5.0f, 5.0f);
        float pitch_rate = clipf(-7.0f * g_b[0] - 0.35f * msp->rates_rad_s[1], -5.0f, 5.0f);
        rates[0] = roll_rate; rates[1] = pitch_rate; rates[2] = -0.5f * msp->rates_rad_s[2];
        pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                           mc->state, mc->reason);
        return 0;
    }
    if (vis.stable && vis.range_m >= 0.70f) {
        enter_state(mc, MISSION_APPROACH, now_ms, "ram_reacquired_far");
        float thrust = compute_vertical_thrust(mc, msp, 0.0f, vertical_cos, step_dt, 0);
        attitude_to_rates(msp, now_ms, 0.0f, 0.0f, 0.0f, 4.5f, 0.30f, 2.0f, rates);
        pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                           mc->state, mc->reason);
        return 0;
    }
    float v_est = mc->flow_valid ? fmaxf(0.8f, mc->vel_fwd_m_s) :
                  (mc->vis_vel_valid ? clipf(mc->vis_vel_fwd_m_s, 0.9f, 2.0f) : mc->cfg.ram_speed_m_s);
    mc->ram_traveled_m += v_est * step_dt;
    float expected_ms = clipf((mc->ram_entry_range_m / fmaxf(mc->cfg.ram_speed_m_s, 1.0f)) * 1000.0f + 280.0f,
                              350.0f, 950.0f);
    if ((float)elapsed >= expected_ms || mc->ram_traveled_m >= mc->ram_entry_range_m + 0.38f) {
        ++mc->miss_count;
        mc->last_impact_succeeded = 0;
        enter_state(mc, MISSION_MISS_BRAKE, now_ms, "ram_miss_overshoot");
        float thrust = compute_vertical_thrust(mc, msp, 0.2f, vertical_cos, step_dt, 0);
        attitude_to_rates(msp, now_ms, 0.0f, -0.22f, 0.0f, 5.5f, 0.30f, 3.0f, rates);
        pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                           mc->state, mc->reason);
        return 0;
    }
    float v_fwd_des = clipf(mc->cfg.ram_speed_m_s, 1.0f, 1.85f);
    float c1_use = isfinite(mc->drag_c1_est) ? mc->drag_c1_est : DRAG_C1_NOMINAL;
    float a_fwd = mc->flow_valid ?
                  clipf(2.4f * (v_fwd_des - mc->vel_fwd_m_s) + c1_use * v_fwd_des, -2.5f, 3.5f) :
                  clipf(c1_use * v_fwd_des * 0.95f, 0.35f, 1.6f);
    /* Preserve learned lateral trim during blind terminal ram so roll bias doesn't push us off-center! */
    float a_left = mc->flow_valid ?
                   clipf(-2.6f * mc->vel_left_m_s + mc->lateral_trim_m_s2, -2.5f, 2.5f) :
                   mc->lateral_trim_m_s2;
    float target_pitch = clipf(atan2f(a_fwd, GRAVITY_M_S2), -0.28f, 0.28f);
    float target_roll = clipf(atan2f(-a_left, GRAVITY_M_S2), -0.24f, 0.24f);
    float yaw_rate = -2.5f * wrap_deg(mc->approach_yaw_deg - msp->yaw_deg) * DEG_TO_RAD -
                     0.30f * msp->rates_rad_s[2];
    float target_vz = clipf(2.6f * (mc->last_target_z_m - mc->height_m), -0.60f, 0.85f);
    float thrust = compute_vertical_thrust(mc, msp, target_vz, vertical_cos, step_dt, 1);
    attitude_to_rates(msp, now_ms, target_roll, target_pitch, yaw_rate, 4.6f, 0.09f, 2.6f, rates);
    pack_action_output(out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                       MISSION_TERMINAL_RAM, "terminal_blind_ram");
    return 0;
}
