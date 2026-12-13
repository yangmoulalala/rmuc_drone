#include "autopilot_core.h"
#include "flight_control.h"
#include "hardware_config.h"
#include "thrust_map.h"

#include <math.h>
#include <string.h>

#define DEG2RAD 0.01745329251994329577f
#define RAD2DEG 57.2957795130823208768f
#define G_ACC 9.81f

static float clipf(float x, float lo, float hi)
{
    if (!isfinite(x)) return 0.0f;
    return fminf(hi, fmaxf(lo, x));
}

static float wrap_deg(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static void set_state(AutopilotCore *ap, AutopilotState next, uint64_t now_ms, const char *reason)
{
    if (ap->state != next) {
        ap->state = next;
        ap->state_entered_ms = now_ms;
        if (next == AP_IMPACT_ARREST) {
            ap->arrest_peak_tilt_rad = 0.0f;
            ap->pendulum_ready_ticks = 0;
        } else if (next == AP_RETREAT_RESET || next == AP_STANDOFF_ALIGN) {
            if (next == AP_RETREAT_RESET) ap->retreat_braking_phase = 0;
            ap->pendulum_ready_ticks = 0;
        }
    }
    ap->reason = reason;
}

static void ap_build_R_wb(float roll_deg, float pitch_deg, float rel_yaw_ccw_rad, float R[9])
{
    float r = roll_deg * DEG2RAD;
    float p = pitch_deg * DEG2RAD;
    float cr = cosf(r), sr = sinf(r);
    float cp = cosf(p), sp = sinf(p);
    float cy = cosf(rel_yaw_ccw_rad), sy = sinf(rel_yaw_ccw_rad);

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

static void rodrigues_rotate_body_vec(float v[3], const float w[3], float dt)
{
    /* Propagate a world-fixed vector v expressed in body frame forward by dt:
     * dv/dt = -w x v  =>  v(t + dt) = exp(-[w]_x dt) v(t). */
    float n = sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (!isfinite(n) || dt <= 0.0f) return;
    float a = n * dt;
    float c = cosf(a);
    float s = (n > 1e-6f) ? (sinf(a) / n) : dt;
    float k = (n > 1e-6f) ? ((1.0f - c) / (n * n)) : (0.5f * dt * dt);
    float cross[3] = {
        w[1] * v[2] - w[2] * v[1],
        w[2] * v[0] - w[0] * v[2],
        w[0] * v[1] - w[1] * v[0]
    };
    float dot = w[0] * v[0] + w[1] * v[1] + w[2] * v[2];
    for (int i = 0; i < 3; ++i)
        v[i] = c * v[i] - s * cross[i] + k * w[i] * dot;
}

const char *autopilot_state_name(AutopilotState state)
{
    switch (state) {
    case AP_IDLE: return "AP_IDLE";
    case AP_PREFLIGHT_CALIB: return "AP_PREFLIGHT_CALIB";
    case AP_TAKEOFF_CLIMB: return "AP_TAKEOFF_CLIMB";
    case AP_TRANSIT_CORRIDOR: return "AP_TRANSIT_CORRIDOR";
    case AP_LONG_RANGE_FUNNEL: return "AP_LONG_RANGE_FUNNEL";
    case AP_STANDOFF_ALIGN: return "AP_STANDOFF_ALIGN";
    case AP_COMMIT_STRIKE: return "AP_COMMIT_STRIKE";
    case AP_TERMINAL_BALLISTIC: return "AP_TERMINAL_BALLISTIC";
    case AP_IMPACT_ARREST: return "AP_IMPACT_ARREST";
    case AP_RETREAT_RESET: return "AP_RETREAT_RESET";
    case AP_GROUND_TURTLE: return "AP_GROUND_TURTLE";
    case AP_LOW_BAT_LAND: return "AP_LOW_BAT_LAND";
    case AP_LANDED_DONE: return "AP_LANDED_DONE";
    case AP_FAULT_DISARM: return "AP_FAULT_DISARM";
    case AP_TEST_HOVER_HOLD: return "AP_TEST_HOVER_HOLD";
    default: return "AP_UNKNOWN";
    }
}

const char *autopilot_flight_test_level_name(AutopilotFlightTestLevel level)
{
    switch (level) {
    case AP_TEST_LEVEL1_HOVER: return "level1_hover";
    case AP_TEST_LEVEL2_STANDOFF: return "level2_standoff";
    case AP_TEST_LEVEL3_SINGLE: return "level3_single";
    case AP_TEST_FULL:
    default: return "full";
    }
}

const char *autopilot_restrike_style_name(AutopilotRestrikeStyle style)
{
    switch (style) {
    case AP_RESTRIKE_PENDULUM: return "pendulum";
    case AP_RESTRIKE_CONSERVATIVE:
    default: return "conservative";
    }
}

void autopilot_config_default(AutopilotConfig *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->profile = AP_PROFILE_LOCAL_FLOOR;
    cfg->takeoff_altitude_m = 0.40f;
    cfg->aim_altitude_m = 1.06f;
    cfg->cruise_speed_m_s = 2.60f;
    cfg->strike_speed_m_s = 2.00f;
    cfg->retreat_speed_m_s = 1.40f;
    cfg->min_clearance_agl_m = 0.45f;
    cfg->impact_fwd_decel_g = 1.00f;
    cfg->low_battery_volts = 2.80f;
    cfg->max_turtle_attempts = 3;
    cfg->target_color = VISION_COLOR_RED;
    cfg->residual_policy_enabled = 0;
    cfg->flight_test_level = AP_TEST_FULL;
    cfg->restrike_style = AP_RESTRIKE_CONSERVATIVE;
    cfg->hover_altitude_m = 0.0f;
    cfg->waypoint_count = 0;
}

void autopilot_apply_profile_defaults(AutopilotConfig *cfg, AutopilotMissionProfile profile)
{
    if (!cfg) return;
    cfg->profile = profile;
    cfg->waypoint_count = 0;
    if (profile == AP_PROFILE_CROSS_ARENA_20M) {
        /* Friendly backfield (-8.8, -1.2, 0.033) facing +X -> +X Base (11.46, 0.0, 1.06)
         * Base is at x_rel = 20.26 m, y_rel = +1.20 m. Stop wp[2] at x_rel = 14.2 m so even
         * with mtf_scale_x = 0.85 (-15% under-read -> 16.7 m actual) we arrive 3.5 m in front
         * of Base and NEVER overshoot into the < 0.4 m camera blind zone! */
        cfg->waypoints[0] = (MissionWaypoint){1.4f, -1.75f, 1.12f, 0.65f};
        cfg->waypoints[1] = (MissionWaypoint){10.5f, -1.65f, 1.12f, 0.90f};
        cfg->waypoints[2] = (MissionWaypoint){14.2f, 1.20f, 1.04f, 0.80f};
        cfg->waypoint_count = 3;
    } else if (profile == AP_PROFILE_CROSS_ARENA_PAD2) {
        /* Pad 2 (-1.03, -1.03, 1.672) facing +X Base (+4.72 deg CCW): Base is at x_rel = 12.53 m.
         * Stop wp[2] at x_rel = 7.4 m so mtf_scale_x in [0.85, 1.15] arrives 3.8..6.1 m in front! */
        cfg->waypoints[0] = (MissionWaypoint){0.6f, -1.70f, 1.72f, 0.70f};
        cfg->waypoints[1] = (MissionWaypoint){4.2f, -1.85f, 1.16f, 0.85f};
        cfg->waypoints[2] = (MissionWaypoint){7.4f, 0.00f, 1.04f, 0.80f};
        cfg->waypoint_count = 3;
    } else if (profile == AP_PROFILE_SAME_SIDE_PAD1) {
        /* Pad 1 (+1.03, +1.03, 1.672) facing +X Base: clear descent straight into funnel. */
        cfg->waypoints[0] = (MissionWaypoint){2.4f, 0.0f, 1.45f, 0.75f};
        cfg->waypoints[1] = (MissionWaypoint){6.6f, 0.0f, 1.06f, 0.80f};
        cfg->waypoint_count = 2;
    }
}

static float profile_launch_z_m(AutopilotMissionProfile p)
{
    if (p == AP_PROFILE_CROSS_ARENA_PAD2 || p == AP_PROFILE_SAME_SIDE_PAD1)
        return 1.672f;
    return 0.033f;
}

void autopilot_core_reset(AutopilotCore *ap, const AutopilotConfig *cfg)
{
    AutopilotConfig local;
    if (cfg) local = *cfg;
    else autopilot_config_default(&local);
    if (local.waypoint_count == 0 && local.profile != AP_PROFILE_LOCAL_FLOOR)
        autopilot_apply_profile_defaults(&local, local.profile);

    memset(ap, 0, sizeof(*ap));
    ap->cfg = local;
    ap->state = AP_IDLE;
    ap->reason = "idle";
    ap->d_standoff_m = 1.05f;
    ap->v_strike_eff_m_s = clipf(local.strike_speed_m_s, 1.0f, 3.2f);
    ap->battery_filtered_v = 3.80f;
    ap->battery_comp_v = 3.80f;
    ap->last_thrust_n = 0.0f;
    flight_safety_reset(&ap->safety);
    target_eskf_init(&ap->eskf, 0.0f, profile_launch_z_m(local.profile), local.aim_altitude_m);
}

void autopilot_core_update_config(AutopilotCore *ap, const AutopilotConfig *cfg)
{
    if (!ap || !cfg) return;
    AutopilotMissionProfile prev_prof = ap->cfg.profile;
    ap->cfg = *cfg;
    ap->cfg.strike_speed_m_s = clipf(ap->cfg.strike_speed_m_s, 1.0f, 3.2f);
    ap->cfg.cruise_speed_m_s = clipf(ap->cfg.cruise_speed_m_s, 1.2f, 3.5f);
    ap->cfg.retreat_speed_m_s = clipf(ap->cfg.retreat_speed_m_s, 0.5f, 2.2f);
    ap->cfg.takeoff_altitude_m = clipf(ap->cfg.takeoff_altitude_m, 0.25f, 2.5f);
    ap->cfg.min_clearance_agl_m = clipf(ap->cfg.min_clearance_agl_m, 0.25f, 1.2f);
    if (ap->cfg.waypoint_count == 0 && ap->cfg.profile != AP_PROFILE_LOCAL_FLOOR)
        autopilot_apply_profile_defaults(&ap->cfg, ap->cfg.profile);
    ap->eskf.aim_altitude_m = (ap->cfg.aim_altitude_m >= 0.30f) ? ap->cfg.aim_altitude_m : 0.0f;
    if (prev_prof != ap->cfg.profile && !ap->session_active) {
        ap->eskf.z_launch_m = profile_launch_z_m(ap->cfg.profile);
        ap->eskf.z_arena_m = ap->eskf.z_launch_m;
    }
}

float autopilot_compute_standoff(float strike_speed_m_s, float k_hat, float battery_v,
                                 float *v_strike_eff_out, int *capped_out, float *tw_avail_out)
{
    float v_req = clipf(strike_speed_m_s, 1.0f, 3.2f);
    float k_eff = clipf(k_hat, 0.82f, 1.15f);
    float v_bat = clipf(battery_v, 2.75f, 4.35f);
    float f_max = CANDIDATE_THRUST_MAX_N * powf(v_bat / CANDIDATE_THRUST_REF_V, 2.0f);
    float f_avail = 0.96f * f_max;
    float mg = HARDWARE_MASS_KG * G_ACC;
    float tw = (k_eff * f_avail) / mg;

    /* Safe horizontal acceleration budget while keeping full lift margin */
    float a_nom = clipf(0.45f * G_ACC * sqrtf(fmaxf(0.20f, tw * tw - 1.0f)), 1.9f, 3.6f);
    float d_standoff = clipf((v_req * v_req) / (2.0f * a_nom) + 0.35f, 0.85f, 1.85f);

    /* Graceful speed cap if battery voltage sag lowers T/W so we NEVER starve vertical lift */
    float v_max_safe = sqrtf(fmaxf(0.8f, 2.0f * a_nom * fmaxf(0.45f, d_standoff - 0.30f)));
    if (tw < 1.22f) {
        v_max_safe = fminf(v_max_safe, fmaxf(1.35f, v_req * (tw / 1.22f)));
    }
    int capped = 0;
    float v_eff = v_req;
    if (v_eff > v_max_safe) {
        v_eff = v_max_safe;
        capped = 1;
    }
    if (v_strike_eff_out) *v_strike_eff_out = v_eff;
    if (capped_out) *capped_out = capped;
    if (tw_avail_out) *tw_avail_out = tw;
    return d_standoff;
}

static void ap_gyro_at(const MspClient *m, double t, float w[3])
{
    memcpy(w, m->rates_rad_s, 3 * sizeof(float));
    unsigned n = m->gyro_history_count;
    if (!n || n > MSP_GYRO_HISTORY) return;
    if (t <= m->gyro_history[0].time_ms) {
        memcpy(w, m->gyro_history[0].rates, 3 * sizeof(float));
        return;
    }
    for (unsigned i = 1; i < n; ++i) {
        double a = m->gyro_history[i - 1].time_ms;
        double b = m->gyro_history[i].time_ms;
        if (b <= a) return;
        if (t <= b) {
            float frac = (float)((t - a) / (b - a));
            for (unsigned j = 0; j < 3; ++j)
                w[j] = m->gyro_history[i - 1].rates[j] +
                       frac * (m->gyro_history[i].rates[j] - m->gyro_history[i - 1].rates[j]);
            return;
        }
    }
    memcpy(w, m->gyro_history[n - 1].rates, 3 * sizeof(float));
}

/* Propagate attitude from actual FC sample timestamp to now_ms using gyro history
 * (ported from flight-proven position_hold.c; avoids blind 20 ms derivative lead). */
static void ap_predict_attitude_rad(const MspClient *m, uint64_t now_ms,
                                    const float gyro_bias[3],
                                    float *roll_out, float *pitch_out)
{
    float roll = m->roll_deg * DEG2RAD;
    float pitch = m->pitch_deg * DEG2RAD;
    *roll_out = roll;
    *pitch_out = pitch;
    double start = msp_attitude_sample_ms(m);
    double gyro_time = msp_gyro_sample_ms(m);
    double duration = (double)now_ms - start;
    if (!isfinite(start) || !isfinite(gyro_time) ||
        duration <= 0.0 || duration > 25.0 ||
        gyro_time > (double)now_ms || (double)now_ms - gyro_time > 25.0)
        return;
    unsigned n = m->gyro_history_count;
    if (n > MSP_GYRO_HISTORY) return;
    if (n) {
        if (m->gyro_history[0].time_ms > start ||
            fabs(m->gyro_history[n - 1].time_ms - gyro_time) > 2.5)
            return;
        for (unsigned i = 0; i < n; ++i) {
            double stamp = m->gyro_history[i].time_ms;
            if (!isfinite(stamp) || stamp > (double)now_ms) return;
            for (unsigned axis = 0; axis < 3; ++axis)
                if (!isfinite(m->gyro_history[i].rates[axis])) return;
            if (i && (stamp <= m->gyro_history[i - 1].time_ms ||
                      (stamp > start && stamp - m->gyro_history[i - 1].time_ms > 25.0)))
                return;
        }
    }
    float r = roll, p = pitch;
    for (double t = start; t < (double)now_ms;) {
        double end = fmin(t + 5.0, (double)now_ms);
        float w[3];
        ap_gyro_at(m, 0.5 * (t + end), w);
        for (unsigned i = 0; i < 3; ++i) {
            w[i] -= gyro_bias[i];
            if (!isfinite(w[i]) || fabsf(w[i]) > 6.0f) return;
        }
        float step = (float)((end - t) * 0.001);
        float roll_rate = w[0] + tanf(p) * (sinf(r) * w[1] + cosf(r) * w[2]);
        float pitch_rate = cosf(r) * w[1] - sinf(r) * w[2];
        r += roll_rate * step;
        p += pitch_rate * step;
        t = end;
    }
    if (fabsf(r - roll) > 6.0f * DEG2RAD || fabsf(p - pitch) > 6.0f * DEG2RAD) return;
    *roll_out = r;
    *pitch_out = p;
}

/* Lift-first thrust allocation + delay-tolerant attitude-rate PD (Layer 4).
 * Reserves mixer headroom and a minimum horizontal stabilization tilt floor so
 * vertical demand NEVER zeroes out horizontal control or saturates Betaflight's mixer. */
static void compute_lift_first_action(AutopilotCore *ap, const MspClient *msp,
                                      uint64_t now_ms,
                                      float ax_L, float ay_L, float az_L,
                                      float des_yaw_cw_deg, float max_tilt_rad,
                                      float max_rp_rate, float max_yaw_rate,
                                      float dt_s, AutopilotOutput *out)
{
    const float mass = HARDWARE_MASS_KG;
    /* Unified real-flight-proven standoff/funnel damping across ALL test levels (Level 2/3/4/5):
     * zero phantom +0.80*v drag feedback, 3.5 attitude Kp, and 0.45*f_z AHRS-drift headroom so
     * multi-strike Level 4/5 flights remain just as rock-solid as verified Level 2/3 real flights. */
    const int standoff_calm = (ap->state == AP_LONG_RANGE_FUNNEL ||
                               ap->state == AP_STANDOFF_ALIGN);
    const int hover_regime = (ap->state == AP_TEST_HOVER_HOLD ||
                              ap->state == AP_TAKEOFF_CLIMB ||
                              ap->state == AP_LOW_BAT_LAND ||
                              standoff_calm);
    /* In hover/takeoff/landing/standoff, disable +0.80*v drag feedforward (matches flight-proven
     * position_hold.c). In strike/ballistic/retreat, use realistic real-whoop drag (0.12 / 0.20)
     * so 1.45 m/s strikes do NOT overshoot to 2.4 m/s (3x kinetic energy -> violent bounce/flip). */
    const int strike_regime = (ap->state == AP_COMMIT_STRIKE || ap->state == AP_TERMINAL_BALLISTIC);
    const float c1_h_ff = hover_regime ? 0.0f
                          : (strike_regime ? 0.12f
                             : ((ap->state == AP_RETREAT_RESET) ? 0.20f : 0.80f));
    const float c1_z_ff = 0.80f;
    float rel_yaw_rad = -wrap_deg(msp->yaw_deg - ap->eskf.launch_yaw_cw_deg) * DEG2RAD;
    float cy = cosf(rel_yaw_rad), sy = sinf(rel_yaw_rad);

    /* Feedforward aerodynamic drag + learned horizontal disturbance/trim bias b_a */
    float ax_net = ax_L - ap->eskf.x[6] + c1_h_ff * ap->eskf.x[3];
    float ay_net = ay_L - ap->eskf.x[7] + c1_h_ff * ap->eskf.x[4];
    float az_net = az_L + 0.55f * c1_z_ff * ap->eskf.x[5];

    /* Rotate Launch-Local horizontal accel into body-heading horizontal frame */
    float a_fwd = cy * ax_net + sy * ay_net;
    float a_left = -sy * ax_net + cy * ay_net;

    float v_inst = (msp->battery_valid && isfinite(msp->battery_volts) && msp->battery_volts > 1.8f)
                       ? msp->battery_volts : ap->battery_filtered_v;
    float v_bat_max = clipf(fmaxf(v_inst, ap->battery_filtered_v), 2.55f, 4.35f);
    float f_max = CANDIDATE_THRUST_MAX_N * powf(v_bat_max / CANDIDATE_THRUST_REF_V, 2.0f);
    /* Reserve 8% mixer headroom in Level-1 hover/takeoff/landing (never pin rc3=2000 & starve
     * Betaflight roll/pitch authority); in active mission funnel/standoff allow up to 0.96..1.00
     * so 1S under-load voltage sag (2.72..2.85 V) NEVER starves lift below hover weight! */
    float k_hat = clipf(ap->eskf.x[8], 0.82f, 1.15f);
    float f_min_lift = fminf(f_max, 1.25f * mass * G_ACC / k_hat);
    float f_avail = standoff_calm
                        ? fmaxf(0.96f * f_max, f_min_lift)
                        : (hover_regime ? (0.92f * f_max) : f_max);

    /* 1. Lift priority within mixer-safe ceiling */
    float f_z = clipf(mass * (G_ACC + az_net) / k_hat, 0.30f * mass * G_ACC, f_avail);

    /* 2. Project horizontal force inside remaining thrust sphere & tilt cone.
     * In AP_TEST_HOVER_HOLD, preserve >= 24 deg BF-frame horizontal floor (0.45*f_z)
     * so even -18..-20 deg Betaflight AHRS drift + 3.3 V sag NEVER clips braking
     * (the physical drone is still level!). In takeoff/landing keep 16.5 deg floor. */
    float f_sphere_r = (ap->state == AP_TRANSIT_CORRIDOR) ? f_avail : (0.98f * f_avail);
    float f_h_sphere = sqrtf(fmaxf(0.0f, f_sphere_r * f_sphere_r - f_z * f_z));
    if (ap->state == AP_TEST_HOVER_HOLD) {
        f_h_sphere = fmaxf(f_h_sphere, 0.45f * f_z);
    } else if (standoff_calm) {
        if (az_L > 0.6f && f_z >= 0.92f * f_avail) {
            /* Under heavy 1S sag while actively climbing, preserve lift-first priority
             * (~9 deg horizontal cap -> 98.7% vertical lift + Betaflight mixer headroom). */
            f_h_sphere = fmaxf(f_h_sphere * 0.35f, 0.16f * f_z);
        } else {
            f_h_sphere = fmaxf(f_h_sphere, 0.45f * f_z);
        }
    } else if (ap->state == AP_RETREAT_RESET) {
        f_h_sphere = fmaxf(f_h_sphere, 0.36f * f_z);
    } else if (hover_regime && ap->eskf.h_agl_m > 0.12f) {
        f_h_sphere = fmaxf(f_h_sphere, 0.30f * f_z);
    } else if (ap->state == AP_TRANSIT_CORRIDOR && ap->eskf.h_agl_m > 0.25f && az_L < 1.6f) {
        f_h_sphere = fmaxf(f_h_sphere, 0.22f * f_z);
    } else if (az_L > 0.5f && f_z >= 0.94f * f_avail) {
        f_h_sphere = fmaxf(f_h_sphere * 0.30f, 0.12f * f_z);
    }
    float f_h_tilt = f_z * tanf(clipf(max_tilt_rad, 0.08f, 0.78f));
    float f_h_max = fminf(f_h_sphere, f_h_tilt);

    float f_fwd = mass * a_fwd / k_hat;
    float f_left = mass * a_left / k_hat;
    float f_h = hypotf(f_fwd, f_left);
    if (f_h > f_h_max && f_h > 1e-5f) {
        float sc = f_h_max / f_h;
        f_fwd *= sc;
        f_left *= sc;
        f_h = f_h_max;
    }

    float f_cmd = fminf(sqrtf(f_z * f_z + f_h * f_h), f_avail);
    float des_pitch = atan2f(f_fwd, f_z);
    float des_roll = atan2f(-f_left, f_z);

    /* Propagate attitude using actual telemetry sample timestamp (zero blind lead) */
    float wx = msp->rates_rad_s[0] - ap->eskf.gyro_bias[0];
    float wy = msp->rates_rad_s[1] - ap->eskf.gyro_bias[1];
    float wz = msp->rates_rad_s[2] - ap->eskf.gyro_bias[2];
    float roll_pred, pitch_pred;
    ap_predict_attitude_rad(msp, now_ms, ap->eskf.gyro_bias, &roll_pred, &pitch_pred);

    float err_r = des_roll - roll_pred;
    float err_p = des_pitch - pitch_pred;

    /* Online delay-lag oscillation detector (60 ms HPF + overshoot cue, ported from
     * flight-proven position_hold.c): stays 0 in smooth flight; smoothly cuts Kp and
     * delayed gyro D under 3-7 Hz limit cycles caused by ~60-70 ms real closed-loop lag. */
    if (dt_s > 0.0f && dt_s <= 0.1f) {
        if (!ap->rate_lpf_init) {
            ap->rate_lpf_rad_s[0] = wx;
            ap->rate_lpf_rad_s[1] = wy;
            ap->rate_lpf_init = 1;
        } else {
            float alpf = dt_s / (0.060f + dt_s);
            ap->rate_lpf_rad_s[0] += alpf * (wx - ap->rate_lpf_rad_s[0]);
            ap->rate_lpf_rad_s[1] += alpf * (wy - ap->rate_lpf_rad_s[1]);
        }
        float hf = hypotf(wx - ap->rate_lpf_rad_s[0], wy - ap->rate_lpf_rad_s[1]);
        int ovr_any = (err_r * wx < -0.0005f) || (err_p * wy < -0.0005f);
        float lag_raw = ovr_any ? clipf((hf - 0.15f) / 0.35f, 0.0f, 1.0f) : 0.0f;
        float tau_lag = (lag_raw > ap->osc_lag_idx) ? 0.10f : 0.45f;
        float alag = dt_s / (tau_lag + dt_s);
        ap->osc_lag_idx = clipf(ap->osc_lag_idx + alag * (lag_raw - ap->osc_lag_idx), 0.0f, 1.0f);
    }

    float kp_base = hover_regime ? 3.5f : 4.8f;
    float recovery = clipf(hypotf(err_r, err_p) / (3.0f * DEG2RAD), 0.0f, 1.0f);
    float kd_base = 0.08f + 0.06f * recovery;
    float kp_eff = kp_base * (1.0f - 0.35f * ap->osc_lag_idx);
    float kd_eff = kd_base * (1.0f - 0.85f * ap->osc_lag_idx);

    float r_rate = clipf(kp_eff * err_r - kd_eff * wx, -max_rp_rate, max_rp_rate);
    float p_rate = clipf(kp_eff * err_p - kd_eff * wy, -max_rp_rate, max_rp_rate);
    float yaw_err_cw_rad = wrap_deg(des_yaw_cw_deg - msp->yaw_deg) * DEG2RAD;
    float y_rate = clipf(-3.2f * yaw_err_cw_rad - 0.18f * wz, -max_yaw_rate, max_yaw_rate);

    out->rc_valid = 1;
    out->use_raw_sticks = 0;
    out->action[0] = clipf(2.0f * f_cmd / FLIGHT_MAX_THRUST_N - 1.0f, -1.0f, 1.0f);
    out->action[1] = r_rate / FLIGHT_MAX_RATE_RAD_S;
    out->action[2] = p_rate / FLIGHT_MAX_RATE_RAD_S;
    out->action[3] = y_rate / FLIGHT_MAX_RATE_RAD_S;
    out->thrust_n = f_cmd;
    ap->last_thrust_n = f_cmd;

    /* Feed physically realizable voltage-capped thrust (matching rc3 <= 2000 at live v_inst)
     * into ESKF so 1S battery sag saturation NEVER biases online k_hat! */
    float f_max_live = CANDIDATE_THRUST_MAX_N *
                       powf(clipf(v_inst, 2.55f, 4.35f) / CANDIDATE_THRUST_REF_V, 2.0f);
    target_eskf_push_thrust(&ap->eskf, fminf(f_cmd, f_max_live), dt_s);
}

static int detect_impact_trigger(const AutopilotCore *ap, const MspClient *msp,
                                 const float gravity[3], float gyro_norm)
{
    float fwd_dec = msp->mission_supported ? msp->mission_forward_decel_peak_g : 0.0f;
    float tot_g = msp->mission_supported ? msp->mission_impact_peak_g : 0.0f;
    if (fwd_dec >= ap->cfg.impact_fwd_decel_g) return 1;
    /* Real 45 mm prop vibration reaches 1.8..4.4 g on Z-axis impact_peak_g in free hover
     * while forward_decel_peak_g stays < 0.30 g; gate total-g on >= 5.2 g or correlated fwd_g. */
    if (tot_g >= 5.20f) return 1;
    if (tot_g >= 2.40f && fwd_dec >= 0.65f) return 1;
    if (gyro_norm >= 5.0f) return 1;
    if (-gravity[2] < 0.65f) return 1;
    return 0;
}

int autopilot_core_step(AutopilotCore *ap, uint64_t now_ms,
                        const AutopilotInput *in, AutopilotOutput *out)
{
    if (!ap || !in || !in->msp || !out) return -1;
    const MspClient *msp = in->msp;

    memset(out, 0, sizeof(*out));
    out->fc_mode = DRONE_FC_MODE_NORMAL;
    out->action[0] = -1.0f;
    out->raw_semantic_rc[0] = 1500;
    out->raw_semantic_rc[1] = 1500;
    out->raw_semantic_rc[2] = 1500;
    out->raw_semantic_rc[3] = 1000;

    float dt_s = (ap->last_step_ms && now_ms > ap->last_step_ms && now_ms - ap->last_step_ms <= 120)
                     ? (float)(now_ms - ap->last_step_ms) * 0.001f
                     : 0.0142857f;
    ap->last_step_ms = now_ms;

    /* Filtered battery voltage:
     *  - battery_filtered_v: actual under-load terminal voltage (for real motor thrust sphere)
     *  - battery_comp_v: Ohm's-law OCV estimate (v_term + R_nom * I_est, tau=1.5s) so 1S LiPo
     *    high-R_int under-load voltage sag (~2.65-2.78 V at 80% SoC!) never triggers false
     *    low-battery landing while genuinely depleted packs (< 6% SoC or < 2.52 V knee) land safely. */
    if (msp->battery_valid && isfinite(msp->battery_volts) && msp->battery_volts > 1.8f) {
        float f_hov = HARDWARE_MASS_KG * G_ACC;
        float i_est = 0.85f;
        if (in->fc_armed && ap->last_thrust_n > 0.15f) {
            float tr = clipf(ap->last_thrust_n / fmaxf(0.1f, f_hov), 0.15f, 2.4f);
            float p_prop = 37.5f * tr * sqrtf(tr);
            i_est += p_prop / fmaxf(2.45f, msp->battery_volts);
        }
        float v_oc_est = msp->battery_volts + 0.082f * i_est;
        if (!ap->battery_filter_init) {
            ap->battery_filtered_v = msp->battery_volts;
            ap->battery_comp_v = v_oc_est;
            ap->battery_filter_init = 1;
        } else {
            float alpha_raw = dt_s / (0.35f + dt_s);
            float alpha_comp = dt_s / (1.50f + dt_s);
            ap->battery_filtered_v += alpha_raw * (msp->battery_volts - ap->battery_filtered_v);
            ap->battery_comp_v += alpha_comp * (v_oc_est - ap->battery_comp_v);
        }
    }

    float gravity[3];
    flight_gravity(msp->roll_deg, msp->pitch_deg, gravity);
    float cos_tilt = -gravity[2];
    float wx = msp->rates_rad_s[0] - ap->eskf.gyro_bias[0];
    float wy = msp->rates_rad_s[1] - ap->eskf.gyro_bias[1];
    float wz = msp->rates_rad_s[2] - ap->eskf.gyro_bias[2];
    float gyro_norm = sqrtf(wx * wx + wy * wy + wz * wz);

    /* Session interlock guard */
    if (!in->human_arm || !in->human_override || !in->interlock_ok) {
        ap->session_active = 0;
        set_state(ap, AP_IDLE, now_ms, !in->human_arm ? "disarmed_switch" : "override_off");
        out->state = ap->state;
        out->reason = ap->reason;
        return 0;
    }

    /* Fresh session initialization */
    if (!ap->session_active) {
        ap->session_active = 1;
        ap->midflight_relaunch = 0;
        ap->wp_idx = 0;
        ap->funnel_advance_m = 0.0f;
        ap->funnel_backoff_s = 0.0f;
        ap->commit_ready_s = 0.0f;
        ap->abort_bad_s = 0.0f;
        ap->inverted_since_ms = 0;
        ap->low_battery_since_ms = 0;
        ap->low_battery_latched = 0;
        ap->touchdown_since_ms = 0;
        ap->landed = 0;
        ap->session_strikes_completed = 0;
        ap->test_hover_anchor_set = 0;
        ap->hover_ax_trim = 0.0f;
        ap->hover_ay_trim = 0.0f;
        ap->hover_az_trim = 0.0f;
        ap->rate_lpf_init = 0;
        ap->rate_lpf_rad_s[0] = 0.0f;
        ap->rate_lpf_rad_s[1] = 0.0f;
        ap->osc_lag_idx = 0.0f;
        flight_safety_reset(&ap->safety);

        float z_launch = profile_launch_z_m(ap->cfg.profile);
        int already_airborne = (in->mtf && in->mtf->range_valid && in->mtf->range_quality > 0 &&
                                in->mtf->distance_mm > 220 && ap->cfg.profile == AP_PROFILE_LOCAL_FLOOR);
        if (already_airborne)
            z_launch = (float)in->mtf->distance_mm * 0.001f * fmaxf(0.5f, cos_tilt);

        target_eskf_init(&ap->eskf, msp->yaw_deg, z_launch, ap->cfg.aim_altitude_m);
        ap->funnel_center_yaw_deg = msp->yaw_deg;
        if (already_airborne) {
            ap->eskf.calib_done = 1;
            if (ap->cfg.flight_test_level == AP_TEST_LEVEL1_HOVER) {
                /* Hand-launch / airborne entry: lock to the CURRENT release height
                 * (clamped 0.50..1.35 m) so ez=0 immediately -> weightless smooth hover
                 * in hand with zero drop or surge upon release! */
                float h_hold = clipf(z_launch, 0.50f, 1.35f);
                ap->test_hover_pos[0] = ap->eskf.ego_pos[0];
                ap->test_hover_pos[1] = ap->eskf.ego_pos[1];
                ap->test_hover_z_m = h_hold;
                ap->test_hover_yaw_deg = msp->yaw_deg;
                ap->test_hover_anchor_set = 1;
                set_state(ap, AP_TEST_HOVER_HOLD, now_ms, "level1_airborne_hover");
            } else {
                set_state(ap, AP_LONG_RANGE_FUNNEL, now_ms, "airborne_start");
            }
        } else {
            set_state(ap, AP_PREFLIGHT_CALIB, now_ms, "preflight_gyro_calib");
        }
    }

    /* Always advance Layer 2 estimator (except during turtle flip where dynamics are invalid) */
    int airborne = (ap->state >= AP_TAKEOFF_CLIMB && ap->state <= AP_RETREAT_RESET) ||
                   ap->state == AP_LOW_BAT_LAND || ap->state == AP_TEST_HOVER_HOLD;
    if (ap->state != AP_GROUND_TURTLE) {
        target_eskf_predict_and_fuse_sensors(&ap->eskf, now_ms, dt_s, msp, in->mtf,
                                             in->mtf_alignment, in->mtf_rotation_deg,
                                             in->fc_armed, airborne);
        if (in->vision && (in->vision->valid || in->vision->green_valid) && !in->camera_fault &&
            ap->state != AP_IMPACT_ARREST && ap->state != AP_TERMINAL_BALLISTIC) {
            int accepted = target_eskf_update_vision(&ap->eskf, now_ms, msp, in->vision);
            if (accepted && ap->state == AP_RETREAT_RESET && in->vision->kind == VISION_LAMP_PAIR)
                ap->retreat_seen_fresh = 1;
        }
    }

    /* Update adaptive standoff & available T/W using ACTUAL under-load terminal voltage
     * (floor 2.65 V) so high-R_int packs accurately cap v_strike_eff without starving lift! */
    float tw_avail = 1.5f;
    float v_for_standoff = clipf(ap->battery_filtered_v, 2.65f, 4.20f);
    ap->d_standoff_m = autopilot_compute_standoff(
        ap->cfg.strike_speed_m_s, ap->eskf.x[8], v_for_standoff,
        &ap->v_strike_eff_m_s, &ap->speed_capped_by_tw, &tw_avail);
    /* Standoff vertical offset: 1.0 cm below armor center (+12.3 deg inside +14 deg FOV)
     * paired with +0.8 cm CoM strike lead eliminates BOTH high misses AND low misses! */
    const float rel_z_standoff = 0.010f;

    /* Global low-battery latch: trigger on hard terminal knee (< 2.52 V) OR depleted OCV (< 3.55 V)
     * while below low_battery_volts, sustained for 2.5 s. */
    if (ap->state != AP_LOW_BAT_LAND && ap->state != AP_LANDED_DONE &&
        ap->state != AP_FAULT_DISARM && ap->state != AP_PREFLIGHT_CALIB) {
        int hard_knee = (ap->battery_filtered_v < fminf(ap->cfg.low_battery_volts, 2.52f));
        int ocv_depleted = (ap->battery_filtered_v < ap->cfg.low_battery_volts) &&
                           (ap->battery_comp_v < 3.55f);
        if (ap->battery_filter_init && (hard_knee || ocv_depleted)) {
            if (!ap->low_battery_since_ms) ap->low_battery_since_ms = now_ms;
            if (now_ms - ap->low_battery_since_ms >= 2500) {
                ap->low_battery_latched = 1;
                set_state(ap, AP_LOW_BAT_LAND, now_ms, "low_battery");
            }
        } else {
            ap->low_battery_since_ms = 0;
        }
    }

    /* Global camera-fault safe landing */
    if (in->camera_fault && ap->state != AP_LOW_BAT_LAND && ap->state != AP_LANDED_DONE &&
        ap->state != AP_FAULT_DISARM && ap->state != AP_GROUND_TURTLE) {
        set_state(ap, AP_LOW_BAT_LAND, now_ms, "camera_fault_land");
    }

    /* Global inverted ground crash detection (>300 ms inverted & settled -> GROUND_TURTLE) */
    if (ap->state != AP_GROUND_TURTLE && ap->state != AP_LANDED_DONE &&
        ap->state != AP_FAULT_DISARM && ap->state != AP_PREFLIGHT_CALIB) {
        if (cos_tilt < -0.35f) {
            if (!ap->inverted_since_ms) ap->inverted_since_ms = now_ms;
            if (now_ms - ap->inverted_since_ms >= 300 && gyro_norm < 3.5f) {
                if (ap->turtle_attempts < ap->cfg.max_turtle_attempts) {
                    ap->turtle_substate = 0;
                    ap->turtle_substate_ms = now_ms;
                    ap->turtle_direction = (gravity[1] >= 0.0f) ? 1 : -1;
                    set_state(ap, AP_GROUND_TURTLE, now_ms, "inverted_turtle");
                } else {
                    set_state(ap, AP_FAULT_DISARM, now_ms, "max_turtle_exceeded");
                }
            }
        } else {
            ap->inverted_since_ms = 0;
        }
    }

    /* ---- 8-State Unified FSM ----
     * Allow up to 1 immediate re-dispatch on state transition so we NEVER emit a 0-N
     * motor cutout tick when switching e.g. AP_COMMIT_STRIKE -> AP_TERMINAL_BALLISTIC! */
    for (int fsm_pass = 0; fsm_pass < 2; ++fsm_pass) {
    uint64_t elapsed_ms = (now_ms >= ap->state_entered_ms) ? (now_ms - ap->state_entered_ms) : 0;
    int redispatch = 0;

    switch (ap->state) {
    case AP_PREFLIGHT_CALIB: {
        int done = target_eskf_preflight_sample(&ap->eskf, msp->rates_rad_s,
                                                msp->yaw_deg, ap->battery_filtered_v, dt_s);
        /* Idle on launch pad */
        out->rc_valid = 1;
        out->action[0] = -1.0f;
        out->action[1] = out->action[2] = out->action[3] = 0.0f;
        target_eskf_push_thrust(&ap->eskf, 0.0f, dt_s);
        if (done || elapsed_ms >= 1000) {
            ap->eskf.calib_done = 1;
            ap->funnel_center_yaw_deg = ap->eskf.launch_yaw_cw_deg;
            float z_base = ap->eskf.z_arena_m;
            if (ap->cfg.flight_test_level == AP_TEST_LEVEL1_HOVER) {
                float h_agl = (ap->cfg.hover_altitude_m >= 0.30f) ? ap->cfg.hover_altitude_m : 0.80f;
                float z_tgt = (z_base > 0.25f) ? fmaxf(h_agl, z_base + 0.15f) : (z_base + h_agl);
                ap->takeoff_target_z_m = clipf(z_tgt, 0.45f, 1.35f);
            } else if (ap->cfg.profile == AP_PROFILE_LOCAL_FLOOR && ap->cfg.aim_altitude_m >= 0.30f) {
                ap->takeoff_target_z_m = fmaxf(z_base + ap->cfg.takeoff_altitude_m,
                                               ap->cfg.aim_altitude_m - 0.11f);
            } else {
                ap->takeoff_target_z_m = z_base + ap->cfg.takeoff_altitude_m;
            }
            set_state(ap, AP_TAKEOFF_CLIMB, now_ms, "takeoff_climb");
        }
        break;
    }

    case AP_TAKEOFF_CLIMB: {
        float vz_max = (ap->cfg.flight_test_level == AP_TEST_LEVEL1_HOVER) ? 0.60f : 1.05f;
        float kp_z = (ap->cfg.flight_test_level == AP_TEST_LEVEL1_HOVER) ? 1.6f : 2.0f;
        float vz_des = clipf(kp_z * (ap->takeoff_target_z_m - ap->eskf.z_arena_m), -0.45f, vz_max);
        float az = clipf(4.2f * (vz_des - ap->eskf.x[5]), -3.2f, 5.5f);
        /* Damp horizontal drift cleanly during vertical liftoff */
        float ax = clipf(-2.4f * ap->eskf.x[3], -2.2f, 2.2f);
        float ay = clipf(-2.4f * ap->eskf.x[4], -2.2f, 2.2f);
        compute_lift_first_action(ap, msp, now_ms, ax, ay, az, ap->eskf.launch_yaw_cw_deg,
                                  0.26f, 2.0f, 1.6f, dt_s, out);

        int reached = (ap->eskf.z_arena_m >= ap->takeoff_target_z_m - 0.10f) && (elapsed_ms >= 350);
        int tof_less_ready = (!ap->eskf.tof_valid) && (elapsed_ms >= 800) &&
                             ((ap->eskf.green_locked && ap->eskf.green_streak >= 2) || elapsed_ms >= 1100);
        if (ap->cfg.flight_test_level == AP_TEST_LEVEL1_HOVER) {
            if (reached || elapsed_ms >= 2400) {
                ap->test_hover_pos[0] = 0.0f;
                ap->test_hover_pos[1] = 0.0f;
                ap->test_hover_z_m = ap->takeoff_target_z_m;
                ap->test_hover_yaw_deg = ap->eskf.launch_yaw_cw_deg;
                ap->test_hover_anchor_set = 1;
                set_state(ap, AP_TEST_HOVER_HOLD, now_ms, "level1_hover_hold");
            }
            break;
        }
        int local_fast_lock = (ap->cfg.profile == AP_PROFILE_LOCAL_FLOOR) &&
                              ap->eskf.target_locked && ap->eskf.last_vis_kind == VISION_LAMP_PAIR &&
                              ap->eskf.vis_updates >= 3 &&
                              (ap->eskf.z_arena_m >= ap->eskf.z_launch_m + 0.35f);
        if (reached || local_fast_lock || tof_less_ready || elapsed_ms >= 2400) {
            int direct_green_los = (ap->cfg.profile == AP_PROFILE_SAME_SIDE_PAD1) &&
                                   ap->eskf.green_locked && ap->eskf.green_streak >= 2 &&
                                   now_ms <= ap->eskf.last_green_ms + 450 &&
                                   ap->eskf.green_ray_w[0] > 0.30f;
            if (ap->midflight_relaunch || ap->cfg.profile == AP_PROFILE_LOCAL_FLOOR ||
                ap->cfg.waypoint_count == 0 || direct_green_los) {
                if (ap->eskf.target_locked && ap->eskf.last_vis_kind == VISION_LAMP_PAIR &&
                    ap->eskf.last_vis_range_m < 4.2f) {
                    set_state(ap, AP_STANDOFF_ALIGN, now_ms, "local_visual_lock");
                } else {
                    if (ap->eskf.green_locked && now_ms <= ap->eskf.last_green_ms + 450) {
                        ap->funnel_center_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg -
                                                             ap->eskf.green_yaw_rad * RAD2DEG);
                    }
                    set_state(ap, AP_LONG_RANGE_FUNNEL, now_ms,
                              direct_green_los ? "pad1_direct_green_homing" : "local_funnel_search");
                }
            } else {
                ap->wp_idx = 0;
                set_state(ap, AP_TRANSIT_CORRIDOR, now_ms, "corridor_transit");
            }
        }
        break;
    }

    case AP_TRANSIT_CORRIDOR: {
        if (ap->wp_idx >= ap->cfg.waypoint_count) {
            ap->funnel_center_yaw_deg = ap->eskf.launch_yaw_cw_deg;
            set_state(ap, AP_LONG_RANGE_FUNNEL, now_ms, "corridor_complete");
            redispatch = 1;
            break;
        }
        const MissionWaypoint *wp = &ap->cfg.waypoints[ap->wp_idx];
        float ex = wp->x_m - ap->eskf.ego_pos[0];
        float ey = wp->y_m - ap->eskf.ego_pos[1];
        float dist_xy = hypotf(ex, ey);
        float tol = fmaxf(0.35f, wp->tol_m);

        /* Advance waypoint upon arrival — OR on bounded time cap when optical flow is OFF
         * so degraded odometry NEVER stays trapped flying into an arena wall! */
        int flow_off_wp0_done = (!ap->eskf.flow_valid && ap->wp_idx == 0 && elapsed_ms >= 2100);
        int flow_off_corridor_timeout = (!ap->eskf.flow_valid && elapsed_ms >= 4200);
        if (flow_off_corridor_timeout) {
            ap->funnel_center_yaw_deg = ap->eskf.launch_yaw_cw_deg;
            set_state(ap, AP_LONG_RANGE_FUNNEL, now_ms, "corridor_noflow_handoff");
            redispatch = 1;
            break;
        }
        if (dist_xy <= tol || flow_off_wp0_done) {
            ++ap->wp_idx;
            if (ap->wp_idx >= ap->cfg.waypoint_count) {
                ap->funnel_center_yaw_deg = ap->eskf.launch_yaw_cw_deg;
                set_state(ap, AP_LONG_RANGE_FUNNEL, now_ms, "entered_target_sector");
                redispatch = 1;
                break;
            }
            wp = &ap->cfg.waypoints[ap->wp_idx];
            ex = wp->x_m - ap->eskf.ego_pos[0];
            ey = wp->y_m - ap->eskf.ego_pos[1];
            dist_xy = hypotf(ex, ey);
        }

        /* Early visual handoff ONLY once centered near the final Base-sector waypoint
         * (dist_xy < 3.0 m) with target strictly ahead (never hand off mid-corridor!). */
        if (ap->wp_idx + 1 >= ap->cfg.waypoint_count && dist_xy < 3.0f &&
            ap->eskf.target_locked && ap->eskf.last_vis_kind == VISION_LAMP_PAIR &&
            ap->eskf.vis_updates >= 5 && now_ms <= ap->eskf.last_vis_ms + 250 &&
            ap->eskf.x[0] > 1.0f && fabsf(ap->eskf.x[1]) < 2.5f) {
            float r_vis = hypotf(ap->eskf.x[0], ap->eskf.x[1]);
            if (r_vis < 5.2f) {
                set_state(ap, AP_STANDOFF_ALIGN, now_ms, "early_4pt_lock");
                redispatch = 1;
                break;
            }
        }
        /* Direct green-beacon handoff once past the initial obstacle-clearing waypoint:
         *  - Pad 2 / Pad 1: straight line after wp[0] is 100% obstacle-free -> hand off
         *    immediately once Base green beacon locks (zero reliance on optical-flow odom!).
         *  - 20m cross-arena: hand off after wp[0] if optical flow is degraded/absent OR
         *    once on the final Base-sector leg (eliminates long-distance odom drift!). */
        int green_corridor = ap->eskf.green_locked && ap->eskf.green_streak >= 3 &&
                             now_ms <= ap->eskf.last_green_ms + 450 &&
                             ap->eskf.green_ray_w[0] > 0.35f;
        int clear_for_green = (ap->wp_idx >= 1 && ap->cfg.profile != AP_PROFILE_CROSS_ARENA_20M) ||
                              (ap->wp_idx >= 1 && !ap->eskf.flow_valid) ||
                              (ap->wp_idx + 1 >= ap->cfg.waypoint_count && (dist_xy < 3.2f || ap->eskf.green_area_px >= 600.0f));
        if (green_corridor && clear_for_green) {
            ap->funnel_center_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg -
                                                 ap->eskf.green_yaw_rad * RAD2DEG);
            set_state(ap, AP_LONG_RANGE_FUNNEL, now_ms, "green_beacon_handoff");
            redispatch = 1;
            break;
        }

        /* Smooth cruise velocity toward waypoint, gracefully capped under heavy 1S sag
         * so high-R_int packs never collapse into the 55 W terminal voltage knee. */
        float v_cruise = clipf(ap->cfg.cruise_speed_m_s, 1.2f, 3.5f);
        if (ap->battery_filtered_v < 2.92f) {
            float sag_frac = clipf((2.92f - ap->battery_filtered_v) / 0.32f, 0.0f, 1.0f);
            v_cruise = fminf(v_cruise, 2.55f - 0.50f * sag_frac);
        }
        float spd_des = fminf(v_cruise, fmaxf(0.55f, 1.35f * dist_xy));
        float ux = (dist_xy > 1e-3f) ? (ex / dist_xy) : 1.0f;
        float uy = (dist_xy > 1e-3f) ? (ey / dist_xy) : 0.0f;
        float vx_des = spd_des * ux;
        float vy_des = spd_des * uy;

        /* Altitude tracking + hard anti-collision AGL floor protection.
         * When ToF is absent, avoid open-loop rocket climbs above the camera's -6.5 deg
         * bottom FOV edge (which would hide the Base green beacon below the image!). */
        float z_cmd = wp->z_arena_m;
        if (ap->eskf.tof_valid && ap->eskf.h_agl_m < ap->cfg.min_clearance_agl_m) {
            float lift_needed = (ap->cfg.min_clearance_agl_m - ap->eskf.h_agl_m) + 0.18f;
            z_cmd = fmaxf(z_cmd, ap->eskf.z_arena_m + lift_needed);
        }
        float vz_des, az;
        if (!ap->eskf.tof_valid && ap->eskf.green_locked && now_ms <= ap->eskf.last_green_ms + 450) {
            /* Keep green beacon safely inside camera vertical FOV during ToF-less corridor transit */
            float e_rwz = ap->eskf.green_ray_w[2] - 0.010f;
            vz_des = clipf(4.8f * e_rwz, -0.55f, 0.55f);
            az = clipf(3.2f * (vz_des - ap->eskf.x[5]) + 6.0f * ap->eskf.green_elev_rate, -2.8f, 3.2f);
        } else if (!ap->eskf.tof_valid) {
            vz_des = clipf(1.6f * (z_cmd - ap->eskf.z_arena_m), -0.55f, 0.55f);
            az = clipf(3.0f * (vz_des - ap->eskf.x[5]), -2.8f, 3.0f);
        } else {
            vz_des = clipf(2.2f * (z_cmd - ap->eskf.z_arena_m), -0.95f, 1.15f);
            az = clipf(3.8f * (vz_des - ap->eskf.x[5]), -3.5f, 6.0f);
        }

        float ax = clipf(2.6f * (vx_des - ap->eskf.x[3]), -4.2f, 4.2f);
        float ay = clipf(2.6f * (vy_des - ap->eskf.x[4]), -4.2f, 4.2f);

        /* Keep nose facing Base/launch heading while strafing around obstacles so camera
         * NEVER turns the Base green beacon out of FOV during wp[0] side-step! */
        float des_yaw = ap->eskf.launch_yaw_cw_deg;
        if (green_corridor) {
            float g_yaw = wrap_deg(ap->eskf.launch_yaw_cw_deg - ap->eskf.green_yaw_rad * RAD2DEG);
            float g_off = clipf(wrap_deg(g_yaw - ap->eskf.launch_yaw_cw_deg), -35.0f, 35.0f);
            des_yaw = wrap_deg(ap->eskf.launch_yaw_cw_deg + g_off);
        } else if (ap->wp_idx >= 1) {
            float track_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg - atan2f(uy, ux) * RAD2DEG);
            float yaw_off = clipf(wrap_deg(track_yaw_deg - ap->eskf.launch_yaw_cw_deg), -16.0f, 16.0f);
            des_yaw = wrap_deg(ap->eskf.launch_yaw_cw_deg + yaw_off);
        }

        compute_lift_first_action(ap, msp, now_ms, ax, ay, az, des_yaw, 0.36f, 3.0f, 2.0f, dt_s, out);
        break;
    }

    case AP_LONG_RANGE_FUNNEL: {
        int fresh_vis = ap->eskf.target_locked && (now_ms <= ap->eskf.last_vis_ms + 650);
        float z_aim_base = (ap->cfg.aim_altitude_m >= 0.30f) ? ap->cfg.aim_altitude_m : 1.05f;
        float z_aim = ap->eskf.target_anchored ? (z_aim_base - 0.03f) : (z_aim_base - 0.10f);

        if (fresh_vis) {
            float r_xy = hypotf(ap->eskf.x[0], ap->eskf.x[1]);
            float bear_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg -
                                          atan2f(ap->eskf.x[1], ap->eskf.x[0]) * RAD2DEG);
            /* Once < 3.8 m with 4-point ESKF lock -> transition to Standoff Align */
            if (r_xy < 3.80f && ap->eskf.last_vis_kind == VISION_LAMP_PAIR && ap->eskf.vis_updates >= 3) {
                ap->commit_ready_s = 0.0f;
                set_state(ap, AP_STANDOFF_ALIGN, now_ms, "funnel_to_standoff");
                redispatch = 1;
                break;
            }
            /* Fly smoothly along sightline toward standoff distance */
            float ux = (r_xy > 1e-3f) ? (ap->eskf.x[0] / r_xy) : 1.0f;
            float uy = (r_xy > 1e-3f) ? (ap->eskf.x[1] / r_xy) : 0.0f;
            float rem = fmaxf(0.0f, r_xy - ap->d_standoff_m);
            float spd = clipf(1.25f * rem, 0.45f, fminf(2.20f, ap->cfg.cruise_speed_m_s * 0.85f));
            float vx_des = spd * ux;
            float vy_des = spd * uy;
            /* In far range (> 4.2 m) or noisy 2-pt point-pair mode, track smooth arena altitude
             * (or green-beacon horizon elevation when ToF is absent) instead of noisy far x[2]! */
            float vz_des;
            float az;
            if ((r_xy > 4.2f || ap->eskf.last_vis_kind != VISION_LAMP_PAIR) &&
                !ap->eskf.tof_valid && ap->eskf.green_locked && now_ms <= ap->eskf.last_green_ms + 500) {
                float r_ref = 0.024f + 0.022f * clipf((ap->eskf.green_area_px - 60.0f) / 300.0f, 0.0f, 1.0f);
                float e_rwz = ap->eskf.green_ray_w[2] - r_ref;
                vz_des = clipf(5.5f * e_rwz, -0.65f, 0.75f);
                az = clipf(3.6f * (vz_des - ap->eskf.x[5]) + 8.5f * ap->eskf.green_elev_rate + ap->hover_az_trim, -3.0f, 5.2f);
            } else {
                float z_err_fn = (r_xy > 4.2f || ap->eskf.last_vis_kind != VISION_LAMP_PAIR)
                                     ? (z_aim - ap->eskf.z_arena_m)
                                     : (ap->eskf.x[2] - rel_z_standoff);
                vz_des = clipf(2.2f * z_err_fn, -0.80f, 0.90f);
                if (ap->eskf.z_arena_m < 0.45f && vz_des < 0.0f) vz_des = 0.0f;
                az = clipf(3.8f * (vz_des - ap->eskf.x[5]) + ap->hover_az_trim, -3.2f, 5.5f);
            }
            float ax = clipf(2.5f * (vx_des - ap->eskf.x[3]), -3.6f, 3.6f);
            float ay = clipf(2.5f * (vy_des - ap->eskf.x[4]), -3.6f, 3.6f);
            compute_lift_first_action(ap, msp, now_ms, ax, ay, az, bear_yaw_deg, 0.32f, 2.8f, 2.0f, dt_s, out);
        } else if (ap->funnel_backoff_s <= 0.0f &&
                   ap->eskf.green_locked && ap->eskf.green_streak >= 2 &&
                   now_ms <= ap->eskf.last_green_ms + 550 &&
                   ap->eskf.green_ray_w[0] > 0.25f) {
            /* Scale-free Base Green Beacon Homing (works from 20+ m WITH or WITHOUT MTF02P!):
             *  - Before first impact anchor (!target_anchored): fly smoothly along green sightline
             *    with PN lateral damping + zero-ToF elevation PD until 4-pt armor resolves.
             *  - After first impact anchor (target_anchored == 1): we are already right next to
             *    the Base — NEVER charge blindly forward on an edge-clipped green blob (which would
             *    ram the Base chassis!); only back off / yaw-align to reacquire 4-pt armor! */
            float t_s = (float)elapsed_ms * 0.001f;
            float green_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg -
                                           ap->eskf.green_yaw_rad * RAD2DEG);
            ap->funnel_center_yaw_deg = green_yaw_deg;
            float gx = cosf(ap->eskf.green_yaw_rad);
            float gy = sinf(ap->eskf.green_yaw_rad);
            float lx = -gy, ly = gx;
            float spd_home = 0.0f;
            float yaw_weave = 0.0f;
            if (ap->eskf.target_anchored) {
                spd_home = (ap->eskf.green_area_px > 900.0f) ? -0.55f : 0.0f;
                yaw_weave = 20.0f * sinf(2.4f * t_s);
            } else if (ap->eskf.green_area_px > 3200.0f) {
                spd_home = -0.65f;
                yaw_weave = 22.0f * sinf(2.4f * t_s);
            } else if (ap->eskf.green_area_px < 900.0f) {
                float slow = clipf(1.0f - (ap->eskf.green_area_px - 260.0f) / 700.0f, 0.35f, 1.0f);
                float v_cap = fminf(2.05f, ap->cfg.cruise_speed_m_s * 0.80f);
                spd_home = v_cap * slow;
                float weave_scale = (ap->battery_filtered_v < 2.82f) ? 0.45f : 1.0f;
                yaw_weave = weave_scale * (7.0f + 13.0f * (1.0f - slow)) * sinf(2.0f * t_s);
            } else {
                spd_home = 0.0f;
                yaw_weave = 26.0f * sinf(2.4f * t_s);
            }
            float vx_des = spd_home * gx;
            float vy_des = spd_home * gy;
            /* Scale-free PN lateral damping: green_yaw_rate = -v_perp / D -> +K*rate opposes v_perp */
            float a_perp_pn = clipf(3.2f * ap->eskf.green_yaw_rate_rad_s, -1.8f, 1.8f);
            float ax = clipf(2.4f * (vx_des - ap->eskf.x[3]) + a_perp_pn * lx, -3.2f, 3.2f);
            float ay = clipf(2.4f * (vy_des - ap->eskf.x[4]) + a_perp_pn * ly, -3.2f, 3.2f);

            float az;
            if (ap->eskf.tof_valid && ap->cfg.aim_altitude_m >= 0.30f) {
                float vz_des = clipf(2.2f * (z_aim - ap->eskf.z_arena_m), -0.80f, 0.90f);
                /* Hard AGL clearance protection over central obstacles/plinths when ToF valid */
                if (ap->eskf.h_agl_m < ap->cfg.min_clearance_agl_m) {
                    float lift_v = clipf(2.2f * (ap->cfg.min_clearance_agl_m - ap->eskf.h_agl_m + 0.15f), 0.1f, 0.9f);
                    vz_des = fmaxf(vz_des, lift_v);
                }
                az = clipf(3.6f * (vz_des - ap->eskf.x[5]) + ap->hover_az_trim, -3.0f, 5.2f);
            } else {
                /* Zero-ToF scale-free horizon elevation homing (Z_green ~ Z_armor + 0.10..0.20 m):
                 * Target r_w_z = +0.022 (far) -> +0.047 (near) holds drone ~10..25 cm below green
                 * beacon = squarely at Base armor height across the entire 20 m -> 2 m approach! */
                float r_ref = 0.022f + 0.025f * clipf((ap->eskf.green_area_px - 60.0f) / 300.0f, 0.0f, 1.0f);
                float e_rwz = ap->eskf.green_ray_w[2] - r_ref;
                float vz_des = clipf(5.8f * e_rwz, -0.65f, 0.75f);
                if (dt_s > 0.0f && dt_s <= 0.1f) {
                    float cand = clipf(ap->hover_az_trim + 1.8f * e_rwz * dt_s, -2.2f, 2.6f);
                    if ((3.6f * (vz_des - ap->eskf.x[5]) + cand <= 4.8f || e_rwz < 0.0f) &&
                        (3.6f * (vz_des - ap->eskf.x[5]) + cand >= -2.8f || e_rwz > 0.0f)) {
                        ap->hover_az_trim = cand;
                    }
                }
                az = clipf(3.6f * (vz_des - ap->eskf.x[5]) + 8.5f * ap->eskf.green_elev_rate + ap->hover_az_trim,
                           -3.0f, 5.2f);
            }
            compute_lift_first_action(ap, msp, now_ms, ax, ay, az,
                                      wrap_deg(green_yaw_deg + yaw_weave), 0.36f, 2.2f, 1.8f, dt_s, out);
        } else {
            /* Wide-angle yaw scan: +-32 deg ahead for first 2.4 s, then continuous 360 deg
             * sweep (72 deg/s) so any lateral/longitudinal drift is guaranteed to find the Base! */
            float t_s = (float)elapsed_ms * 0.001f;
            float vx_des = 0.0f, vy_des = 0.0f;
            float des_yaw;
            if (ap->funnel_backoff_s > 0.0f) {
                ap->funnel_backoff_s = fmaxf(0.0f, ap->funnel_backoff_s - dt_s);
                float cy_f = cosf(-wrap_deg(ap->funnel_center_yaw_deg - ap->eskf.launch_yaw_cw_deg) * DEG2RAD);
                float sy_f = sinf(-wrap_deg(ap->funnel_center_yaw_deg - ap->eskf.launch_yaw_cw_deg) * DEG2RAD);
                vx_des = -0.60f * cy_f;
                vy_des = -0.60f * sy_f;
                des_yaw = wrap_deg(ap->funnel_center_yaw_deg + 20.0f * sinf(2.6f * t_s));
            } else if (t_s <= 2.4f) {
                des_yaw = wrap_deg(ap->funnel_center_yaw_deg + 32.0f * sinf(2.1f * t_s));
            } else {
                des_yaw = wrap_deg(ap->funnel_center_yaw_deg + 72.0f * (t_s - 2.4f));
            }
            /* When ToF is absent and no visual anchor is visible during yaw scan, hold
             * neutral vertical velocity (vz_des = 0) instead of chasing open-loop drifted
             * z_arena_m into the ceiling or floor! */
            float vz_des = ap->eskf.tof_valid
                               ? clipf(2.2f * (z_aim - ap->eskf.z_arena_m), -0.80f, 0.90f)
                               : 0.0f;
            float ax = clipf(2.2f * (vx_des - ap->eskf.x[3]), -2.0f, 2.0f);
            float ay = clipf(2.2f * (vy_des - ap->eskf.x[4]), -2.0f, 2.0f);
            float az = clipf(3.6f * (vz_des - ap->eskf.x[5]) + ap->hover_az_trim, -2.8f, 4.2f);
            compute_lift_first_action(ap, msp, now_ms, ax, ay, az, des_yaw, 0.36f, 1.8f, 1.6f, dt_s, out);
        }
        break;
    }

    case AP_STANDOFF_ALIGN: {
        /* If visual lock is lost (> 1.6 s unanchored, OR > 2.2 s even when anchored!),
         * drop back to funnel scan at known target height (~1.05 m) instead of hovering
         * blindly forever while staring at empty air! */
        uint64_t vis_lost_thr_ms = ap->eskf.target_anchored ? 2200 : 1600;
        if (!ap->eskf.target_locked || (now_ms > ap->eskf.last_vis_ms + vis_lost_thr_ms)) {
            float r_last = hypotf(ap->eskf.x[0], ap->eskf.x[1]);
            if (ap->eskf.target_anchored) {
                float ax_a = -cosf(ap->eskf.armor_yaw_rad), ay_a = -sinf(ap->eskf.armor_yaw_rad);
                ap->funnel_center_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg -
                                                     atan2f(ay_a, ax_a) * RAD2DEG);
                ap->funnel_backoff_s = (r_last < 0.85f) ? 0.65f : 0.0f;
            } else if (ap->eskf.target_locked && r_last < 1.35f) {
                ap->funnel_center_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg -
                                                     atan2f(ap->eskf.x[1], ap->eskf.x[0]) * RAD2DEG);
                ap->funnel_backoff_s = 1.15f;
            } else {
                ap->funnel_center_yaw_deg = ap->eskf.launch_yaw_cw_deg;
                ap->funnel_backoff_s = 0.0f;
            }
            set_state(ap, AP_LONG_RANGE_FUNNEL, now_ms,
                      ap->eskf.target_anchored ? "standoff_anchored_research" : "standoff_lost_target");
            redispatch = 1;
            break;
        }

        float r_fwd, lat_left, rel_z, v_fwd, v_left, v_z;
        target_eskf_rel_in_attack_frame(&ap->eskf, &r_fwd, &lat_left, &rel_z, &v_fwd, &v_left, &v_z);

        /* Green-beacon distractor self-escape (zero effect when Base has no green light!):
         * If we already saw the Base green beacon earlier in this flight, and we are stalled
         * in standoff >= 1.35 m from an unanchored armor for > 2.2 s with ZERO green beacon
         * anywhere in the FOV, we locked onto a mid-field ground robot distractor! */
        if (ap->eskf.green_ever_seen && !ap->eskf.target_anchored &&
            elapsed_ms >= 2200 && r_fwd >= 1.35f && now_ms > ap->eskf.last_green_ms + 2200) {
            ap->eskf.target_locked = 0;
            ap->funnel_center_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg -
                                                 ap->eskf.green_yaw_rad * RAD2DEG);
            ap->funnel_backoff_s = 0.0f;
            set_state(ap, AP_LONG_RANGE_FUNNEL, now_ms, "green_distractor_escape");
            redispatch = 1;
            break;
        }
        float sig_fwd, sig_lat, sig_z;
        target_eskf_uncertainties(&ap->eskf, &sig_fwd, &sig_lat, &sig_z);
        (void)sig_fwd;

        /* Standoff setpoint: d_standoff in front of armor, lat=0, rel_z_standoff (~8-13 cm)
         * below armor center so both lamps stay squarely centered in the +14 deg up-tilted camera
         * even during braking nose-up pitch. */
        float e_fwd = r_fwd - ap->d_standoff_m;
        float e_left = lat_left;
        float e_z = rel_z - rel_z_standoff;
        /* When vision is temporarily absent (> 350 ms) and ToF is valid, hold known target
         * world altitude (~1.05 m) directly instead of integrating biased open-loop rel_z! */
        if (now_ms > ap->eskf.last_vis_ms + 350 && ap->eskf.tof_valid && ap->cfg.aim_altitude_m >= 0.30f) {
            float z_hold = (ap->eskf.target_world_anchor[2] >= 0.30f)
                               ? clipf(ap->eskf.target_world_anchor[2],
                                       ap->cfg.aim_altitude_m - 0.15f,
                                       ap->cfg.aim_altitude_m + 0.15f)
                               : ap->cfg.aim_altitude_m;
            e_z = (z_hold - ap->eskf.z_arena_m) - rel_z_standoff;
        }

        /* Unified real-flight-proven standoff gains (verified on Level 2 & Level 3 real flights:
         * 1.5 cm lateral P50, 2.0 cm vertical P50, 4/4 Level 3 bullseyes, zero 2.5 s / 5 Hz oscillation,
         * while crisp enough for <= 4.2 s Level 4/5 continuous piston re-strike cycles). */
        float vf_cap = (e_fwd > 1.20f) ? 1.15f : 0.95f;
        float vf_des = clipf(1.05f * e_fwd, -0.95f, vf_cap);
        float vl_des = clipf(1.05f * e_left, -0.85f, 0.85f);
        float vz_des = clipf(2.20f * e_z, -0.60f, 0.65f);
        float vz_err = vz_des - v_z;
        if (elapsed_ms >= 350 && ap->eskf.h_agl_m > 0.15f && dt_s > 0.0f && dt_s <= 0.1f) {
            float cand = clipf(ap->hover_az_trim + 1.40f * vz_err * dt_s, -2.20f, 2.60f);
            float p_term = 4.60f * vz_err;
            if ((p_term + cand <= 5.0f || vz_err < 0.0f) &&
                (p_term + cand >= -3.5f || vz_err > 0.0f)) {
                ap->hover_az_trim = cand;
            }
        }
        /* Stronger forward braking when entering standoff hot (prevents overshooting
         * past d_standoff into the < 0.45 m armor blind zone), and symmetric stronger
         * positive braking when arriving with residual backward retreat speed! */
        float af_min = (e_fwd < 0.45f && v_fwd > 0.65f) ? -3.80f : -2.20f;
        float af_max = (e_fwd > -0.35f && v_fwd < -0.50f) ? 3.20f : 2.20f;
        float af_atk = clipf(2.40f * (vf_des - v_fwd), af_min, af_max);
        /* Keep post-impact lateral drift tightly inside the +-0.50 m safe corridor */
        float lat_lim = (ap->eskf.target_anchored && fabsf(lat_left) > 0.30f) ? 2.65f : 2.20f;
        float al_atk = clipf(2.40f * (vl_des - v_left), -lat_lim, lat_lim);
        float az_L = clipf(4.60f * vz_err + ap->hover_az_trim, -3.5f, 5.2f);

        /* Convert attack-frame horizontal accel back to Launch-Local FLU */
        float ax_u = -cosf(ap->eskf.armor_yaw_rad), ay_u = -sinf(ap->eskf.armor_yaw_rad);
        float lx_u = -ay_u, ly_u = ax_u;
        float ax_L = af_atk * ax_u + al_atk * lx_u;
        float ay_L = af_atk * ay_u + al_atk * ly_u;

        /* Decoupled yaw: point directly at target center (NEVER coupled into al_atk!) */
        float bear_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg -
                                      atan2f(ap->eskf.x[1], ap->eskf.x[0]) * RAD2DEG);
        compute_lift_first_action(ap, msp, now_ms, ax_L, ay_L, az_L, bear_yaw_deg, 0.45f, 1.80f, 1.80f, dt_s, out);

        /* Explicit Commit Gate (all green -> COMMIT_STRIKE): crisp lateral & vertical settle
         * (never launch while sinking < -0.05 m/s, climbing > +0.12 m/s, sliding sideways,
         * or still far away from standoff!). */
        int fresh_4pt = (now_ms <= ap->eskf.last_vis_ms + 300) &&
                        (ap->eskf.last_vis_kind == VISION_LAMP_PAIR);
        int range_ok = (r_fwd >= ap->d_standoff_m - 0.25f) && (r_fwd <= ap->d_standoff_m + 0.45f);
        int geom_ok = (fabsf(lat_left) < 0.042f) && (fabsf(rel_z - rel_z_standoff) < 0.042f) &&
                      (fabsf(v_left) < 0.16f) && (v_z > -0.05f && v_z < 0.12f);
        int cov_ok = (sig_lat < 0.042f) && (sig_z < 0.042f);
        int tw_ok = (tw_avail >= 1.02f);

        if (fresh_4pt && range_ok && geom_ok && cov_ok && tw_ok) {
            ap->commit_ready_s += dt_s;
        } else {
            ap->commit_ready_s = fmaxf(0.0f, ap->commit_ready_s - 2.0f * dt_s);
        }

        /* Pendulum Turnaround Seamless Commit (post-impact anchored standoff with healthy MTF02P):
         * When crossing the turnaround apex (v_fwd in [-0.30, +0.55]) with a converging 220 ms
         * trajectory inside <4.5 cm of armor center, commit directly without dead-stop hover wait! */
        int pend_standoff_ok = 0;
        if (ap->cfg.restrike_style == AP_RESTRIKE_PENDULUM &&
            ap->cfg.flight_test_level == AP_TEST_FULL &&
            ap->eskf.target_anchored && ap->eskf.flow_valid && ap->eskf.tof_valid &&
            fresh_4pt && range_ok && cov_ok && tw_avail >= 1.04f &&
            cos_tilt >= 0.85f && v_fwd >= -0.30f && v_fwd <= 0.55f) {
            float p_lat_pred = lat_left - v_left * 0.22f;
            float p_z_pred = e_z - v_z * 0.22f;
            int p_conv = (fabsf(lat_left) < 0.078f && fabsf(p_lat_pred) < 0.045f) &&
                         (fabsf(e_z) < 0.072f && fabsf(p_z_pred) < 0.042f) &&
                         (fabsf(v_left) < 0.28f) && (v_z > -0.10f && v_z < 0.25f);
            if (p_conv) {
                ++ap->pendulum_ready_ticks;
                if (ap->pendulum_ready_ticks >= 2) pend_standoff_ok = 1;
            } else {
                ap->pendulum_ready_ticks = 0;
            }
        } else {
            ap->pendulum_ready_ticks = 0;
        }

        /* Also allow slightly relaxed fallback commit after 1.5 s ONLY once near standoff
         * (never launch prematurely from 2.1 m away, and never stall 15 s at 4.6 cm oblique!). */
        int fallback_ok = (elapsed_ms >= 1500) && fresh_4pt &&
                          (r_fwd >= fmaxf(0.60f, ap->d_standoff_m - 0.25f) &&
                           r_fwd <= ap->d_standoff_m + 0.55f) &&
                          (fabsf(lat_left) < 0.055f) && (fabsf(rel_z - rel_z_standoff) < 0.050f) &&
                          (fabsf(v_fwd) < 0.38f) && (fabsf(v_left) < 0.18f) && (v_z > -0.08f && v_z < 0.15f);

        if (ap->cfg.flight_test_level == AP_TEST_LEVEL2_STANDOFF) {
            ap->reason = (ap->commit_ready_s >= 0.08f || fallback_ok)
                             ? "level2_commit_blocked_ready"
                             : "level2_standoff_align";
            break;
        }
        if (ap->cfg.flight_test_level == AP_TEST_LEVEL3_SINGLE && ap->session_strikes_completed >= 1) {
            ap->test_hover_pos[0] = ap->eskf.ego_pos[0];
            ap->test_hover_pos[1] = ap->eskf.ego_pos[1];
            ap->test_hover_z_m = clipf(ap->eskf.z_arena_m, 0.55f, 1.35f);
            ap->test_hover_yaw_deg = msp->yaw_deg;
            ap->test_hover_anchor_set = 1;
            set_state(ap, AP_TEST_HOVER_HOLD, now_ms, "level3_single_strike_done");
            break;
        }

        if (pend_standoff_ok) {
            ap->abort_bad_s = 0.0f;
            ++ap->attack_attempts;
            ++ap->pendulum_commits;
            set_state(ap, AP_COMMIT_STRIKE, now_ms, "pendulum_standoff_commit");
        } else if (ap->commit_ready_s >= 0.08f || fallback_ok) {
            ap->abort_bad_s = 0.0f;
            ++ap->attack_attempts;
            set_state(ap, AP_COMMIT_STRIKE, now_ms, "commit_gate_green");
        }
        break;
    }

    case AP_COMMIT_STRIKE: {
        float r_fwd, lat_left, rel_z, v_fwd, v_left, v_z;
        target_eskf_rel_in_attack_frame(&ap->eskf, &r_fwd, &lat_left, &rel_z, &v_fwd, &v_left, &v_z);

        /* Early impact detection */
        if (elapsed_ms >= 140 && r_fwd < 0.65f && detect_impact_trigger(ap, msp, gravity, gyro_norm)) {
            ap->last_impact_speed_m_s = fmaxf(v_fwd, hypotf(ap->eskf.x[3], ap->eskf.x[4]));
            ++ap->impact_count;
            ++ap->session_strikes_completed;
            ap->last_impact_succeeded = 1;
            ap->last_impact_ms = now_ms;
            ap->retreat_aborted_to_funnel = 0;
            target_eskf_on_impact(&ap->eskf, msp->yaw_deg);
            set_state(ap, AP_IMPACT_ARREST, now_ms, "commit_impact");
            redispatch = 1;
            break;
        }

        /* Explicit Abort Gate while r > 0.55 m (after initial 250 ms pitch-down transient):
         * only abort if genuinely blown off the armor corridor! */
        if (elapsed_ms >= 250 && r_fwd > 0.55f) {
            float lat_pred = lat_left - v_left * 0.22f;
            float z_ramp = clipf((r_fwd - 0.35f) * 0.08f, 0.0f, rel_z_standoff);
            float z_err_line = rel_z - z_ramp;
            float z_pred = z_err_line - v_z * 0.22f;
            if (fabsf(lat_left) > 0.11f || fabsf(lat_pred) > 0.105f ||
                fabsf(z_err_line) > 0.12f || fabsf(z_pred) > 0.115f) {
                ap->abort_bad_s += dt_s;
                if (ap->abort_bad_s >= 0.22f) {
                    ap->commit_ready_s = 0.0f;
                    set_state(ap, AP_STANDOFF_ALIGN, now_ms, "abort_realign");
                    redispatch = 1;
                    break;
                }
            } else {
                ap->abort_bad_s = fmaxf(0.0f, ap->abort_bad_s - 2.0f * dt_s);
            }
        }

        /* Transition into close-range blind-zone ballistic feedforward (r <= 0.48 m) */
        if (r_fwd <= 0.48f) {
            ap->ballistic_fwd_speed_m_s = ap->v_strike_eff_m_s;
            ap->ballistic_traveled_m = 0.0f;
            ap->ballistic_hold_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg -
                                                  atan2f(ap->eskf.x[1], ap->eskf.x[0]) * RAD2DEG);
            set_state(ap, AP_TERMINAL_BALLISTIC, now_ms, "terminal_ballistic");
            redispatch = 1;
            break;
        }

        /* Decoupled strike guidance:
         *  - Forward speed tracks user-configured v_strike_eff_m_s cleanly with speed-scaled
         *    accel cap (prevents 1.2 m/s strike from slamming +19 deg pitch & overshooting to 2.1 m/s!)
         *  - Lateral accel depends ONLY on ESKF lat_left & v_left (ZERO yaw-lag coupling!)
         *  - Vertical accel drives rel_z -> -0.015 m with ducted-whoop translational lift-loss
         *    feedforward + continuous vertical trim adaptation so forward flight never droops under armor! */
        float tgo = r_fwd / fmaxf(0.90f, ap->v_strike_eff_m_s);
        float v_cmd_fwd = ap->v_strike_eff_m_s + 0.02f;
        /* 45 ms pitch-to-velocity inertial lead compensates real optical-flow & pitch-leveling lag
         * so a 1.45 m/s strike levels out near target speed instead of rocketing to 2.33 m/s! */
        float pitch_fwd_sin = sinf(clipf(msp->pitch_deg * DEG2RAD, 0.0f, 0.65f));
        float v_fwd_pred = v_fwd + pitch_fwd_sin * G_ACC * 0.045f;
        float max_af = clipf(1.9f * ap->v_strike_eff_m_s, 2.3f, 5.2f);
        float af_atk = clipf(4.6f * (v_cmd_fwd - v_fwd_pred), -3.6f, max_af);
        float vl_cmd = clipf(lat_left / fmaxf(0.24f, tgo) + 1.8f * lat_left, -1.2f, 1.2f);
        float al_atk = clipf(4.8f * (vl_cmd - v_left), -4.5f, 4.5f);
        float z_goal = rel_z + 0.010f;
        float vz_cmd = clipf(z_goal / fmaxf(0.26f, tgo) + 1.8f * z_goal, -0.80f, 0.95f);
        float vz_err = vz_cmd - v_z;
        float v_h_sq = v_fwd * v_fwd + v_left * v_left;
        float az_aero_ff = clipf(0.20f * v_h_sq, 0.0f, 1.2f);
        if (ap->eskf.h_agl_m > 0.15f && dt_s > 0.0f && dt_s <= 0.1f) {
            float cand = clipf(ap->hover_az_trim + 2.8f * vz_err * dt_s, -2.2f, 3.8f);
            float p_term = 5.6f * vz_err + az_aero_ff;
            if ((p_term + cand <= 7.0f || vz_err < 0.0f) &&
                (p_term + cand >= -3.2f || vz_err > 0.0f)) {
                ap->hover_az_trim = cand;
            }
        }
        float az_L = clipf(5.6f * vz_err + ap->hover_az_trim + az_aero_ff, -3.2f, 7.2f);

        float ax_u = -cosf(ap->eskf.armor_yaw_rad), ay_u = -sinf(ap->eskf.armor_yaw_rad);
        float lx_u = -ay_u, ly_u = ax_u;
        float ax_L = af_atk * ax_u + al_atk * lx_u;
        float ay_L = af_atk * ay_u + al_atk * ly_u;

        float bear_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg -
                                      atan2f(ap->eskf.x[1], ap->eskf.x[0]) * RAD2DEG);
        compute_lift_first_action(ap, msp, now_ms, ax_L, ay_L, az_L, bear_yaw_deg, 0.42f, 3.2f, 2.2f, dt_s, out);

        /* Optional Phase 5 strictly bounded +-15% residual hook */
        if (ap->cfg.residual_policy_enabled && in->residual_valid && r_fwd < 0.45f) {
            for (int i = 0; i < 4; ++i) {
                if (isfinite(in->residual_action[i])) {
                    float delta = clipf(in->residual_action[i], -0.15f, 0.15f);
                    out->action[i] = clipf(out->action[i] + delta, -1.0f, 1.0f);
                }
            }
        }

        if (elapsed_ms >= 2800) {
            set_state(ap, AP_STANDOFF_ALIGN, now_ms, "commit_timeout");
        }
        break;
    }

    case AP_TERMINAL_BALLISTIC: {
        float r_fwd, lat_left, rel_z, v_fwd, v_left, v_z;
        target_eskf_rel_in_attack_frame(&ap->eskf, &r_fwd, &lat_left, &rel_z, &v_fwd, &v_left, &v_z);
        ap->ballistic_traveled_m += fmaxf(0.0f, v_fwd) * dt_s;

        /* 3-in-1 impact detection OR speed-scaled blind-zone timeout (at 1.2 m/s,
         * 0.48 m takes ~400-500 ms, so scale timeout up to 820 ms instead of cutting at 460 ms!) */
        int hit = detect_impact_trigger(ap, msp, gravity, gyro_norm);
        uint64_t max_bal_ms = (uint64_t)clipf(920.0f / fmaxf(0.85f, ap->ballistic_fwd_speed_m_s), 480.0f, 920.0f);
        int timeout = (elapsed_ms >= max_bal_ms) || (ap->ballistic_traveled_m >= 0.80f);
        if (hit || timeout) {
            ap->last_impact_speed_m_s = fmaxf(v_fwd, hypotf(ap->eskf.x[3], ap->eskf.x[4]));
            ++ap->session_strikes_completed;
            if (hit) {
                ++ap->impact_count;
                ap->last_impact_succeeded = 1;
            } else {
                ++ap->miss_count;
                ap->last_impact_succeeded = 0;
            }
            ap->last_impact_ms = now_ms;
            ap->retreat_aborted_to_funnel = 0;
            target_eskf_on_impact(&ap->eskf, msp->yaw_deg);
            set_state(ap, AP_IMPACT_ARREST, now_ms, hit ? "ballistic_impact" : "ballistic_timeout");
            redispatch = 1;
            break;
        }

        /* Pure inertial ESKF ballistic punch: immune to < 0.35 m visual dropouts/blur!
         * Match AP_COMMIT_STRIKE vertical authority + duct lift-loss feedforward so throttle
         * never dips on handoff and altitude tracks armor center cleanly through impact. */
        float pitch_fwd_sin = sinf(clipf(msp->pitch_deg * DEG2RAD, 0.0f, 0.65f));
        float v_fwd_pred = v_fwd + pitch_fwd_sin * G_ACC * 0.045f;
        float max_af = clipf(1.9f * ap->ballistic_fwd_speed_m_s, 2.3f, 5.2f);
        float af_atk = clipf(4.6f * ((ap->ballistic_fwd_speed_m_s + 0.02f) - v_fwd_pred), -3.6f, max_af);
        float al_atk = clipf(4.5f * (lat_left * 3.2f - v_left), -3.8f, 3.8f);
        float vz_cmd = clipf((rel_z + 0.010f) * 3.6f, -0.80f, 0.95f);
        float vz_err = vz_cmd - v_z;
        float v_h_sq = v_fwd * v_fwd + v_left * v_left;
        float az_aero_ff = clipf(0.20f * v_h_sq, 0.0f, 1.2f);
        if (ap->eskf.h_agl_m > 0.15f && dt_s > 0.0f && dt_s <= 0.1f) {
            float cand = clipf(ap->hover_az_trim + 2.8f * vz_err * dt_s, -2.2f, 3.8f);
            float p_term = 5.6f * vz_err + az_aero_ff;
            if ((p_term + cand <= 7.0f || vz_err < 0.0f) &&
                (p_term + cand >= -3.2f || vz_err > 0.0f)) {
                ap->hover_az_trim = cand;
            }
        }
        float az_L = clipf(5.6f * vz_err + ap->hover_az_trim + az_aero_ff, -3.0f, 7.2f);

        float ax_u = -cosf(ap->eskf.armor_yaw_rad), ay_u = -sinf(ap->eskf.armor_yaw_rad);
        float lx_u = -ay_u, ly_u = ax_u;
        float ax_L = af_atk * ax_u + al_atk * lx_u;
        float ay_L = af_atk * ay_u + al_atk * ly_u;

        compute_lift_first_action(ap, msp, now_ms, ax_L, ay_L, az_L, ap->ballistic_hold_yaw_deg,
                                  0.40f, 3.0f, 1.5f, dt_s, out);
        break;
    }

    case AP_IMPACT_ARREST: {
        /* Escape-Vector Arrest (SO(3) reduced-attitude + gyro-lead precession compensation +
         * thrust-vector direction safety gating):
         *  1. Never fire full thrust while tilted into the Base or strongly sideways (prevents
         *     12 m/s^2 horizontal flings into Base structures / nearby obstacles).
         *  2. Command zero yaw rate (let Betaflight 4 kHz PID damp yaw spin cleanly without
         *     saturating the 1S 4-motor mixer and starving roll/pitch recovery).
         *  3. Propagate body-frame target thrust axis forward by telemetry+actuator lead so
         *     high-rate yaw spin (+-10 rad/s) never causes 40 deg cone precession.
         *  4. Target an immediate world-frame escape tilt away from the Base normal (regardless
         *     of post-impact yaw heading!) so leveling and retreat fuse seamlessly with zero pause. */
        float rel_yaw_rad = -wrap_deg(msp->yaw_deg - ap->eskf.launch_yaw_cw_deg) * DEG2RAD;
        float R_wb[9];
        ap_build_R_wb(msp->roll_deg, msp->pitch_deg, rel_yaw_rad, R_wb);
        float bz_w[3] = {R_wb[2], R_wb[5], R_wb[8]};

        float out_x = cosf(ap->eskf.armor_yaw_rad);
        float out_y = sinf(ap->eskf.armor_yaw_rad);
        float ax_u = -out_x, ay_u = -out_y;
        float lx_u = -ay_u, ly_u = ax_u;

        float into_base = bz_w[0] * ax_u + bz_w[1] * ay_u;
        float lat_tilt = fabsf(bz_w[0] * lx_u + bz_w[1] * ly_u);
        float tilt_rad = acosf(clipf(cos_tilt, -1.0f, 1.0f));
        if (tilt_rad > ap->arrest_peak_tilt_rad) ap->arrest_peak_tilt_rad = tilt_rad;

        float r_fwd, lat_left, rel_z, v_fwd, v_left, v_z;
        target_eskf_rel_in_attack_frame(&ap->eskf, &r_fwd, &lat_left, &rel_z, &v_fwd, &v_left, &v_z);
        (void)rel_z;

        int mtf_strong = (ap->eskf.flow_valid && ap->eskf.tof_valid);
        float rp_rate_now = hypotf(wx, wy);
        /* During violent post-impact spin (|wz| > 10 or rp_rate > 5 rad/s), prioritize pure
         * yaw-invariant upright arrest [0,0,1] first instead of chasing a 15 deg tilted escape
         * vector precessing at 1000 deg/s in body frame; blend escape smoothly as spin calms! */
        float escape_calm = clipf((11.0f - fabsf(wz)) / 5.5f, 0.0f, 1.0f) *
                            clipf((5.5f - rp_rate_now) / 3.0f, 0.0f, 1.0f);
        float a_wx = 0.0f, a_wy = 0.0f;
        if (!ap->retreat_aborted_to_funnel && ap->eskf.target_anchored && escape_calm > 0.02f) {
            /* Pull immediately away from Base along outward armor normal once spin calms */
            float taper = clipf((0.85f - r_fwd) / 0.30f, 0.0f, 1.0f);
            float a_out = (mtf_strong ? 2.55f : 1.65f) * taper * escape_calm;
            if (r_fwd < 0.40f && v_fwd > 0.15f) {
                a_out = fminf(3.00f, a_out + 0.90f * clipf(v_fwd, 0.0f, 1.0f) * escape_calm);
            }
            /* Damp lateral fling & keep inside +-0.45 m corridor when flow is healthy */
            float a_lat = ap->eskf.flow_valid
                              ? clipf(-1.80f * v_left + 1.40f * lat_left, -2.00f, 2.00f) * escape_calm
                              : 0.0f;
            a_wx = a_out * out_x + a_lat * lx_u;
            a_wy = a_out * out_y + a_lat * ly_u;
            float ah = hypotf(a_wx, a_wy);
            if (ah > 3.05f) {
                float sc = 3.05f / ah;
                a_wx *= sc;
                a_wy *= sc;
            }
        }

        float u_des_w[3] = {a_wx, a_wy, G_ACC};
        float u_norm = sqrtf(u_des_w[0] * u_des_w[0] + u_des_w[1] * u_des_w[1] + u_des_w[2] * u_des_w[2]);
        u_des_w[0] /= u_norm; u_des_w[1] /= u_norm; u_des_w[2] /= u_norm;

        /* Express desired thrust axis in body frame (R_wb^T * u_des_w) and advance by
         * telemetry+actuator lead under measured body angular velocity (including yaw spin!). */
        float u_des_b[3] = {
            R_wb[0] * u_des_w[0] + R_wb[3] * u_des_w[1] + R_wb[6] * u_des_w[2],
            R_wb[1] * u_des_w[0] + R_wb[4] * u_des_w[1] + R_wb[7] * u_des_w[2],
            R_wb[2] * u_des_w[0] + R_wb[5] * u_des_w[1] + R_wb[8] * u_des_w[2]
        };
        double att_ms = msp_attitude_sample_ms(msp);
        float att_age_s = (isfinite(att_ms) && (double)now_ms > att_ms)
                              ? clipf((float)((double)now_ms - att_ms) * 0.001f, 0.0f, 0.025f)
                              : 0.0f;
        float t_lead = att_age_s + 0.028f;
        float w_pred[3] = {
            clipf(wx, -12.0f, 12.0f),
            clipf(wy, -12.0f, 12.0f),
            clipf(wz, -12.0f, 12.0f)
        };
        rodrigues_rotate_body_vec(u_des_b, w_pred, t_lead);

        /* Geodesic reduced-attitude error from body +Z to predicted u_des_b */
        float ex = -u_des_b[1];
        float ey = u_des_b[0];
        float sin_e = hypotf(ex, ey);
        float ang_e = atan2f(sin_e, u_des_b[2]);
        float e_scale = (sin_e > 1e-4f) ? (ang_e / sin_e) : 1.0f;
        float err_rx = ex * e_scale;
        float err_ry = ey * e_scale;

        /* Well-damped reduced-attitude PD for Betaflight's ~45-55 ms real rate-loop lag:
         * prevents -6.4 rad/s whip-back overshoot through level that flips thrust into Base. */
        float max_rp = (cos_tilt < 0.65f) ? 6.0f : ((cos_tilt < 0.78f) ? 4.8f : 3.8f);
        float r_rate = clipf(4.2f * err_rx - 0.24f * wx, -max_rp, max_rp);
        float p_rate = clipf(4.2f * err_ry - 0.24f * wy, -max_rp, max_rp);
        /* Zero yaw command: let Betaflight's 4 kHz PID damp yaw spin without eating mixer headroom */
        float y_rate = 0.0f;

        /* Vertical-damped lift with Thrust-Vector Direction Safety Gating:
         *  - Keep Z safely above protruding Base skirt (Z<0.95 m) and below canopy (Z>1.10 m).
         *  - Cut thrust when pointing into Base / strongly sideways / >37 deg tilt so attitude
         *    recovers 2x faster with zero horizontal fling (~2 cm drop over 100 ms!). */
        float k_hat = clipf(ap->eskf.x[8], 0.82f, 1.15f);
        float v_inst_ar = (msp->battery_valid && isfinite(msp->battery_volts) && msp->battery_volts > 1.8f)
                              ? msp->battery_volts : ap->battery_filtered_v;
        float v_bat_ar = clipf(fmaxf(v_inst_ar, ap->battery_filtered_v), 2.65f, 4.35f);
        float f_max_ar = CANDIDATE_THRUST_MAX_N * powf(v_bat_ar / CANDIDATE_THRUST_REF_V, 2.0f);
        float mg = HARDWARE_MASS_KG * G_ACC;

        float vz_des = 0.0f;
        if (ap->eskf.tof_valid && ap->cfg.aim_altitude_m >= 0.30f) {
            float z_safe = ap->cfg.aim_altitude_m - 0.02f;
            float vz_min_ar = (ap->eskf.z_arena_m > z_safe + 0.12f || v_z > 0.65f) ? -1.15f : -0.75f;
            vz_des = clipf(2.6f * (z_safe - ap->eskf.z_arena_m), vz_min_ar, 0.90f);
        }
        float az_min_ar = (v_z > 0.55f || (ap->cfg.aim_altitude_m >= 0.30f && ap->eskf.z_arena_m > ap->cfg.aim_altitude_m + 0.14f))
                              ? -4.8f : -3.5f;
        float az_cmd = clipf(4.8f * (vz_des - v_z) + ap->hover_az_trim, az_min_ar, 6.2f);
        float f_vert = (HARDWARE_MASS_KG * (G_ACC + az_cmd)) / (k_hat * fmaxf(0.65f, cos_tilt));
        f_vert = clipf(f_vert, 0.35f * mg / k_hat, 0.88f * f_max_ar);

        float d_into = clipf((into_base - 0.25f) / 0.30f, 0.0f, 1.0f);
        float d_lat = clipf((lat_tilt - 0.38f) / 0.30f, 0.0f, 1.0f);
        float d_tilt = clipf((0.74f - cos_tilt) / 0.35f, 0.0f, 1.0f);
        float danger = fmaxf(d_into, fmaxf(d_lat, d_tilt));

        float f_cmd;
        if (cos_tilt < 0.25f) {
            f_cmd = 0.42f * mg;
        } else {
            /* Keep thrust in the Betaflight 1S torque-authority sweet spot (0.58..0.72 * mg under
             * severe tilt/into-Base danger): prevents 1.7 N horizontal flings WITHOUT starving
             * roll/pitch motor authority or dropping into 0.37 N free-fall! */
            float f_danger_cap = (0.72f - 0.14f * d_tilt) * mg / k_hat;
            if ((v_z < -0.80f && cos_tilt >= 0.55f) ||
                (ap->eskf.tof_valid && ap->eskf.h_agl_m < 0.42f && cos_tilt >= 0.72f && into_base < 0.25f)) {
                f_danger_cap = fmaxf(f_danger_cap, 0.90f * mg / k_hat);
            }
            float f_safe = f_vert + danger * (fminf(f_vert, f_danger_cap) - f_vert);
            f_cmd = clipf(f_safe, 0.52f * mg, 0.88f * f_max_ar);
        }

        out->rc_valid = 1;
        out->use_raw_sticks = 0;
        out->action[0] = clipf(2.0f * f_cmd / FLIGHT_MAX_THRUST_N - 1.0f, -1.0f, 1.0f);
        out->action[1] = r_rate / FLIGHT_MAX_RATE_RAD_S;
        out->action[2] = p_rate / FLIGHT_MAX_RATE_RAD_S;
        out->action[3] = y_rate / FLIGHT_MAX_RATE_RAD_S;
        out->thrust_n = f_cmd;
        ap->last_thrust_n = f_cmd;

        float f_max_live = CANDIDATE_THRUST_MAX_N *
                           powf(clipf(v_inst_ar, 2.55f, 4.35f) / CANDIDATE_THRUST_REF_V, 2.0f);
        target_eskf_push_thrust(&ap->eskf, fminf(f_cmd, f_max_live), dt_s);

        /* Yaw-decoupled fast exit into RETREAT_RESET: check roll/pitch rate & safe thrust
         * hemisphere rather than waiting for residual yaw spin wz to decay completely! */
        float rp_rate = hypotf(wx, wy);
        uint64_t min_dwell_ms = (ap->arrest_peak_tilt_rad > 0.55f) ? 95 : 55;
        int safe_dir = (into_base < 0.05f && lat_tilt < 0.32f);
        int recovered = (elapsed_ms >= min_dwell_ms && cos_tilt >= 0.82f && rp_rate < 2.8f && safe_dir) ||
                        (elapsed_ms >= 900 && cos_tilt >= 0.75f);
        if (recovered) {
            if (ap->retreat_aborted_to_funnel) {
                ap->retreat_aborted_to_funnel = 0;
                ap->funnel_center_yaw_deg = ap->eskf.launch_yaw_cw_deg;
                set_state(ap, AP_LONG_RANGE_FUNNEL, now_ms, "secondary_arrest_to_funnel");
            } else {
                ap->retreat_traveled_m = 0.0f;
                /* Respect 1..2 m backward space limit; stay conservative when MTF02P is degraded.
                 * Cap normal retreat target at 1.25 m (always inside standoff commit gate even when
                 * sag raises d_standoff_m to 1.36 m, saving ~0.35 s per cycle!). */
                ap->retreat_target_m = mtf_strong
                                           ? clipf(ap->d_standoff_m, 0.85f, 1.25f)
                                           : clipf(ap->d_standoff_m, 0.85f, 1.10f);
                ap->retreat_seen_fresh = 0;
                ap->retreat_braking_phase = 0;
                ap->retreat_yaw_calm = (fabsf(wz) < 3.0f) ? 1 : 0;
                ap->pendulum_ready_ticks = 0;
                set_state(ap, AP_RETREAT_RESET, now_ms,
                          (elapsed_ms >= 900) ? "arrest_timeout_retreat" : "arrest_escape_ready");
            }
            redispatch = 1;
        }
        break;
    }

    case AP_RETREAT_RESET: {
        /* Secondary collision guard (yaw-spin-safe): ignore residual primary-impact wz spin
         * until yaw rate has calmed below 3 rad/s, while still catching any real shock/tilt. */
        if (fabsf(wz) < 3.0f) ap->retreat_yaw_calm = 1;
        float sec_gyro = ap->retreat_yaw_calm ? gyro_norm : hypotf(wx, wy);
        if (elapsed_ms >= 160 && detect_impact_trigger(ap, msp, gravity, sec_gyro)) {
            ap->retreat_aborted_to_funnel = 1;
            set_state(ap, AP_IMPACT_ARREST, now_ms, "retreat_secondary_impact");
            redispatch = 1;
            break;
        }
        float r_fwd, lat_left, rel_z, v_fwd, v_left, v_z;
        target_eskf_rel_in_attack_frame(&ap->eskf, &r_fwd, &lat_left, &rel_z, &v_fwd, &v_left, &v_z);
        ap->retreat_traveled_m += fmaxf(0.0f, -v_fwd) * dt_s;

        int mtf_strong = (ap->eskf.flow_valid && ap->eskf.tof_valid);
        int allow_pendulum = (ap->cfg.restrike_style == AP_RESTRIKE_PENDULUM) &&
                             (ap->cfg.flight_test_level == AP_TEST_FULL) &&
                             mtf_strong;
        int pend_near_aligned = allow_pendulum && ap->retreat_seen_fresh &&
                                (fabsf(lat_left) < 0.095f) &&
                                (fabsf(rel_z - rel_z_standoff) < 0.095f);
        float r_est = ap->retreat_seen_fresh ? r_fwd : fmaxf(r_fwd, 0.14f + ap->retreat_traveled_m);

        /* Two-Phase Retreat (solves +14 deg camera blindness during backward pitch!):
         *  - Phase A (pull-back escape): crisp backward pull away from Base blind zone.
         *  - Phase B (pitch-forward braking & visual catch): start braking ~0.38 m ahead of
         *    standoff with positive nose-down pitch (+6..+16 deg), aiming the +14 deg camera
         *    dead-level at the armor so 4-pt PnP locks cleanly at the turnaround apex! */
        float r_brake_trigger = mtf_strong
                                    ? fmaxf(0.45f, ap->retreat_target_m - 0.38f)
                                    : fmaxf(0.42f, ap->retreat_target_m - 0.42f);
        if (!ap->retreat_braking_phase) {
            int brake_time_cap = mtf_strong
                                     ? (elapsed_ms >= 900)
                                     : (!ap->eskf.flow_valid ? (elapsed_ms >= 500) : (elapsed_ms >= 750));
            if (r_est >= r_brake_trigger || brake_time_cap) {
                ap->retreat_braking_phase = 1;
            }
        }

        /* Climb-first floor guard ONLY when genuinely near the arena floor (z_arena_m < 0.45 m),
         * NEVER when at Z ~ 1.0 m directly above the protruding Base skirt or canopy (where ToF
         * h_agl_m reads 0.15..0.44 m and zeroing vf_des would trap the drone on top of the Base)! */
        int near_floor_guard = (ap->eskf.z_arena_m < 0.45f) &&
                               (!ap->eskf.tof_valid || ap->eskf.h_agl_m < 0.45f);
        float v_ret_max = mtf_strong
                              ? clipf(ap->cfg.retreat_speed_m_s, 0.90f, 1.65f)
                              : clipf(ap->cfg.retreat_speed_m_s, 0.75f, 1.00f);
        /* Hard rear wall inside user's 1..2 m backward space, and +-0.45 m lateral corridor */
        float r_hard_rear = fminf(ap->retreat_target_m + 0.22f, 1.58f);

        float vf_des = 0.0f, vl_des = 0.0f;
        float d_rem = ap->retreat_target_m - r_est;
        if (!near_floor_guard) {
            if (!ap->retreat_braking_phase) {
                /* Phase A: brisk pull-back + calm lateral damping.
                 * While blind (!retreat_seen_fresh), damp lateral velocity gently instead of
                 * slinging sideways at +-1.1 m/s chasing unconfirmed post-impact odometry! */
                vf_des = -v_ret_max;
                if (!ap->retreat_seen_fresh) {
                    vl_des = (r_est >= 0.35f || fabsf(lat_left) > 0.25f)
                                 ? clipf(0.75f * lat_left, -0.42f, 0.42f)
                                 : 0.0f;
                } else if (r_est < 0.35f && fabsf(lat_left) <= 0.22f) {
                    vl_des = 0.0f;
                } else {
                    float lat_g_a = (fabsf(lat_left) > 0.26f) ? 1.80f : 1.40f;
                    vl_des = clipf(lat_g_a * lat_left, -0.85f, 0.85f);
                }
            } else {
                /* Phase B: clean single-loop kinematic braking catch & corridor centering */
                if (r_est >= r_hard_rear) {
                    vf_des = clipf(1.80f * (r_est - ap->retreat_target_m), 0.25f, 1.15f);
                } else if (d_rem > 0.06f) {
                    float a_brk = mtf_strong ? 1.85f : 1.40f;
                    vf_des = -fminf(v_ret_max, sqrtf(2.0f * a_brk * (d_rem - 0.04f)));
                    /* Ensure nose-down pitch during catch if armor hasn't re-locked yet */
                    if (!ap->retreat_seen_fresh && v_fwd < -0.35f) {
                        vf_des = fmaxf(vf_des, -0.55f);
                    }
                } else if (pend_near_aligned) {
                    /* Smoothly pull through v_fwd=0 with gentle positive pitch for pendulum commit */
                    vf_des = clipf(0.16f + 1.40f * (r_est - ap->retreat_target_m), 0.06f, 0.55f);
                } else {
                    vf_des = clipf(1.40f * (r_est - ap->retreat_target_m), -0.25f, 0.55f);
                }
                if (!ap->retreat_seen_fresh) {
                    vl_des = clipf(0.85f * lat_left, -0.50f, 0.50f);
                } else {
                    float lat_gain = (fabsf(lat_left) > 0.24f) ? 2.00f : 1.50f;
                    vl_des = clipf(lat_gain * lat_left, -0.85f, 0.85f);
                }
                if (fabsf(lat_left) > 0.35f) {
                    vf_des = fmaxf(vf_des, -0.25f);
                }
            }
        }

        float vz_des;
        float az_min_ret = -3.5f;
        if (ap->retreat_seen_fresh) {
            int high_bounce = (rel_z < -0.18f && v_z > 0.25f);
            float vz_min_r = high_bounce ? -1.05f : -0.80f;
            if (high_bounce) az_min_ret = -4.2f;
            float vz_max_r = (ap->eskf.vis_streak >= 3) ? 0.80f : 0.65f;
            vz_des = clipf(2.3f * (rel_z - rel_z_standoff), vz_min_r, vz_max_r);
        } else if (!ap->eskf.tof_valid && ap->eskf.green_locked && now_ms <= ap->eskf.last_green_ms + 450) {
            float e_rwz = ap->eskf.green_ray_w[2] - 0.055f;
            vz_des = clipf(5.0f * e_rwz, -0.65f, 0.80f);
        } else if (!ap->eskf.tof_valid) {
            vz_des = 0.0f;
        } else {
            /* Camera-geometry-matched retreat altitude before 4-pt lock: stay high (aim-0.02 m)
             * near the Base skirt (r < 0.25 m), then dip subtly (up to -0.06 m when thrust margin
             * is healthy, -0.02 m on sagged batteries) once clear (r >= 0.45 m) so both armor lamps
             * sit inside the +14 deg camera without ever sacrificing climb margin on weak 1S packs! */
            float dip_extra = (tw_avail >= 1.15f) ? 0.045f : 0.005f;
            float dip = 0.02f + dip_extra * clipf((r_est - 0.25f) / 0.20f, 0.0f, 1.0f);
            float z_ret_tgt = (ap->cfg.aim_altitude_m >= 0.30f)
                                  ? (ap->cfg.aim_altitude_m - dip)
                                  : ap->eskf.z_arena_m;
            int high_bounce = ((ap->eskf.z_arena_m - z_ret_tgt) > 0.18f && v_z > 0.25f);
            float vz_min_r = high_bounce ? -1.05f : -0.85f;
            if (high_bounce) az_min_ret = -4.2f;
            vz_des = clipf(2.4f * (z_ret_tgt - ap->eskf.z_arena_m), vz_min_r, 0.80f);
        }

        /* Keep Phase B pitch gentle enough to hold armor in +14 deg FOV, while allowing
         * -1.50 m/s^2 if still short of standoff (prevents ever stalling short of dist_ok!). */
        float af_min;
        if (ap->retreat_braking_phase) {
            af_min = (d_rem > 0.14f && v_fwd > -0.35f) ? -1.50f : -0.75f;
        } else {
            af_min = (v_fwd > 0.05f) ? -3.40f : (mtf_strong ? -2.90f : -2.20f);
        }
        float af_max = ap->retreat_braking_phase ? 4.20f : 2.60f;
        float af_atk = clipf(3.0f * (vf_des - v_fwd), af_min, af_max);
        float al_lim = !ap->retreat_seen_fresh
                           ? 2.00f
                           : ((fabsf(lat_left) > 0.25f || fabsf(v_left) > 0.55f) ? 2.80f : 2.40f);
        float al_atk = clipf(2.6f * (vl_des - v_left), -al_lim, al_lim);
        float az_L = clipf(4.6f * (vz_des - v_z) + ap->hover_az_trim, az_min_ret, 5.8f);

        float ax_u = -cosf(ap->eskf.armor_yaw_rad), ay_u = -sinf(ap->eskf.armor_yaw_rad);
        float lx_u = -ay_u, ly_u = ax_u;
        float ax_L = af_atk * ax_u + al_atk * lx_u;
        float ay_L = af_atk * ay_u + al_atk * ly_u;

        /* Face anchored armor attack heading directly — NEVER let a +-0.55 m sideways-offset
         * close-range green beacon hijack yaw by 25..35 deg and turn the armor out of FOV! */
        float attack_yaw_deg = wrap_deg(ap->eskf.launch_yaw_cw_deg - atan2f(ay_u, ax_u) * RAD2DEG);
        float des_yaw = attack_yaw_deg;
        if (ap->retreat_seen_fresh && now_ms <= ap->eskf.last_vis_ms + 300) {
            des_yaw = wrap_deg(ap->eskf.launch_yaw_cw_deg - atan2f(ap->eskf.x[1], ap->eskf.x[0]) * RAD2DEG);
        } else if (elapsed_ms >= 850) {
            des_yaw = wrap_deg(attack_yaw_deg + 22.0f * sinf(2.8f * (float)(elapsed_ms - 850) * 0.001f));
        } else if (ap->eskf.green_locked && now_ms <= ap->eskf.last_green_ms + 400) {
            float g_yaw = wrap_deg(ap->eskf.launch_yaw_cw_deg - ap->eskf.green_yaw_rad * RAD2DEG);
            float g_off = clipf(wrap_deg(g_yaw - attack_yaw_deg), -10.0f, 10.0f);
            des_yaw = wrap_deg(attack_yaw_deg + g_off);
        }

        int retreat_sinking = (v_z < -0.25f) ||
                              (ap->cfg.aim_altitude_m >= 0.30f && ap->eskf.z_arena_m < ap->cfg.aim_altitude_m - 0.14f);
        float max_tilt_ret = retreat_sinking ? 0.30f : 0.34f;
        compute_lift_first_action(ap, msp, now_ms, ax_L, ay_L, az_L, des_yaw, max_tilt_ret, 3.6f, 3.8f, dt_s, out);

        int dist_ok = (r_fwd >= ap->retreat_target_m - 0.16f) ||
                      (ap->retreat_traveled_m >= ap->retreat_target_m - 0.10f);
        if (ap->cfg.flight_test_level == AP_TEST_LEVEL3_SINGLE && ap->session_strikes_completed >= 1) {
            if ((elapsed_ms >= 450 && dist_ok) || elapsed_ms >= 1300) {
                ap->test_hover_pos[0] = ap->eskf.ego_pos[0];
                ap->test_hover_pos[1] = ap->eskf.ego_pos[1];
                /* Hold current arena height cleanly (works for both floor & hand-launch!) */
                ap->test_hover_z_m = clipf(ap->eskf.z_arena_m, 0.55f, 1.35f);
                ap->test_hover_yaw_deg = attack_yaw_deg;
                ap->test_hover_anchor_set = 1;
                set_state(ap, AP_TEST_HOVER_HOLD, now_ms, "level3_single_strike_done");
            }
            break;
        }

        /* Optional Pendulum Turnaround Seamless Commit (only in AP_TEST_FULL with healthy MTF02P):
         * During pitch-forward braking at the turnaround apex (v_fwd crossing 0), the drone is
         * ALREADY pitched nose-down with clear 4-pt visual lock. If all geometry & covariance
         * gates are green, accelerate straight into the next strike without pausing to hover! */
        if (allow_pendulum && ap->retreat_braking_phase && elapsed_ms >= 240 && ap->retreat_seen_fresh) {
            float sig_fwd_p, sig_lat_p, sig_z_p;
            target_eskf_uncertainties(&ap->eskf, &sig_fwd_p, &sig_lat_p, &sig_z_p);
            (void)sig_fwd_p;
            int p_vis = (now_ms <= ap->eskf.last_vis_ms + 220) &&
                        (ap->eskf.last_vis_kind == VISION_LAMP_PAIR) &&
                        (ap->eskf.vis_streak >= 3);
            int p_rng = (r_fwd >= fmaxf(0.70f, ap->d_standoff_m - 0.22f)) &&
                        (r_fwd <= ap->d_standoff_m + 0.45f);
            int p_apex = (v_fwd >= -0.35f) && (v_fwd <= 0.55f);
            float p_lat_pred = lat_left - v_left * 0.22f;
            float p_z_err = rel_z - rel_z_standoff;
            float p_z_pred = p_z_err - v_z * 0.22f;
            int p_geom = (fabsf(lat_left) < 0.085f && fabsf(p_lat_pred) < 0.050f) &&
                         (fabsf(p_z_err) < 0.080f && fabsf(p_z_pred) < 0.045f) &&
                         (fabsf(v_left) < 0.30f) && (v_z > -0.12f && v_z < 0.30f);
            int p_cov = (sig_lat_p < 0.045f) && (sig_z_p < 0.045f) &&
                        (tw_avail >= 1.04f) && (cos_tilt >= 0.85f);
            if (p_vis && p_rng && p_apex && p_geom && p_cov) {
                ++ap->pendulum_ready_ticks;
                if (ap->pendulum_ready_ticks >= 2) {
                    ap->abort_bad_s = 0.0f;
                    ++ap->attack_attempts;
                    ++ap->pendulum_commits;
                    set_state(ap, AP_COMMIT_STRIKE, now_ms, "pendulum_turnaround_commit");
                    redispatch = 1;
                    break;
                }
            } else {
                ap->pendulum_ready_ticks = 0;
            }
        } else {
            ap->pendulum_ready_ticks = 0;
        }

        /* Conservative standoff handoff (also automatic fallback if pendulum apex wasn't centered
         * or MTF02P is degraded). Only hold inside RETREAT for pendulum turnaround when the drone
         * is actually near-aligned (< 9.5 cm lateral & vertical); if off-axis (e.g. oblique bounce),
         * hand off cleanly to AP_STANDOFF_ALIGN with zero extra delay! */
        int handoff_vel_ok = pend_near_aligned
                                 ? (v_fwd >= 0.18f || elapsed_ms >= 1450)
                                 : (v_fwd >= -0.55f || elapsed_ms >= 1150);
        int handoff_ready = ap->retreat_braking_phase && dist_ok && ap->retreat_seen_fresh &&
                            (elapsed_ms >= 260) && (ap->pendulum_ready_ticks == 0) &&
                            handoff_vel_ok;
        uint64_t retreat_timeout_ms = ap->retreat_seen_fresh ? 1650 : 1450;
        if (handoff_ready) {
            ap->commit_ready_s = 0.0f;
            set_state(ap, AP_STANDOFF_ALIGN, now_ms, "retreat_reacquired");
        } else if (elapsed_ms >= retreat_timeout_ms) {
            if (ap->retreat_seen_fresh) {
                ap->commit_ready_s = 0.0f;
                set_state(ap, AP_STANDOFF_ALIGN, now_ms, "retreat_timeout_align");
            } else {
                ap->funnel_center_yaw_deg = attack_yaw_deg;
                ap->funnel_backoff_s = (r_fwd < ap->d_standoff_m - 0.15f) ? (mtf_strong ? 0.55f : 0.35f) : 0.0f;
                set_state(ap, AP_LONG_RANGE_FUNNEL, now_ms, "retreat_research");
            }
        }
        break;
    }

    case AP_GROUND_TURTLE: {
        uint64_t sub_ms = (now_ms >= ap->turtle_substate_ms) ? (now_ms - ap->turtle_substate_ms) : 0;
        out->rc_valid = 1;
        out->use_raw_sticks = 1;
        if (ap->turtle_substate == 0) {
            /* Disarm dwell before requesting CrashFlip */
            out->fc_mode = DRONE_FC_MODE_HOLD_DISARM;
            if (!in->fc_armed && sub_ms >= 220) {
                ap->turtle_substate = 1;
                ap->turtle_substate_ms = now_ms;
                ++ap->turtle_attempts;
            }
        } else if (ap->turtle_substate == 1) {
            /* CrashFlip roll pulse */
            out->fc_mode = DRONE_FC_MODE_CRASHFLIP;
            if (in->fc_crashflip) {
                out->raw_semantic_rc[0] = (uint16_t)(1500 + ap->turtle_direction * 420);
                out->raw_semantic_rc[3] = 1000;
            }
            if (cos_tilt > 0.72f || sub_ms >= 520) {
                ap->turtle_substate = 2;
                ap->turtle_substate_ms = now_ms;
                if (cos_tilt > 0.72f) ++ap->total_turtle_flips;
            }
        } else {
            /* Settle & re-arm normally */
            out->fc_mode = DRONE_FC_MODE_NORMAL;
            if (cos_tilt > 0.82f && gyro_norm < 1.2f && sub_ms >= 650) {
                if (ap->cfg.flight_test_level == AP_TEST_LEVEL3_SINGLE && ap->session_strikes_completed >= 1) {
                    set_state(ap, AP_LANDED_DONE, now_ms, "level3_turtle_disarm");
                } else {
                    ap->midflight_relaunch = 1;
                    ap->takeoff_target_z_m = ap->eskf.z_arena_m + 0.55f;
                    set_state(ap, AP_TAKEOFF_CLIMB, now_ms, "turtle_recovered");
                }
            } else if (sub_ms >= 1400) {
                if (ap->turtle_attempts < ap->cfg.max_turtle_attempts && cos_tilt < 0.5f) {
                    ap->turtle_direction = -ap->turtle_direction;
                    ap->turtle_substate = 0;
                    ap->turtle_substate_ms = now_ms;
                } else {
                    set_state(ap, AP_FAULT_DISARM, now_ms, "turtle_failed");
                }
            }
        }
        break;
    }

    case AP_LOW_BAT_LAND: {
        float vz_des = -0.35f;
        float az = clipf(3.5f * (vz_des - ap->eskf.x[5]), -3.0f, 4.0f);
        float ax = clipf(-2.5f * ap->eskf.x[3], -2.0f, 2.0f);
        float ay = clipf(-2.5f * ap->eskf.x[4], -2.0f, 2.0f);
        compute_lift_first_action(ap, msp, now_ms, ax, ay, az, msp->yaw_deg, 0.22f, 2.0f, 1.5f, dt_s, out);
        int near_ground = (ap->eskf.tof_valid && ap->eskf.h_agl_m < 0.08f) ||
                          (!ap->eskf.tof_valid && elapsed_ms >= 2200 && msp->mission_supported &&
                           fabsf((msp->mission_accel_g[2] - ap->eskf.acc_bias_g[2]) - 1.0f) < 0.12f &&
                           gyro_norm < 0.35f) ||
                          elapsed_ms >= 7000;
        if (near_ground && fabsf(ap->eskf.x[5]) < 0.25f) {
            if (!ap->touchdown_since_ms) ap->touchdown_since_ms = now_ms;
            if (now_ms - ap->touchdown_since_ms >= 350) {
                ap->landed = 1;
                set_state(ap, AP_LANDED_DONE, now_ms, "landed");
            }
        } else {
            ap->touchdown_since_ms = 0;
        }
        break;
    }

    case AP_TEST_HOVER_HOLD: {
        if (!ap->test_hover_anchor_set) {
            ap->test_hover_pos[0] = ap->eskf.ego_pos[0];
            ap->test_hover_pos[1] = ap->eskf.ego_pos[1];
            ap->test_hover_z_m = fmaxf(ap->eskf.z_launch_m + 0.50f, ap->eskf.z_arena_m);
            ap->test_hover_yaw_deg = msp->yaw_deg;
            ap->test_hover_anchor_set = 1;
        }
        float ex = ap->test_hover_pos[0] - ap->eskf.ego_pos[0];
        float ey = ap->test_hover_pos[1] - ap->eskf.ego_pos[1];
        float ez = ap->test_hover_z_m - ap->eskf.z_arena_m;
        float vx_use = ap->eskf.flow_vel_valid ? ap->eskf.flow_vel[0] : ap->eskf.x[3];
        float vy_use = ap->eskf.flow_vel_valid ? ap->eskf.flow_vel[1] : ap->eskf.x[4];
        /* Critically/overdamped horizontal law matching flight-proven position_hold.c (v14):
         * linear gain 2.40 * 0.55 = 1.32 s^-2 position, 2.40 s^-1 velocity (zeta = 1.05),
         * bounded active control +-1.60 m/s^2 (~9.3 deg physical) + gentle anti-windup I. */
        float vx_des = clipf(0.55f * ex, -0.55f, 0.55f);
        float vy_des = clipf(0.55f * ey, -0.55f, 0.55f);
        float vz_des = clipf(2.20f * ez, -0.50f, 0.55f);
        float vz_err = vz_des - ap->eskf.x[5];
        if (elapsed_ms >= 500 && ap->eskf.h_agl_m > 0.15f && dt_s > 0.0f && dt_s <= 0.1f) {
            float ax_p = 2.40f * (vx_des - vx_use);
            float ay_p = 2.40f * (vy_des - vy_use);
            float cx = clipf(ap->hover_ax_trim + 0.35f * ex * dt_s, -1.20f, 1.20f);
            float cy_t = clipf(ap->hover_ay_trim + 0.35f * ey * dt_s, -1.20f, 1.20f);
            if ((ax_p + cx <= 1.55f || ex < 0.0f) && (ax_p + cx >= -1.55f || ex > 0.0f))
                ap->hover_ax_trim = cx;
            if ((ay_p + cy_t <= 1.55f || ey < 0.0f) && (ay_p + cy_t >= -1.55f || ey > 0.0f))
                ap->hover_ay_trim = cy_t;
        }
        /* Bounded additive vertical hover bias with anti-windup (matches position_hold.c):
         * absorbs steady-state battery/weight mismatch cleanly without multiplicative k_hat pogo.
         * Wait 1.0 s after entering AP_TEST_HOVER_HOLD so hand-launch hold never winds it up. */
        if (elapsed_ms >= 1000 && ap->eskf.h_agl_m > 0.15f && dt_s > 0.0f && dt_s <= 0.1f) {
            float cand = clipf(ap->hover_az_trim + 1.80f * vz_err * dt_s, -2.20f, 2.20f);
            float p_term = 4.80f * vz_err;
            if ((p_term + cand <= 4.5f || vz_err < 0.0f) &&
                (p_term + cand >= -3.5f || vz_err > 0.0f)) {
                ap->hover_az_trim = cand;
            }
        }
        float ax = clipf(2.40f * (vx_des - vx_use) + ap->hover_ax_trim, -1.60f, 1.60f);
        float ay = clipf(2.40f * (vy_des - vy_use) + ap->hover_ay_trim, -1.60f, 1.60f);
        float az = clipf(4.8f * vz_err + ap->hover_az_trim, -3.5f, 4.5f);
        /* 0.45 rad (~25.8 deg) total BF-frame tilt cap lets active braking (+-9.3 deg)
         * remain completely unsaturated even if Betaflight AHRS drifts up to 18-20 deg
         * under prop vibration while the physical drone stays level; 1.25 rad/s rate cap
         * matches position_hold.c's smooth 1.2 rad/s attitude slew. */
        compute_lift_first_action(ap, msp, now_ms, ax, ay, az, ap->test_hover_yaw_deg,
                                  0.45f, 1.25f, 1.5f, dt_s, out);
        break;
    }

    case AP_LANDED_DONE:
    case AP_FAULT_DISARM:
    default:
        out->fc_mode = DRONE_FC_MODE_HOLD_DISARM;
        out->rc_valid = 1;
        out->action[0] = -1.0f;
        break;
    }
    if (!redispatch) break;
    } /* end fsm_pass */

    /* Populate rich telemetry fields */
    out->state = ap->state;
    out->reason = ap->reason;
    out->d_standoff_m = ap->d_standoff_m;
    out->speed_capped_by_tw = ap->speed_capped_by_tw;
    out->impact_speed_est_m_s = ap->last_impact_speed_m_s;
    out->k_hat = ap->eskf.x[8];
    target_eskf_uncertainties(&ap->eskf, NULL, &out->sigma_lat_m, &out->sigma_z_m);
    return 0;
}
