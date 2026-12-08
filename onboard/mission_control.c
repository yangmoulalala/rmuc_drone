#include "mission_control.h"
#include "flight_control.h"
#include "hardware_config.h"

#include <math.h>
#include <string.h>

#define GRAV 9.81f
#define DEG2RAD 0.01745329251994329577f
#define RAD2DEG 57.295779513082320876f
#define PI_F 3.14159265358979323846f
#define MAX_RANGE_MM 6000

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
    return 0.90f;
}

static float resolve_aim_altitude(const MissionController *mc)
{
    int have_vis_z = mc && mc->est.target_init && isfinite(mc->est.target_pos_m[2]);
    float vis_z = have_vis_z ? clipf(mc->est.target_pos_m[2], 0.35f, 2.50f) : 1.05f;
    if (mc && isfinite(mc->cfg.aim_altitude_m) && mc->cfg.aim_altitude_m >= 0.30f) {
        float cfg_z = clipf(mc->cfg.aim_altitude_m, 0.30f, 3.00f);
        /* Smoothly blend configured aim height toward visual 3D target Z as range closes:
         * - Far range (>3.2 m): ignore noisy pitch-coupled Z so high-speed sprint never dives early.
         * - Mid-to-close range (3.2->1.8 m): ramp weight 0->1 as triangulated Z converges.
         * - Terminal (<0.55 m): keep converged target_pos_m[2] instead of snapping back to cfg_z! */
        if (have_vis_z && mc->est.last_vis_range_m > 0.0f && mc->est.last_vis_range_m <= 3.2f &&
            mc->est.lock_score >= 2.2f) {
            float w_range = clipf((3.2f - mc->est.last_vis_range_m) / 1.4f, 0.0f, 1.0f);
            float down_lim = mc->est.floor_mode ? 0.55f : 0.18f;
            float blend = (mc->est.floor_mode ? 0.85f : 0.70f) * w_range;
            float ref_z = clipf(vis_z, fmaxf(0.40f, cfg_z - down_lim), cfg_z + 0.30f);
            return cfg_z + blend * (ref_z - cfg_z);
        }
        return cfg_z;
    }
    if (have_vis_z)
        return vis_z;
    return 1.05f;
}

void mission_config_default(MissionConfig *cfg)
{
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->takeoff_altitude_m = 0.35f;
    cfg->search_altitude_m = 0.0f;
    cfg->aim_altitude_m = 1.05f;
    cfg->min_attack_height_m = 0.40f;
    cfg->approach_speed_m_s = 2.45f;
    cfg->cruise_speed_m_s = 3.95f;
    cfg->ram_speed_m_s = 2.25f;
    cfg->retreat_speed_m_s = 1.65f;
    cfg->hit_retreat_dist_m = 0.82f;
    cfg->miss_retreat_dist_m = 1.15f;
    cfg->miss_retreat_alt_boost_m = 0.06f;
    cfg->max_retreat_behind_origin_m = 1.20f;
    cfg->search_yaw_rate_deg_s = 72.0f;
    cfg->impact_fwd_decel_g = 2.00f;
    cfg->impact_combo_fwd_g = 1.12f;
    cfg->impact_combo_gyro_rad_s = 1.35f;
    cfg->impact_total_fallback_g = 3.20f;
    cfg->low_battery_volts = 2.80f;
    cfg->low_battery_confirm_ms = 2500;
    cfg->max_turtle_attempts = 3;
    cfg->turtle_pulse_ms = 650;
    cfg->turtle_stick_deflection = 0.72f;
    cfg->use_s55_approach = 0;
    cfg->route_mode = MISSION_ROUTE_AUTO;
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
    strike_estimator_reset(&mc->est);
    mc->est.floor_mode = (kept.route_mode == MISSION_ROUTE_FLOOR_SEARCH);
    mc->drag_c1_est = mc->est.drag_c1_est;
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
    if (next == MISSION_SEARCH)
        mc->search_anchor_set = 0;
    if (next == MISSION_APPROACH)
        mc->seen_in_approach = 0;
    if (next == MISSION_GROUND_RECOVER) {
        mc->est.trim_fwd_m_s2 *= 0.25f;
        mc->est.trim_left_m_s2 *= 0.25f;
    }
    mc->reason = reason ? reason : mission_state_name(next);
}

static int range_is_close_fresh(const Mtf02Sample *s, uint64_t now_ms)
{
    if (!s || !s->range_received_ms || now_ms < s->range_received_ms ||
        now_ms - s->range_received_ms > MTF02_MAX_AGE_MS)
        return 0;
    return s->range_quality && s->distance_mm > 0 && s->distance_mm <= MAX_RANGE_MM;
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

static float compute_vertical_accel(MissionController *mc, const MspClient *msp,
                                    float target_vz, float vertical_cos,
                                    float step_dt, int update_integral,
                                    float *thrust_out)
{
    float flim = force_limit_for_battery(msp);
    float cos_safe = fmaxf(0.50f, vertical_cos);
    float speed_err = target_vz - mc->est.vz_m_s;
    float p_acc = 6.2f * speed_err;
    float az_max = fminf(7.5f, flim * cos_safe / FLIGHT_MASS_KG - GRAV);
    if (update_integral && step_dt > 0.0f && step_dt <= 0.1f) {
        float next_i = clipf(mc->vertical_integral + 3.2f * speed_err * step_dt, -2.5f, 4.2f);
        if ((p_acc + next_i <= az_max || speed_err < 0.0f) &&
            (p_acc + next_i >= -4.5f || speed_err > 0.0f)) {
            mc->vertical_integral = next_i;
        }
        if (fabsf(mc->est.vz_m_s) < 0.20f && fabsf(target_vz) < 0.15f && vertical_cos > 0.90f) {
            if (!mc->hover_bias_valid) {
                mc->learned_hover_bias = mc->vertical_integral;
                mc->hover_bias_valid = 1;
            } else {
                mc->learned_hover_bias += 0.04f * (mc->vertical_integral - mc->learned_hover_bias);
            }
        }
    }
    float az = clipf(p_acc + mc->vertical_integral, -4.8f, az_max);
    float wanted = clipf(FLIGHT_MASS_KG * (GRAV + az) / cos_safe, 0.0f, flim);
    float next = step_dt > 0.0f ?
                 clipf(wanted, mc->thrust_n - 11.0f * step_dt, mc->thrust_n + 10.0f * step_dt) :
                 wanted;
    mc->thrust_n = next;
    if (thrust_out) *thrust_out = next;
    return GRAV + az;
}

/* Exact nonlinear SO(3) acceleration -> (roll, pitch) + outer-loop rate command */
static void accel_body_to_rates_and_thrust(MissionController *mc, const MspClient *msp,
                                           float a_fwd_cmd, float a_left_cmd,
                                           float target_vz, float yaw_rate_cmd,
                                           float max_tilt_rad, float att_kp,
                                           float max_rp_rate, float vertical_cos,
                                           float step_dt, int update_z_int,
                                           float *thrust_out, float rates_out[3])
{
    float a_up = fmaxf(4.2f, compute_vertical_accel(mc, msp, target_vz, vertical_cos,
                                                    step_dt, update_z_int, thrust_out));
    float flim = force_limit_for_battery(msp);
    /* Battery-aware thrust-tilt envelope matched to the measured 1S ceiling (2.05 N @ 3.5 V):
     * reserve 92% of real usable thrust for vertical lift so low-voltage flight (<3.2 V)
     * automatically trims horizontal tilt instead of diving toward the floor. */
    float v_eff = (msp && isfinite(msp->battery_volts) && msp->battery_volts > 0.0f) ?
                  fmaxf(2.60f, msp->battery_volts) : 3.5f;
    float sc = v_eff / 3.5f;
    float f_real_ceil = fminf(flim, 2.05f * sc * sc);
    float req_fz = FLIGHT_MASS_KG * fmaxf(GRAV * 0.90f, a_up);
    float max_h_bat = (0.94f * f_real_ceil > req_fz) ?
        sqrtf((0.94f * f_real_ceil) * (0.94f * f_real_ceil) - req_fz * req_fz) / FLIGHT_MASS_KG : 1.5f;
    float eff_max_tilt = max_tilt_rad;
    if ((target_vz > 0.30f && mc->est.vz_m_s < -0.25f) ||
        (*thrust_out > 0.88f * flim && target_vz > 0.10f)) {
        eff_max_tilt = fminf(eff_max_tilt, 0.28f);
    }
    float max_h = fminf(a_up * tanf(eff_max_tilt), fmaxf(1.5f, max_h_bat));
    float h_mag = hypotf(a_fwd_cmd, a_left_cmd);
    if (h_mag > max_h && h_mag > 1e-4f) {
        float s = max_h / h_mag;
        a_fwd_cmd *= s;
        a_left_cmd *= s;
    }
    float target_pitch = atan2f(a_fwd_cmd, a_up);
    float target_roll = atan2f(-a_left_cmd, hypotf(a_up, a_fwd_cmd));

    float vec_force = FLIGHT_MASS_KG * sqrtf(a_fwd_cmd * a_fwd_cmd +
                                             a_left_cmd * a_left_cmd +
                                             a_up * a_up);
    if (*thrust_out < vec_force)
        *thrust_out = fminf(flim, step_dt > 0.0f ?
                            fminf(vec_force, mc->thrust_n + 11.0f * step_dt) : vec_force);
    mc->thrust_n = *thrust_out;

    float roll_now = mc->est.pred_att_deg[0] * DEG2RAD;
    float pitch_now = mc->est.pred_att_deg[1] * DEG2RAD;
    const float kd_cap = 0.125f;
    /* Exact 3D Euler kinematic decoupling (dp = wy*cos(r) - wz*sin(r),
     * dr = wx + tan(p)*(sin(r)*wy + cos(r)*wz)) eliminates 90-deg roll<->pitch
     * gyroscopic precession during continuous yaw-360 search spin! */
    float wz_now = clipf(msp->rates_rad_s[2], -3.5f, 3.5f);
    float cr = fmaxf(0.50f, cosf(roll_now));
    float sr = sinf(roll_now);
    float tp = tanf(clipf(pitch_now, -0.75f, 0.75f));
    float dr_meas = msp->rates_rad_s[0] + tp * (sr * msp->rates_rad_s[1] + cr * wz_now);
    float dp_meas = cr * msp->rates_rad_s[1] - sr * wz_now;
    float dr_des = att_kp * (target_roll - roll_now) - kd_cap * dr_meas;
    float dp_des = att_kp * (target_pitch - pitch_now) - kd_cap * dp_meas;
    float wy_cmd = (dp_des + sr * wz_now) / cr;
    float wx_cmd = dr_des - tp * (sr * wy_cmd + cr * wz_now);
    rates_out[0] = clipf(wx_cmd, -max_rp_rate, max_rp_rate);
    rates_out[1] = clipf(wy_cmd, -max_rp_rate, max_rp_rate);
    rates_out[2] = clipf(yaw_rate_cmd, -3.2f, 3.2f);
}

/* Omnidirectional horizontal impact detector (catches frontal -X AND oblique/side Base hits
 * while still rejecting pure vertical 1.8g prop vibration!) */
static int detect_impact(const MissionController *mc, const MspClient *msp,
                         uint64_t now_ms, int in_close_zone)
{
    if (!msp) return 0;
    int fresh = msp->mission_supported && msp->last_mission_ms &&
                now_ms >= msp->last_mission_ms && now_ms - msp->last_mission_ms <= 140 &&
                (msp->mission_fc_flags & DRONE_MISSION_FLAG_ACCEL_VALID);
    if (!fresh) return 0;

    float total_peak_g = msp->mission_impact_peak_g;
    float fwd_decel_g = msp->mission_forward_decel_peak_g;
    float g_b[3];
    flight_gravity(msp->roll_deg, msp->pitch_deg, g_b);
    float lx = msp->mission_accel_g[0] + g_b[0];
    float ly = msp->mission_accel_g[1] + g_b[1];
    float lz = msp->mission_accel_g[2] + g_b[2];
    float lin_g = sqrtf(lx * lx + ly * ly + lz * lz);
    float horiz_g = hypotf(fmaxf(0.0f, -lx), fabsf(ly));
    if (lin_g > total_peak_g) total_peak_g = lin_g;
    if (-lx > fwd_decel_g) fwd_decel_g = -lx;

    if (fwd_decel_g >= mc->cfg.impact_fwd_decel_g) return 1;
    if (in_close_zone && fwd_decel_g >= fminf(mc->cfg.impact_fwd_decel_g, 1.35f))
        return 1;

    float gyro_norm = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                            msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                            msp->rates_rad_s[2] * msp->rates_rad_s[2]);
    if (fwd_decel_g >= mc->cfg.impact_combo_fwd_g && gyro_norm >= mc->cfg.impact_combo_gyro_rad_s)
        return 1;
    if (in_close_zone && horiz_g >= 1.38f && gyro_norm >= 0.85f)
        return 1;
    /* Fallback total-G trigger requires either close-zone proximity or real horizontal
     * deceleration so mid-air roll oscillations with fwd_decel_g == 0 never false-fire. */
    if (total_peak_g >= mc->cfg.impact_total_fallback_g && gyro_norm >= 1.15f &&
        (in_close_zone || fwd_decel_g >= 0.70f || horiz_g >= 1.35f))
        return 1;
    return 0;
}

static void update_battery_monitor(MissionController *mc, const MspClient *msp,
                                   uint64_t now_ms, float step_dt)
{
    if (!msp || !msp->battery_valid || !isfinite(msp->battery_volts) || msp->battery_volts < 1.0f)
        return;
    float f_hov = FLIGHT_MASS_KG * GRAV;
    float thrust_ratio = (f_hov > 0.1f && mc->thrust_n > 1.05f * f_hov) ?
                         clipf(mc->thrust_n / f_hov, 1.0f, 2.2f) : 1.0f;
    float power_excess = (thrust_ratio > 1.05f) ?
                         clipf(thrust_ratio * sqrtf(thrust_ratio) - 1.0f, 0.0f, 1.4f) : 0.0f;
    float v_comp = msp->battery_volts + 0.55f * power_excess;
    if (!mc->battery_filter_init) {
        mc->battery_filtered_v = v_comp;
        mc->battery_filter_init = 1;
    } else if (step_dt > 0.0f) {
        float alpha = step_dt / (1.20f + step_dt);
        mc->battery_filtered_v += alpha * (v_comp - mc->battery_filtered_v);
    }
    if (mc->battery_filtered_v < mc->cfg.low_battery_volts) {
        if (!mc->low_battery_since_ms) mc->low_battery_since_ms = now_ms;
        if (now_ms >= mc->low_battery_since_ms &&
            now_ms - mc->low_battery_since_ms >= mc->cfg.low_battery_confirm_ms)
            mc->low_battery_latched = 1;
    } else {
        mc->low_battery_since_ms = 0;
    }
}

static int detect_ground_crash(MissionController *mc, uint64_t now_ms,
                               float cos_tilt, float height_m, int range_fresh,
                               int allow_flat_ground)
{
    int inverted = cos_tilt < 0.25f;
    int sideways_low = cos_tilt < 0.65f && (!range_fresh || height_m < 0.16f);
    int flat_ground = allow_flat_ground && range_fresh && height_m < 0.085f &&
                      fabsf(mc->est.vz_m_s) < 0.18f;

    if (inverted) { if (!mc->inverted_since_ms) mc->inverted_since_ms = now_ms; }
    else mc->inverted_since_ms = 0;

    if (sideways_low) { if (!mc->ground_crash_since_ms) mc->ground_crash_since_ms = now_ms; }
    else mc->ground_crash_since_ms = 0;

    if (flat_ground) { if (!mc->low_height_since_ms) mc->low_height_since_ms = now_ms; }
    else mc->low_height_since_ms = 0;

    if (mc->inverted_since_ms && now_ms - mc->inverted_since_ms >= 220) return 1;
    if (mc->ground_crash_since_ms && now_ms - mc->ground_crash_since_ms >= 350) return 1;
    if (mc->low_height_since_ms && now_ms - mc->low_height_since_ms >= 420) return 1;
    return 0;
}

static void sync_telemetry_mirrors(MissionController *mc)
{
    mc->vertical = mc->est.vertical;
    mc->vertical_initialized = mc->est.vertical_init;
    mc->height_m = mc->est.arena_z_m;
    mc->vertical_speed_m_s = mc->est.vz_m_s;
    mc->vel_fwd_m_s = mc->est.vel_fwd_m_s;
    mc->vel_left_m_s = mc->est.vel_left_m_s;
    mc->vis_vel_fwd_m_s = mc->est.vis_vel_fwd_m_s;
    mc->vis_vel_left_m_s = mc->est.vis_vel_left_m_s;
    mc->lateral_trim_m_s2 = -mc->est.trim_left_m_s2;
    mc->drag_c1_est = mc->est.drag_c1_est;
    mc->flow_valid = mc->est.flow_valid;
}

static void pack_action_output(MissionController *mc, MissionOutput *out,
                               float thrust_n, const float rates[3],
                               uint8_t fc_mode, int bypass_box,
                               MissionState state, const char *reason, float step_dt)
{
    strike_estimator_push_cmd(&mc->est, thrust_n, step_dt);
    sync_telemetry_mirrors(mc);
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

static void pack_raw_output(MissionController *mc, MissionOutput *out,
                            uint16_t roll, uint16_t pitch, uint16_t yaw, uint16_t throttle,
                            uint8_t fc_mode, MissionState state, const char *reason)
{
    sync_telemetry_mirrors(mc);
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
    mc->landing_hover_force_n = fmaxf(0.65f, FLIGHT_MASS_KG * (GRAV + mc->vertical_integral));
    mc->landing_settle_force_n = mc->landing_hover_force_n;
    mc->touchdown_since_ms = 0;
    mc->land_range_bad_since_ms = 0;
    mc->land_open_quiet_since_ms = 0;
    mc->height_target_m = mc->est.arena_z_m;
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

    const int telem_ok = msp->mission_supported && msp->last_mission_ms &&
                         now_ms >= msp->last_mission_ms && now_ms - msp->last_mission_ms <= 250;
    const int override_on = msp_mode_active(msp, 50);
    const int failsafe = msp_failsafe_active(msp);
    const int fc_armed = msp_mode_active(msp, 0) ||
                         (telem_ok && (msp->mission_fc_flags & DRONE_MISSION_FLAG_ARMED));
    const int fc_crashflip = telem_ok && (msp->mission_fc_flags & DRONE_MISSION_FLAG_CRASHFLIP_ACTIVE);
    const int fc_interlock = telem_ok && (msp->mission_fc_flags & DRONE_MISSION_FLAG_INTERLOCK_OK);
    const int engaged = override_on && !failsafe && telem_ok && (fc_armed || fc_interlock);

    if (!engaged || !msp->attitude_valid || !msp->imu_valid) {
        MissionConfig kept = mc->cfg;
        mission_reset(mc, &kept);
        out->rc_valid = 0;
        out->fc_mode = DRONE_FC_MODE_NORMAL;
        out->state = MISSION_IDLE;
        out->reason = !override_on ? "manual_control" :
                      failsafe ? "fc_failsafe" :
                      !telem_ok ? "fc_mission_telemetry_required" : "disarmed";
        return 0;
    }

    float step_dt = (mc->last_step_ms && now_ms > mc->last_step_ms) ?
                    clipf((now_ms - mc->last_step_ms) * 0.001f, 0.0f, 0.1f) : 0.0142857f;
    mc->last_step_ms = now_ms;

    if (!mc->est.initialized && mc->state != MISSION_IDLE) {
        strike_estimator_start_session(&mc->est, msp->yaw_deg, mc->height_m > 0.0f ? mc->height_m : 0.035f);
        if (mc->height_m >= 0.25f) {
            mc->thrust_n = FLIGHT_MASS_KG * GRAV;
            strike_estimator_push_cmd(&mc->est, mc->thrust_n, 0.02f);
        }
        if (mc->vertical_initialized) {
            mc->est.vertical = mc->vertical;
            mc->est.vertical_init = 1;
        }
    }

    float g_b[3];
    flight_gravity(msp->roll_deg, msp->pitch_deg, g_b);
    float cos_tilt = -g_b[2];
    float vertical_cos = cosf(msp->roll_deg * DEG2RAD) * cosf(msp->pitch_deg * DEG2RAD);
    int r_close_fresh = range_is_close_fresh(mtf, now_ms) && vertical_cos > 0.65f;

    MissionVisionInput vis = {0};
    if (vision) vis = *vision;
    if (vis.camera_fault) mc->camera_fault_latched = 1;
    if (mc->camera_fault_latched) { vis.present = 0; vis.stable = 0; }

    float dist_target_xy = mc->est.target_init ?
        hypotf(mc->est.target_pos_m[0] - mc->est.pos_x_m,
               mc->est.target_pos_m[1] - mc->est.pos_y_m) : 99.0f;
    int near_base_zone = (dist_target_xy < 0.78f) || (mc->est.last_vis_range_m < 0.78f);
    int suppress_upward_step =
        (mc->state == MISSION_TERMINAL_RAM) ||
        (mc->state == MISSION_IMPACT_RECOVER) ||
        (mc->state == MISSION_MISS_BRAKE && near_base_zone) ||
        (mc->state == MISSION_RETREAT &&
         (dist_target_xy < 0.78f ||
          (!mc->est.target_init && now_ms >= mc->state_entered_ms && now_ms - mc->state_entered_ms < 300))) ||
        (mc->state == MISSION_SEARCH && mc->est.base_anchored && dist_target_xy < 0.78f) ||
        (mc->state == MISSION_APPROACH && near_base_zone);

    int lp = vis.lamp_pair > 0 ? vis.lamp_pair : 1;
    mc->est.floor_mode = (mc->cfg.route_mode == MISSION_ROUTE_FLOOR_SEARCH);
    if (mc->state == MISSION_GROUND_RECOVER || mc->state == MISSION_TURTLE_PREP ||
        mc->state == MISSION_TURTLE_FLIP || mc->state == MISSION_TURTLE_SETTLE) {
        mc->est.last_ms = now_ms;
    } else {
        strike_estimator_step(&mc->est, now_ms, step_dt, msp, mtf,
                              mtf_alignment, mtf_rotation_deg,
                              suppress_upward_step,
                              vis.new_frame, vis.present, lp, vis.uv, vis.range_m);
    }
    update_battery_monitor(mc, msp, now_ms, step_dt);
    sync_telemetry_mirrors(mc);

    /* ── Entry from IDLE ── */
    if (mc->state == MISSION_IDLE) {
        strike_estimator_start_session(&mc->est, msp->yaw_deg, r_close_fresh ?
                                       mtf->distance_mm * 0.001f * vertical_cos : 0.035f);
        mc->yaw_target_deg = msp->yaw_deg;
        mc->approach_yaw_deg = msp->yaw_deg;
        mc->vertical_integral = mc->hover_bias_valid ? mc->learned_hover_bias : 0.0f;
        mc->thrust_n = 0.0f;
        if (mc->low_battery_latched || mc->camera_fault_latched) {
            enter_state(mc, MISSION_LANDED_DONE, now_ms,
                        mc->camera_fault_latched ? "camera_fault_at_start" : "low_battery_at_start");
        } else if (cos_tilt < 0.70f) {
            enter_state(mc, MISSION_GROUND_RECOVER, now_ms, "inverted_at_start");
        } else if (r_close_fresh && mtf->distance_mm * 0.001f * vertical_cos >= 0.35f) {
            float h0 = mtf->distance_mm * 0.001f * vertical_cos;
            strike_estimator_start_session(&mc->est, msp->yaw_deg, h0);
            strike_estimator_step(&mc->est, now_ms, step_dt, msp, mtf, mtf_alignment,
                                  mtf_rotation_deg, 0, vis.new_frame, vis.present, lp,
                                  vis.uv, vis.range_m);
            mc->thrust_n = FLIGHT_MASS_KG * GRAV / fmaxf(0.65f, cos_tilt);
            if ((vis.stable && mc->est.target_init) || mc->est.target_locked) {
                ++mc->attack_attempts;
                enter_state(mc, MISSION_APPROACH, now_ms, "airborne_target_locked");
            } else {
                mc->search_altitude_m = resolve_search_altitude(&mc->cfg);
                enter_state(mc, MISSION_SEARCH, now_ms, "airborne_search");
            }
        } else {
            mc->est.vertical_init = 0;
            mc->est.z_launch_m = 0.035f;
            mc->est.arena_z_m = 0.035f;
            mc->height_target_m = mc->cfg.takeoff_altitude_m;
            mc->launched_via_takeoff = 1;
            enter_state(mc, MISSION_TAKEOFF, now_ms, "takeoff_start");
        }
    }

    /* ── Global Low-Battery & Camera-Fault Autonomous Landing Trigger ── */
    if ((mc->low_battery_latched || mc->camera_fault_latched) &&
        mc->state != MISSION_LOW_BATTERY_LAND &&
        mc->state != MISSION_LANDED_DONE &&
        mc->state != MISSION_FAULT_DISARM &&
        mc->state != MISSION_GROUND_RECOVER &&
        mc->state != MISSION_TURTLE_PREP &&
        mc->state != MISSION_TURTLE_FLIP &&
        mc->state != MISSION_TURTLE_SETTLE) {
        if (mc->state == MISSION_TAKEOFF && mc->est.arena_z_m < 0.14f) {
            enter_state(mc, MISSION_LANDED_DONE, now_ms,
                        mc->camera_fault_latched ? "camera_fault_ground_stop" : "low_battery_ground_stop");
        } else {
            mc->yaw_target_deg = msp->yaw_deg;
            begin_landing(mc, now_ms,
                          mc->camera_fault_latched ? "camera_fault_landing" : "low_battery_landing");
        }
    }

    /* ── Airborne Ground-Crash Detector ── */
    if (mc->state == MISSION_SEARCH || mc->state == MISSION_APPROACH ||
        mc->state == MISSION_TERMINAL_RAM || mc->state == MISSION_IMPACT_RECOVER ||
        mc->state == MISSION_MISS_BRAKE || mc->state == MISSION_RETREAT) {
        int allow_flat = (mc->state == MISSION_IMPACT_RECOVER ||
                          (now_ms - mc->state_entered_ms >= 600));
        if (detect_ground_crash(mc, now_ms, cos_tilt, mc->est.arena_z_m, r_close_fresh, allow_flat)) {
            mc->ground_crash_since_ms = mc->inverted_since_ms = mc->low_height_since_ms = 0;
            enter_state(mc, MISSION_GROUND_RECOVER, now_ms, "ground_crash_detected");
        }
    }

    float rates[3] = {0.0f, 0.0f, 0.0f};
    float thrust = 0.0f;
    uint64_t elapsed = now_ms >= mc->state_entered_ms ? now_ms - mc->state_entered_ms : 0;
    float c1 = isfinite(mc->est.drag_c1_est) ? mc->est.drag_c1_est : 0.80f;

    /* ════════════════════════════════════════════════════════════════════════
     * 1. MISSION_TAKEOFF — Instant 0.30s Ballistic Liftoff & Pad Step-Off
     * ════════════════════════════════════════════════════════════════════════ */
    if (mc->state == MISSION_TAKEOFF) {
        if (!fc_armed || fc_crashflip) {
            mc->thrust_n = 0.0f;
            mc->state_entered_ms = now_ms;
            pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_NORMAL,
                            MISSION_TAKEOFF, "waiting_fc_arm");
            return 0;
        }
        if (mc->est.arena_z_m >= 0.28f) mc->takeoff_failures = 0;

        /* P0 ToF presence guard during liftoff */
        if (!r_close_fresh) {
            int mtf_absent = !mtf || !mtf->range_received_ms ||
                             now_ms < mtf->range_received_ms ||
                             now_ms - mtf->range_received_ms > MTF02_MAX_AGE_MS;
            int past_liftoff = mc->thrust_n >= 1.15f * FLIGHT_MASS_KG * GRAV;
            if (mtf_absent || past_liftoff) {
                if (!mc->takeoff_tof_bad_since_ms) mc->takeoff_tof_bad_since_ms = now_ms;
                uint64_t limit_ms = mtf_absent ? 250 : 420;
                if (now_ms >= mc->takeoff_tof_bad_since_ms &&
                    now_ms - mc->takeoff_tof_bad_since_ms >= limit_ms) {
                    enter_state(mc, MISSION_FAULT_DISARM, now_ms, "takeoff_tof_missing");
                    pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                                    mc->state, mc->reason);
                    return 0;
                }
            }
        } else {
            mc->takeoff_tof_bad_since_ms = 0;
        }

        if (detect_ground_crash(mc, now_ms, cos_tilt, mc->est.arena_z_m, r_close_fresh, 0) ||
            (elapsed > 2500 && mc->est.arena_z_m < 0.14f)) {
            mc->ground_crash_since_ms = mc->inverted_since_ms = mc->low_height_since_ms = 0;
            ++mc->takeoff_failures;
            if (mc->takeoff_failures >= 2 && cos_tilt >= 0.70f)
                enter_state(mc, MISSION_FAULT_DISARM, now_ms, "takeoff_liftoff_failed");
            else
                enter_state(mc, MISSION_GROUND_RECOVER, now_ms, "takeoff_tipover");
            pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                            mc->state, mc->reason);
            return 0;
        }

        /* Early strike lock ONLY on verified close target (<3.2m, never far point clutter!) */
        int safe_early_lock = (vis.present && mc->est.target_init && vis.range_m <= 3.2f && !mc->est.pad_launched &&
                               (vis.stable || (lp == 1 && mc->est.lock_score >= 1.55f)));
        if (safe_early_lock && mc->est.arena_z_m >= mc->cfg.min_attack_height_m) {
            mc->est.target_locked = 1;
            mc->approach_yaw_deg = mc->est.attack_yaw_cw_deg;
            ++mc->attack_attempts;
            enter_state(mc, MISSION_APPROACH, now_ms, "takeoff_early_strike_lock");
        } else if (mc->est.pad_launched ||
                   mc->est.arena_z_m >= fmaxf(0.22f, fminf(0.46f, mc->cfg.takeoff_altitude_m - 0.04f))) {
            mc->search_altitude_m = resolve_search_altitude(&mc->cfg);
            mc->yaw_target_deg = msp->yaw_deg;
            mc->search_swept_deg = 0.0f;
            enter_state(mc, MISSION_SEARCH, now_ms,
                        mc->est.pad_launched ? "pad_stepoff_corridor" : "takeoff_complete_transit");
        }

        if (mc->state == MISSION_TAKEOFF) {
            float flim = force_limit_for_battery(msp);
            if (mc->est.arena_z_m < 0.10f) {
                /* Crisp liftoff ramp capped at 1.78*mg to avoid vertical overshoot plunges on low takeoff_alt. */
                float min_lift = fminf(flim, 1.18f * FLIGHT_MASS_KG * GRAV);
                float max_lift = fminf(flim, 1.78f * FLIGHT_MASS_KG * GRAV);
                if (mc->thrust_n < min_lift) mc->thrust_n = min_lift;
                mc->thrust_n = clipf(mc->thrust_n + 6.5f * step_dt, min_lift, max_lift);
                rates[0] = clipf(-2.5f * (mc->est.pred_att_deg[0] * DEG2RAD) - 0.12f * msp->rates_rad_s[0], -1.8f, 1.8f);
                rates[1] = clipf(-2.5f * (mc->est.pred_att_deg[1] * DEG2RAD) - 0.12f * msp->rates_rad_s[1], -1.8f, 1.8f);
                rates[2] = 0.0f;
                pack_action_output(mc, out, mc->thrust_n, rates, DRONE_FC_MODE_NORMAL, 1,
                                   MISSION_TAKEOFF, "takeoff_ballistic_punch", step_dt);
                return 0;
            }
            float vz_des = clipf(2.8f * (mc->cfg.takeoff_altitude_m - mc->est.arena_z_m), 0.22f, 1.25f);
            float vf_des = 0.0f, vl_des = 0.0f;
            if (mc->est.arena_z_m >= 0.22f && !mc->midflight_relaunch &&
                mc->cfg.route_mode != MISSION_ROUTE_FLOOR_SEARCH &&
                !vis.present && mc->impact_count == 0) {
                vf_des = 1.65f;
                vl_des = -0.75f; /* Step briskly forward-right off the 0.59m pad! */
            }
            float af = 2.4f * (vf_des - mc->est.vel_fwd_m_s) + c1 * vf_des - mc->est.trim_fwd_m_s2;
            float al = 2.1f * (vl_des - mc->est.vel_left_m_s) + c1 * vl_des - mc->est.trim_left_m_s2;
            float y_err = wrap_deg(mc->yaw_target_deg - msp->yaw_deg) * DEG2RAD;
            float y_rate = -2.8f * y_err - 0.28f * msp->rates_rad_s[2];
            accel_body_to_rates_and_thrust(mc, msp, af, al, vz_des, y_rate,
                                           0.34f, 4.4f, 2.8f, vertical_cos, step_dt, 1,
                                           &thrust, rates);
            pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                               MISSION_TAKEOFF, "takeoff_stepoff_climb", step_dt);
            return 0;
        }
    }

    /* ════════════════════════════════════════════════════════════════════════
     * 2. MISSION_SEARCH — 3.85m/s S-Corridor Sprint OR Anchored Re-Acquire
     * ════════════════════════════════════════════════════════════════════════ */
    if (mc->state == MISSION_SEARCH) {
        int clearing_tower = (mc->est.pad_launched && mc->impact_count == 0 &&
                              mc->est.pos_x_m < 2.24f && mc->est.last_vis_range_m > 5.8f);
        if (((vis.stable && mc->est.target_init) || mc->est.target_locked) && !clearing_tower) {
            mc->est.target_locked = 1;
            mc->approach_yaw_deg = mc->est.attack_yaw_cw_deg;
            ++mc->attack_attempts;
            enter_state(mc, MISSION_APPROACH, now_ms, "transit_target_locked");
        } else {
            int corridor_active =
                !mc->midflight_relaunch &&
                (mc->cfg.route_mode == MISSION_ROUTE_CORRIDOR ||
                 (mc->cfg.route_mode == MISSION_ROUTE_AUTO && mc->est.pad_launched)) &&
                !mc->est.base_anchored && mc->impact_count == 0 && mc->est.pos_x_m < 8.5f;

            int pad_probe = !mc->midflight_relaunch &&
                            (mc->cfg.route_mode == MISSION_ROUTE_AUTO &&
                             mc->launched_via_takeoff &&
                             !mc->est.pad_launched && mc->impact_count == 0 &&
                             !vis.present && elapsed < 260 &&
                             hypotf(mc->est.pos_x_m, mc->est.pos_y_m) < 0.42f);

            if (corridor_active || pad_probe) {
                float x = mc->est.pred_pos_m[0];
                float y = mc->est.pred_pos_m[1];
                float y_des, vx_des, z_des;
                if (pad_probe) {
                    y_des = -0.65f;
                    vx_des = 1.95f;
                    z_des = resolve_search_altitude(&mc->cfg);
                } else {
                    if (x < 2.4f) {
                        y_des = -0.95f;
                    } else if (x < 6.0f) {
                        float u = (x - 2.4f) / 3.6f;
                        y_des = -0.95f * 0.5f * (1.0f + cosf(PI_F * u));
                    } else {
                        y_des = 0.0f;
                    }
                    float v_cruise = clipf(mc->cfg.cruise_speed_m_s, 2.2f, 4.1f);
                    vx_des = (x < 6.2f) ? clipf(2.8f + 0.65f * x, 2.75f, v_cruise) : 2.55f;
                    /* Smooth descent from configured takeoff height toward aim height */
                    float z_corr = clipf(resolve_aim_altitude(mc) - 0.06f, 0.45f, 2.00f);
                    float z_start = clipf((-mc->est.floor_ground_m) + mc->cfg.takeoff_altitude_m, z_corr, 2.50f);
                    z_des = clipf(z_start - 0.45f * fmaxf(0.0f, x - 0.20f), z_corr, 2.50f);
                }
                float vy_des = clipf(2.2f * (y_des - y), -2.2f, 2.2f);

                float des_yaw_cw;
                if (vis.present) {
                    des_yaw_cw = mc->est.attack_yaw_cw_deg;
                } else if (x < 1.6f) {
                    float tang_ccw = atan2f(vy_des, fmaxf(0.6f, vx_des)) * RAD2DEG;
                    des_yaw_cw = wrap_deg(mc->est.launch_yaw_cw_deg - tang_ccw);
                } else {
                    float aim_ccw = atan2f(0.0f - y, fmaxf(2.0f, 11.4f - x)) * RAD2DEG;
                    float sweep = (x > 5.8f) ? 14.0f * sinf(elapsed * 0.0055f) : 0.0f;
                    des_yaw_cw = wrap_deg(mc->est.launch_yaw_cw_deg - aim_ccw + sweep);
                }
                mc->yaw_target_deg = des_yaw_cw;

                float vf_des, vl_des;
                strike_launch_to_body_xy(&mc->est, msp->yaw_deg, vx_des, vy_des, &vf_des, &vl_des);
                float af = 2.8f * (vf_des - mc->est.vel_fwd_m_s) + c1 * vf_des - mc->est.trim_fwd_m_s2;
                float al = 2.5f * (vl_des - mc->est.vel_left_m_s) + c1 * vl_des - mc->est.trim_left_m_s2;
                float vz_des = clipf(2.5f * (z_des - mc->est.arena_z_m), -0.95f, 0.95f);
                if (r_close_fresh) {
                    float raw_clr = mtf->distance_mm * 0.001f * vertical_cos;
                    if (raw_clr < 0.54f)
                        vz_des = fmaxf(vz_des, 3.0f * (0.58f - raw_clr));
                }
                float y_err = wrap_deg(mc->yaw_target_deg - msp->yaw_deg) * DEG2RAD;
                float y_rate = clipf(-3.4f * y_err - 0.28f * msp->rates_rad_s[2], -2.8f, 2.8f);

                accel_body_to_rates_and_thrust(mc, msp, af, al, vz_des, y_rate,
                                               0.56f, 4.8f, 3.6f, vertical_cos, step_dt, 1,
                                               &thrust, rates);
                mc->height_target_m = z_des;
                pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                                   MISSION_SEARCH,
                                   pad_probe ? "transit_pad_probe" : "transit_corridor_sprint",
                                   step_dt);
                return 0;
            }

            /* Post-Hit Anchored Re-Acquire: try local +/-18 deg scan for up to 2.0s while
             * pulling back into open floor; if still no target, drop anchor and spin 360 deg! */
            if (mc->est.base_anchored && elapsed >= 2000 && !vis.present) {
                mc->est.base_anchored = 0;
                mc->est.target_locked = 0;
                mc->yaw_target_deg = msp->yaw_deg;
                mc->search_swept_deg = 0.0f;
                mc->search_anchor_set = 0;
            }
            if (mc->est.base_anchored) {
                float ay_ccw = -wrap_deg(mc->est.attack_yaw_cw_deg - mc->est.launch_yaw_cw_deg) * DEG2RAD;
                float ux = cosf(ay_ccw), uy = sinf(ay_ccw);
                float nx_b = -uy, ny_b = ux;
                /* If vision hasn't re-acquired after 0.35s, expand standoff so even if ego pos
                 * drifted forward against the Base wall, we actively pull back into FOV! */
                float extra_back = (elapsed > 350) ? clipf((elapsed - 350) * 0.0011f, 0.0f, 1.35f) : 0.0f;
                float sx = mc->est.target_pos_m[0] - (0.96f + extra_back) * ux;
                float sy = mc->est.target_pos_m[1] - (0.96f + extra_back) * uy;
                /* If overshot behind the armor plane, sidestep around the Base instead of
                 * flying straight back through the solid Base / onto its roof! */
                float dx_b = mc->est.target_pos_m[0] - mc->est.pred_pos_m[0];
                float dy_b = mc->est.target_pos_m[1] - mc->est.pred_pos_m[1];
                float d_long_b = dx_b * ux + dy_b * uy;
                float d_lat_b = -dx_b * uy + dy_b * ux; /* >0 means target is to left -> drone is on right */
                if (d_long_b < 0.10f && fabsf(d_lat_b) < 0.90f) {
                    float side_sign = (d_lat_b >= 0.0f) ? -1.0f : 1.0f;
                    sx += side_sign * 1.15f * nx_b;
                    sy += side_sign * 1.15f * ny_b;
                }

                float scan_deg = vis.present ? 0.0f : (18.0f * sinf(elapsed * 0.0048f));
                mc->yaw_target_deg = vis.present ? mc->est.attack_yaw_cw_deg :
                                     wrap_deg(mc->est.attack_yaw_cw_deg + scan_deg);

                float vx_des = clipf(2.2f * (sx - mc->est.pred_pos_m[0]), -1.45f, 1.45f);
                float vy_des = clipf(2.2f * (sy - mc->est.pred_pos_m[1]), -1.45f, 1.45f);
                /* Never fly blindly forward toward the solid Base / over its roof when
                 * vision is absent (protects against odometry drift behind target_pos_m). */
                if (!vis.present) {
                    float v_along = vx_des * ux + vy_des * uy;
                    float max_fwd = (d_long_b > 2.20f) ? 0.45f : 0.0f;
                    if (v_along > max_fwd) {
                        float dv = max_fwd - v_along;
                        vx_des += dv * ux;
                        vy_des += dv * uy;
                    }
                }
                float vf_des, vl_des;
                strike_launch_to_body_xy(&mc->est, msp->yaw_deg, vx_des, vy_des, &vf_des, &vl_des);
                float af = 2.2f * (vf_des - mc->est.vel_fwd_m_s) + c1 * vf_des - mc->est.trim_fwd_m_s2;
                float al = 2.0f * (vl_des - mc->est.vel_left_m_s) + c1 * vl_des - mc->est.trim_left_m_s2;

                float z_des = clipf(resolve_aim_altitude(mc) - 0.06f, 0.35f, 2.80f);
                mc->height_target_m = z_des;
                float vz_des = clipf(2.8f * (z_des - mc->est.arena_z_m), -1.05f, 0.75f);
                float y_err = wrap_deg(mc->yaw_target_deg - msp->yaw_deg) * DEG2RAD;
                float y_rate = clipf(-3.2f * y_err - 0.28f * msp->rates_rad_s[2], -2.6f, 2.6f);

                int allow_z_int = (d_long_b >= 0.90f);
                accel_body_to_rates_and_thrust(mc, msp, af, al, vz_des, y_rate,
                                               0.32f, 4.4f, 2.8f, vertical_cos, step_dt,
                                               allow_z_int, &thrust, rates);
                pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                                   MISSION_SEARCH, "anchored_standoff_reacquire", step_dt);
                return 0;
            }

            /* Initial / post-miss unanchored Floor Search:
             * Continuous unidirectional yaw 360 sweep! Only pause sweep to lock onto live
             * visual bearing (never stale attack_yaw_cw_deg, and ignore single-frame lp=2 clutter). */
            if (!mc->search_anchor_set) {
                mc->search_hold_x_m = mc->est.pos_x_m;
                mc->search_hold_y_m = mc->est.pos_y_m;
                mc->search_anchor_set = 1;
            }
            int search_vis_lock = vis.present && (vis.lamp_pair == 1 || vis.stable ||
                                                  mc->est.lock_score >= 1.35f);
            if (search_vis_lock) {
                float direct_left = atanf(-vis.uv[0] * 0.85408138f) + mc->est.cam_yaw_bias_rad;
                mc->yaw_target_deg = wrap_deg(msp->yaw_deg - direct_left * RAD2DEG);
            } else if (mc->cfg.search_yaw_rate_deg_s > 0.0f) {
                /* Brief 350 ms hover-settle ramp before spinning so residual takeoff/retreat
                 * velocity damps out and the hover anchor locks cleanly without orbiting. */
                float yaw_ramp = clipf((float)elapsed / 350.0f, 0.0f, 1.0f);
                float yspd = (mc->est.flow_valid ? mc->cfg.search_yaw_rate_deg_s :
                              fmaxf(mc->cfg.search_yaw_rate_deg_s, 72.0f)) * yaw_ramp;
                float dyaw = yspd * step_dt;
                /* Keep yaw_target_deg leading msp->yaw_deg smoothly without ever wrapping +/-180 deg */
                float lead = wrap_deg(mc->yaw_target_deg - msp->yaw_deg);
                if (lead < -25.0f)
                    mc->yaw_target_deg = wrap_deg(msp->yaw_deg + dyaw);
                else if (lead > 65.0f)
                    mc->yaw_target_deg = wrap_deg(msp->yaw_deg + 65.0f);
                else
                    mc->yaw_target_deg = wrap_deg(mc->yaw_target_deg + dyaw);
                mc->search_swept_deg += dyaw;
                if (mc->search_swept_deg >= 370.0f) {
                    mc->search_swept_deg = 0.0f;
                    if (mc->cfg.search_altitude_m < 0.25f)
                        mc->search_altitude_m = (mc->search_altitude_m > 0.92f) ? 0.78f : 0.96f;
                }
            }

            float z_des = mc->search_altitude_m >= 0.25f ? mc->search_altitude_m : 0.90f;
            mc->height_target_m = z_des;
            float vz_des = clipf(2.4f * (z_des - mc->est.arena_z_m), -0.65f, 0.75f);
            float ax_L = 0.0f, ay_L = 0.0f;
            if (mc->est.flow_valid) {
                float conf = mc->est.flow_confidence;
                float ex_L = mc->est.pos_x_m - mc->search_hold_x_m;
                float ey_L = mc->est.pos_y_m - mc->search_hold_y_m;
                ax_L = clipf(-1.65f * conf * ex_L - 2.85f * conf * mc->est.vel_x_m_s, -1.8f, 1.8f);
                ay_L = clipf(-1.65f * conf * ey_L - 2.85f * conf * mc->est.vel_y_m_s, -1.8f, 1.8f);
                /* Controller-only body-frame search trim (never corrupts estimator trim_fwd/left!) */
                if (step_dt > 0.0f && step_dt <= 0.1f && hypotf(ax_L, ay_L) < 1.5f &&
                    fabsf(msp->rates_rad_s[2]) < 1.65f) {
                    float pf, pl;
                    strike_launch_to_body_xy(&mc->est, msp->yaw_deg, ex_L, ey_L, &pf, &pl);
                    float ki = 0.40f * conf * step_dt;
                    mc->search_trim_fwd_m_s2 = clipf(mc->search_trim_fwd_m_s2 - ki * (mc->est.vel_fwd_m_s + 0.5f * pf), -0.65f, 0.65f);
                    mc->search_trim_left_m_s2 = clipf(mc->search_trim_left_m_s2 - ki * (mc->est.vel_left_m_s + 0.5f * pl), -0.65f, 0.65f);
                }
            }
            float af_pd, al_pd;
            strike_launch_to_body_xy(&mc->est, msp->yaw_deg, ax_L, ay_L, &af_pd, &al_pd);
            if (search_vis_lock && vis.range_m > 1.8f)
                af_pd += 1.25f;
            float af = af_pd - mc->est.trim_fwd_m_s2 + mc->search_trim_fwd_m_s2;
            float al = al_pd - mc->est.trim_left_m_s2 + mc->search_trim_left_m_s2;
            float y_err = wrap_deg(mc->yaw_target_deg - msp->yaw_deg) * DEG2RAD;
            float y_rate = clipf(-3.0f * y_err - 0.28f * msp->rates_rad_s[2], -2.2f, 2.2f);

            accel_body_to_rates_and_thrust(mc, msp, af, al, vz_des, y_rate,
                                           0.20f, 4.6f, 2.4f, vertical_cos, step_dt, 1,
                                           &thrust, rates);
            pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                               MISSION_SEARCH, search_vis_lock ? "search_locking" : "search_yaw_360",
                               step_dt);
            return 0;
        }
    }

    /* ════════════════════════════════════════════════════════════════════════
     * 3 & 4. MISSION_APPROACH + MISSION_TERMINAL_RAM — High-Speed True-PN Strike
     * ════════════════════════════════════════════════════════════════════════ */
    if (mc->state == MISSION_APPROACH) {
        elapsed = now_ms >= mc->state_entered_ms ? now_ms - mc->state_entered_ms : 0;
        if (vis.present) mc->seen_in_approach = 1;
        float dx = mc->est.target_pos_m[0] - mc->est.pred_pos_m[0];
        float dy = mc->est.target_pos_m[1] - mc->est.pred_pos_m[1];
        float d_xy = hypotf(dx, dy);
        float d_check = vis.present ? fminf(d_xy, vis.range_m) : fminf(d_xy, mc->est.last_vis_range_m);

        int close_impact_zone = !(vis.present && vis.range_m > 0.62f) &&
                                ((d_check <= 0.75f) || (!vis.present && d_check <= 1.15f));
        /* Gate impact on estimated arena_z_m >= 0.22 m (rejects floor crashes once ToF pulls
         * arena_z_m down, without blocking RMUC Base hits where ToF over the pyramid is 0.10-0.15 m). */
        int can_hit_target = mc->est.arena_z_m >= 0.22f &&
                             !(vis.present && vis.range_m > 0.75f);
        if (elapsed >= 70 && can_hit_target && (d_check <= 1.75f || mc->est.base_anchored) &&
            detect_impact(mc, msp, now_ms, close_impact_zone)) {
            ++mc->impact_count;
            mc->last_impact_succeeded = 1;
            strike_estimator_confirm_impact(&mc->est, mc->approach_yaw_deg);
            enter_state(mc, MISSION_IMPACT_RECOVER, now_ms, "impact_detected_in_approach");
            float th = 0.85f * FLIGHT_MASS_KG * GRAV / fmaxf(0.60f, cos_tilt);
            float rr = clipf(7.0f * g_b[1] - 0.30f * msp->rates_rad_s[0], -5.5f, 5.5f);
            float pr = clipf(7.5f * (-0.28f - g_b[0]) - 0.28f * msp->rates_rad_s[1], -6.5f, 6.5f);
            pack_action_output(mc, out, th, (float[3]){rr, pr, -0.4f * msp->rates_rad_s[2]},
                               DRONE_FC_MODE_NORMAL, 1, mc->state, mc->reason, step_dt);
            return 0;
        }

        if (mc->cfg.use_s55_approach && vis.present && s55_action && s55_valid) {
            float thrust_s55 = (clipf(s55_action[0], -1.0f, 1.0f) * 0.5f + 0.5f) * FLIGHT_MAX_THRUST_N;
            float r_s55[3] = {
                s55_action[1] * FLIGHT_MAX_RATE_RAD_S,
                s55_action[2] * FLIGHT_MAX_RATE_RAD_S,
                s55_action[3] * FLIGHT_MAX_RATE_RAD_S
            };
            pack_action_output(mc, out, thrust_s55, r_s55, DRONE_FC_MODE_NORMAL, 0,
                               MISSION_APPROACH, "approach_s55", step_dt);
            return 0;
        }

        uint64_t lost_ms = (mc->est.last_vis_ms && now_ms >= mc->est.last_vis_ms) ?
                           (now_ms - mc->est.last_vis_ms) : 1000;

        if (!vis.present) {
            int close_commit = mc->seen_in_approach && lost_ms <= 260 &&
                               ((mc->est.last_vis_range_m <= 0.48f) ||
                                (mc->est.last_vis_range_m <= 0.62f && mc->est.vel_fwd_m_s >= 0.55f) ||
                                (d_xy <= 0.55f && mc->est.last_vis_range_m <= 0.72f && mc->est.vel_fwd_m_s >= 0.75f));
            if (close_commit && fabsf(mc->est.last_vis_uv[0]) <= 0.85f) {
                mc->ram_entry_dist_m = clipf(fminf(d_xy, mc->est.last_vis_range_m), 0.18f, 1.05f);
                mc->ram_traveled_m = 0.0f;
                enter_state(mc, MISSION_TERMINAL_RAM, now_ms, "close_commit_ram");
            } else if (lost_ms >= 480 && (mc->est.last_vis_range_m <= 1.70f || d_xy <= 1.35f)) {
                ++mc->miss_count;
                mc->last_impact_succeeded = 0;
                enter_state(mc, MISSION_MISS_BRAKE, now_ms, "approach_near_lost_brake");
            } else if (lost_ms >= 560) {
                mc->est.target_locked = 0;
                mc->est.lock_score = fminf(mc->est.lock_score, 0.40f);
                mc->yaw_target_deg = msp->yaw_deg;
                mc->search_altitude_m = resolve_search_altitude(&mc->cfg);
                enter_state(mc, MISSION_SEARCH, now_ms, "approach_lost_reacquire");
            }
        }

        if (mc->state == MISSION_APPROACH) {
            float ref_ccw = -wrap_deg(mc->est.attack_yaw_cw_deg - mc->est.launch_yaw_cw_deg) * DEG2RAD;
            float rx = cosf(ref_ccw), ry = sinf(ref_ccw);
            float d_long_c = fmaxf(0.42f, dx * rx + dy * ry);
            float d_lat_c = clipf(-dx * ry + dy * rx, -2.5f, 2.5f);
            float safe_dx = d_long_c * rx - d_lat_c * ry;
            float safe_dy = d_long_c * ry + d_lat_c * rx;
            float s_len = hypotf(safe_dx, safe_dy);
            float ux = (s_len > 1e-4f) ? (safe_dx / s_len) : rx;
            float uy = (s_len > 1e-4f) ? (safe_dy / s_len) : ry;
            float geom_yaw = wrap_deg(mc->est.launch_yaw_cw_deg - atan2f(uy, ux) * RAD2DEG);
            if (vis.present) {
                float direct_left = atanf(-vis.uv[0] * 0.85408138f) + mc->est.cam_yaw_bias_rad;
                float direct_yaw = wrap_deg(msp->yaw_deg - direct_left * RAD2DEG);
                /* Blend direct visual bearing for nose pointing, while keeping 3D (ux, uy)
                 * aimed straight at target_pos_m for zero-miss lateral True-PN guidance! */
                mc->approach_yaw_deg = wrap_deg(geom_yaw + 0.60f * wrap_deg(direct_yaw - geom_yaw));
            } else {
                mc->approach_yaw_deg = geom_yaw;
            }

            float bearing_err_rad = -wrap_deg(mc->approach_yaw_deg - msp->yaw_deg) * DEG2RAD;
            if (vis.present) {
                float direct_left = atanf(-vis.uv[0] * 0.85408138f) + mc->est.cam_yaw_bias_rad;
                float vis_w = (d_check < 2.0f) ? 0.88f : 0.72f;
                bearing_err_rad = (1.0f - vis_w) * bearing_err_rad + vis_w * direct_left;
            }
            /* Resolve target strike height FIRST so climb-before-charge and FOV-safe pitch
             * keep the target locked in camera VFOV and prevent arriving below the armor! */
            float z_tgt = resolve_aim_altitude(mc);
            float r_eff = fmaxf(0.32f, d_check);
            float pitch_deg_now = mc->est.pred_att_deg[1];
            float eff_cam_up_rad = clipf((CAMERA_TILT_DEG - pitch_deg_now) * DEG2RAD, 0.0f, 0.14f);
            float z_fov = clipf(z_tgt - fminf(r_eff, 2.5f) * tanf(eff_cam_up_rad),
                                fmaxf(0.35f, z_tgt - 0.05f), z_tgt);
            float blend_ram = clipf((2.40f - r_eff) / 0.80f, 0.0f, 1.0f);
            float z_des = z_fov + blend_ram * (z_tgt - z_fov);
            mc->height_target_m = z_des;
            float z_deficit = z_des - mc->est.arena_z_m;
            float vz_des = clipf(3.4f * z_deficit, -0.85f, 1.15f);
            if (r_close_fresh && r_eff > 1.20f) {
                float raw_clr = mtf->distance_mm * 0.001f * vertical_cos;
                if (raw_clr < 0.50f)
                    vz_des = fmaxf(vz_des, 3.0f * (0.55f - raw_clr));
            }

            float cos_b = fmaxf(0.0f, cosf(bearing_err_rad));
            float align_scale = (d_check > 1.20f) ? (0.40f + 0.60f * cos_b * cos_b) :
                                                    (0.75f + 0.25f * cos_b);
            /* Climb-before-charge: while still significantly below target height (>0.12 m),
             * throttle forward speed so 1S lift finishes climbing BEFORE reaching the target! */
            float climb_scale = (z_deficit > 0.12f) ?
                clipf(1.0f - 1.35f * (z_deficit - 0.12f), 0.36f, 1.0f) : 1.0f;
            float base_spd = mc->cfg.approach_speed_m_s;
            float sprint_u = clipf((d_check - 1.60f) / 1.40f, 0.0f, 1.0f);
            float close_spd = mc->est.base_anchored ? fminf(base_spd, 2.15f) : fminf(base_spd, 2.25f);
            float far_spd = clipf(base_spd * 1.18f, base_spd, 3.15f);
            float target_spd = close_spd + sprint_u * (far_spd - close_spd);
            float v_close_des = clipf(target_spd * align_scale * climb_scale, 0.85f, 3.15f);

            float nx = -uy, ny = ux;
            float v_par = mc->est.pred_vel_m_s[0] * ux + mc->est.pred_vel_m_s[1] * uy;
            float v_perp = mc->est.pred_vel_m_s[0] * nx + mc->est.pred_vel_m_s[1] * ny;

            float vc_eff = fmaxf(1.25f, fmaxf(v_par, v_close_des));
            float pn_gain = clipf(4.0f * vc_eff / r_eff, 2.8f, 6.2f);
            float term_fade = clipf((r_eff - 0.22f) / 0.32f, 0.60f, 1.0f);
            float a_perp = -pn_gain * term_fade * v_perp;
            if (vis.present && r_eff > 0.25f) {
                float lat_vis = r_eff * sinf(bearing_err_rad);
                float tgo = clipf(r_eff / vc_eff, 0.20f, 1.4f);
                a_perp += clipf(3.0f * term_fade * lat_vis / (tgo * tgo), -4.8f, 4.8f);
            }
            a_perp = clipf(a_perp, -7.2f, 7.2f);
            float a_par = 3.0f * (v_close_des - v_par);

            float ax_fb = a_par * ux + a_perp * nx;
            float ay_fb = a_par * uy + a_perp * ny;
            float vdx = v_close_des * ux;
            float vdy = v_close_des * uy;

            float af_fb, al_fb, vf_des, vl_des;
            strike_launch_to_body_xy(&mc->est, msp->yaw_deg, ax_fb, ay_fb, &af_fb, &al_fb);
            strike_launch_to_body_xy(&mc->est, msp->yaw_deg, vdx, vdy, &vf_des, &vl_des);

            float af = af_fb + c1 * vf_des - mc->est.trim_fwd_m_s2;
            float al = al_fb + c1 * vl_des - mc->est.trim_left_m_s2;

            float yaw_fade = clipf((r_eff - 0.28f) / 0.50f, 0.48f, 1.0f);
            float y_rate = clipf(3.6f * yaw_fade * bearing_err_rad - 0.30f * msp->rates_rad_s[2],
                                 -2.4f, 2.4f);

            /* FOV-safe tilt ceiling: cap nose-down tilt so the target never exits the top
             * of the +14 deg camera's usable VFOV while climbing or sprinting! */
            float elev_req_rad = atan2f(fmaxf(0.0f, z_deficit), fmaxf(0.60f, r_eff));
            float fov_max_tilt = clipf((CAMERA_TILT_DEG + 10.5f) * DEG2RAD - elev_req_rad, 0.20f, 0.39f);
            if (z_deficit > 0.16f)
                fov_max_tilt = fminf(fov_max_tilt, 0.26f);
            float max_app_tilt = fminf((d_check > 0.95f) ? 0.39f : 0.34f, fov_max_tilt);
            accel_body_to_rates_and_thrust(mc, msp, af, al, vz_des, y_rate,
                                           max_app_tilt, 4.8f, 3.5f, vertical_cos, step_dt,
                                           !suppress_upward_step, &thrust, rates);
            pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                               MISSION_APPROACH,
                               vis.present ? "strike_pn_homing" : "strike_eskf_coast",
                               step_dt);
            return 0;
        }
    }

    if (mc->state == MISSION_TERMINAL_RAM) {
        elapsed = now_ms >= mc->state_entered_ms ? now_ms - mc->state_entered_ms : 0;
        if (mc->est.arena_z_m >= 0.22f && detect_impact(mc, msp, now_ms, 1)) {
            ++mc->impact_count;
            mc->last_impact_succeeded = 1;
            strike_estimator_confirm_impact(&mc->est, mc->approach_yaw_deg);
            enter_state(mc, MISSION_IMPACT_RECOVER, now_ms, "impact_detected");
            float th = 0.85f * FLIGHT_MASS_KG * GRAV / fmaxf(0.60f, cos_tilt);
            float rr = clipf(7.0f * g_b[1] - 0.30f * msp->rates_rad_s[0], -5.5f, 5.5f);
            float pr = clipf(7.5f * (-0.28f - g_b[0]) - 0.28f * msp->rates_rad_s[1], -6.5f, 6.5f);
            pack_action_output(mc, out, th, (float[3]){rr, pr, -0.5f * msp->rates_rad_s[2]},
                               DRONE_FC_MODE_NORMAL, 1, mc->state, mc->reason, step_dt);
            return 0;
        }
        if (vis.stable && vis.range_m >= 0.78f) {
            enter_state(mc, MISSION_APPROACH, now_ms, "ram_reacquired_far");
        } else {
            float v_est = fmaxf(1.2f, mc->est.vel_fwd_m_s);
            mc->ram_traveled_m += v_est * step_dt;
            float v_ram = clipf(mc->cfg.ram_speed_m_s, 1.55f, 3.40f);
            float expected_ms = clipf((mc->ram_entry_dist_m / fminf(v_ram, 2.15f)) * 1000.0f + 320.0f, 320.0f, 860.0f);
            if ((float)elapsed >= expected_ms || mc->ram_traveled_m >= mc->ram_entry_dist_m + 0.52f) {
                ++mc->miss_count;
                mc->last_impact_succeeded = 0;
                enter_state(mc, MISSION_MISS_BRAKE, now_ms, "ram_miss_overshoot");
            } else {
                float af = 2.6f * (v_ram - mc->est.vel_fwd_m_s) + c1 * v_ram - mc->est.trim_fwd_m_s2;
                float dx_ram = mc->est.target_pos_m[0] - mc->est.pred_pos_m[0];
                float dy_ram = mc->est.target_pos_m[1] - mc->est.pred_pos_m[1];
                float df_ram, dl_ram;
                strike_launch_to_body_xy(&mc->est, msp->yaw_deg, dx_ram, dy_ram, &df_ram, &dl_ram);
                float dl_err = clipf(dl_ram, -0.35f, 0.35f);
                float al = clipf(4.0f * dl_err - 2.4f * mc->est.vel_left_m_s, -3.2f, 3.2f) -
                           mc->est.trim_left_m_s2;
                float z_tgt = resolve_aim_altitude(mc);
                float vz_des = clipf(3.2f * (z_tgt - mc->est.arena_z_m), -0.80f, 0.95f);
                float y_err = wrap_deg(mc->approach_yaw_deg - msp->yaw_deg) * DEG2RAD;
                float y_rate = -2.6f * y_err - 0.30f * msp->rates_rad_s[2];
                accel_body_to_rates_and_thrust(mc, msp, af, al, vz_des, y_rate,
                                               0.46f, 4.8f, 3.4f, vertical_cos, step_dt, 0,
                                               &thrust, rates);
                pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                                   MISSION_TERMINAL_RAM, "terminal_commit_ram", step_dt);
                return 0;
            }
        }
    }

    /* ════════════════════════════════════════════════════════════════════════
     * 5 & 6. IMPACT_RECOVER + MISS_BRAKE + RETREAT — 1.4s Piston Re-Strike!
     * ════════════════════════════════════════════════════════════════════════ */
    elapsed = now_ms >= mc->state_entered_ms ? now_ms - mc->state_entered_ms : 0;
    if (mc->state == MISSION_IMPACT_RECOVER) {
        float tilt_deg = acosf(clipf(cos_tilt, -1.0f, 1.0f)) * RAD2DEG;
        float gyro_norm = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                                msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                                msp->rates_rad_s[2] * msp->rates_rad_s[2]);
        /* Snappy 95ms bounce arrest -> immediate piston retreat before crossing Base lip! */
        if ((elapsed >= 95 && tilt_deg < 24.0f && gyro_norm < 2.20f && mc->est.arena_z_m >= 0.28f) ||
            (elapsed >= 360 && tilt_deg < 28.0f && mc->est.arena_z_m >= 0.25f)) {
            float z_aim = resolve_aim_altitude(mc);
            mc->retreat_target_dist_m = mc->cfg.hit_retreat_dist_m;
            mc->retreat_traveled_m = 0.0f;
            mc->retreat_height_m = mc->est.target_init ? clipf(z_aim - 0.06f, 0.35f, 2.80f) : clipf(mc->est.arena_z_m, 0.70f, 1.15f);
            mc->yaw_target_deg = mc->est.base_anchored ? mc->est.attack_yaw_cw_deg : mc->approach_yaw_deg;
            enter_state(mc, MISSION_RETREAT, now_ms, "impact_stabilized_retreat");
        } else {
            float z_aim = resolve_aim_altitude(mc);
            float rec_z = mc->est.target_init ? clipf(z_aim - 0.14f, 0.35f, 2.80f) : clipf(mc->est.arena_z_m, 0.70f, 1.15f);
            /* Never climb during post-impact recovery; actively arrest upward armor-bevel bounce! */
            float vz_des = clipf(3.0f * (rec_z - mc->est.arena_z_m), -1.15f, 0.0f);
            if (mc->est.arena_z_m > z_aim + 0.10f && mc->hover_bias_valid)
                mc->vertical_integral += clipf(step_dt * 2.5f, 0.0f, 0.3f) * (mc->learned_hover_bias - mc->vertical_integral);
            compute_vertical_accel(mc, msp, vz_des, vertical_cos, step_dt, 0, &thrust);
            /* Stabilize attitude first using latency-predicted Euler angles & stable gains
             * (prevents the 1.8 Hz post-impact pitch/roll limit-cycle seen with raw g_b @ kp=7.8).
             * Only apply moderate nose-up braking (-10..-14 deg) once tilt is under control (<20 deg). */
            float tp = 0.0f, tr = 0.0f;
            if (tilt_deg < 20.0f) {
                tp = -0.24f;
                if (mc->est.flow_valid) {
                    float af = clipf(-2.4f * (mc->est.vel_fwd_m_s + 0.65f), -2.8f, -1.2f);
                    float al = clipf(-2.0f * mc->est.vel_left_m_s, -1.8f, 1.8f);
                    tp = clipf(atan2f(af, GRAV), -0.26f, -0.14f);
                    tr = clipf(atan2f(-al, GRAV), -0.16f, 0.16f);
                }
            }
            float roll_now = mc->est.pred_att_deg[0] * DEG2RAD;
            float pitch_now = mc->est.pred_att_deg[1] * DEG2RAD;
            float wz_now = clipf(msp->rates_rad_s[2], -3.5f, 3.5f);
            float cr = fmaxf(0.50f, cosf(roll_now));
            float sr = sinf(roll_now);
            float tan_p = tanf(clipf(pitch_now, -0.75f, 0.75f));
            float dr_meas = msp->rates_rad_s[0] + tan_p * (sr * msp->rates_rad_s[1] + cr * wz_now);
            float dp_meas = cr * msp->rates_rad_s[1] - sr * wz_now;
            float dr_des = 4.6f * (tr - roll_now) - 0.14f * dr_meas;
            float dp_des = 4.6f * (tp - pitch_now) - 0.14f * dp_meas;
            float wy_cmd = (dp_des + sr * wz_now) / cr;
            float wx_cmd = dr_des - tan_p * (sr * wy_cmd + cr * wz_now);
            rates[0] = clipf(wx_cmd, -3.2f, 3.2f);
            rates[1] = clipf(wy_cmd, -3.2f, 3.2f);
            float ref_yaw = mc->est.base_anchored ? mc->est.attack_yaw_cw_deg : mc->approach_yaw_deg;
            rates[2] = clipf(-2.4f * wrap_deg(ref_yaw - msp->yaw_deg) * DEG2RAD -
                             0.30f * msp->rates_rad_s[2], -2.2f, 2.2f);
            pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                               MISSION_IMPACT_RECOVER, "impact_stabilizing", step_dt);
            return 0;
        }
    }

    if (mc->state == MISSION_MISS_BRAKE) {
        elapsed = now_ms >= mc->state_entered_ms ? now_ms - mc->state_entered_ms : 0;
        float hspd = hypotf(mc->est.vel_fwd_m_s, mc->est.vel_left_m_s);
        if ((elapsed >= 120 && hspd < 0.45f) || elapsed >= 340) {
            float z_aim = resolve_aim_altitude(mc);
            mc->retreat_target_dist_m = mc->cfg.miss_retreat_dist_m;
            mc->retreat_traveled_m = 0.0f;
            mc->retreat_height_m = clipf(z_aim - 0.08f, 0.35f, 2.80f);
            mc->yaw_target_deg = mc->est.base_anchored ? mc->est.attack_yaw_cw_deg : mc->approach_yaw_deg;
            enter_state(mc, MISSION_RETREAT, now_ms, "miss_braked_retreat");
        } else {
            float z_aim = resolve_aim_altitude(mc);
            /* Actively brake AND pull backward so a near-Base miss never coasts onto the roof */
            float af = -3.8f * fmaxf(-0.55f, mc->est.vel_fwd_m_s) - 1.8f - mc->est.trim_fwd_m_s2;
            float al = -3.2f * mc->est.vel_left_m_s - mc->est.trim_left_m_s2;
            float vz_des = clipf(2.6f * ((z_aim - 0.08f) - mc->est.arena_z_m), -0.95f, 0.45f);
            float ref_yaw = mc->est.base_anchored ? mc->est.attack_yaw_cw_deg : mc->approach_yaw_deg;
            float y_rate = -2.8f * wrap_deg(ref_yaw - msp->yaw_deg) * DEG2RAD -
                           0.30f * msp->rates_rad_s[2];
            accel_body_to_rates_and_thrust(mc, msp, af, al, vz_des, y_rate,
                                           0.38f, 4.6f, 3.2f, vertical_cos, step_dt,
                                           !suppress_upward_step, &thrust, rates);
            pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                               MISSION_MISS_BRAKE, "miss_braking", step_dt);
            return 0;
        }
    }

    if (mc->state == MISSION_RETREAT) {
        elapsed = now_ms >= mc->state_entered_ms ? now_ms - mc->state_entered_ms : 0;
        float yaw_err_deg = wrap_deg(mc->approach_yaw_deg - msp->yaw_deg);
        float yaw_err_rad = yaw_err_deg * DEG2RAD;
        int yaw_aligned = fabsf(yaw_err_deg) <= 55.0f;

        if (mc->est.target_init) {
            float ay_ccw = -wrap_deg(mc->est.attack_yaw_cw_deg - mc->est.launch_yaw_cw_deg) * DEG2RAD;
            float ux = cosf(ay_ccw), uy = sinf(ay_ccw);
            float d_standoff = clipf(mc->retreat_target_dist_m, 0.65f, 2.50f);
            float sx = mc->est.target_pos_m[0] - d_standoff * ux;
            float sy = mc->est.target_pos_m[1] - d_standoff * uy;

            float dist_from_target = hypotf(mc->est.target_pos_m[0] - mc->est.pos_x_m,
                                            mc->est.target_pos_m[1] - mc->est.pos_y_m);
            mc->retreat_traveled_m = fmaxf(mc->retreat_traveled_m, dist_from_target - 0.10f);

            float aim_dx = mc->est.target_pos_m[0] - mc->est.pos_x_m;
            float aim_dy = mc->est.target_pos_m[1] - mc->est.pos_y_m;
            /* Bound aim_yaw within +/-26 deg of anchored attack axis so close bounce drift
             * can NEVER flip yaw 180 deg away from the one-sided Base armor! */
            float d_long_aim = fmaxf(0.65f, aim_dx * ux + aim_dy * uy);
            float d_lat_aim = clipf(-aim_dx * uy + aim_dy * ux, -0.32f, 0.32f);
            float aim_yaw_cw = wrap_deg(mc->est.attack_yaw_cw_deg - atan2f(d_lat_aim, d_long_aim) * RAD2DEG);
            int nose_on_target = fabsf(wrap_deg(aim_yaw_cw - msp->yaw_deg)) <= 26.0f;

            /* Fast piston re-strike once pulled onto open floor (>=0.74m), centered, & near strike height! */
            float z_aim_ret = resolve_aim_altitude(mc);
            if (elapsed >= 150 && dist_from_target >= 0.74f && vis.present &&
                nose_on_target && fabsf(vis.uv[0]) <= 0.24f &&
                mc->est.arena_z_m >= z_aim_ret - 0.25f && mc->est.vz_m_s > -0.35f) {
                mc->est.target_locked = 1;
                mc->approach_yaw_deg = aim_yaw_cw;
                ++mc->attack_attempts;
                enter_state(mc, MISSION_APPROACH, now_ms, "retreat_piston_restrike");
                mc->seen_in_approach = 1;
                float vz0 = clipf(3.0f * (z_aim_ret - mc->est.arena_z_m), -0.75f, 0.85f);
                accel_body_to_rates_and_thrust(mc, msp, 3.0f, 0.0f, vz0, 0.0f,
                                               0.40f, 4.0f, 2.4f, vertical_cos, step_dt, 1,
                                               &thrust, rates);
                pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                                   mc->state, mc->reason, step_dt);
                return 0;
            }
            if ((dist_from_target >= d_standoff - 0.04f && nose_on_target && elapsed >= 680) ||
                elapsed >= 1100) {
                mc->est.target_locked = 0;
                mc->est.lock_score = fminf(mc->est.lock_score, 0.75f);
                mc->yaw_target_deg = aim_yaw_cw;
                mc->search_altitude_m = clipf(resolve_aim_altitude(mc) - 0.04f, 0.35f, 2.80f);
                enter_state(mc, MISSION_SEARCH, now_ms, "retreat_done_reacquire");
            } else {
                float ex = sx - mc->est.pred_pos_m[0];
                float ey = sy - mc->est.pred_pos_m[1];
                float v_ret = clipf(mc->cfg.retreat_speed_m_s * 1.15f, 0.85f, 2.15f);
                float vx_des = clipf(2.8f * ex, -v_ret, v_ret);
                float vy_des = clipf(2.8f * ey, -v_ret, v_ret);
                /* Enforce strong immediate backward velocity along -attack_axis while close
                 * to the Base lip (<0.55 m or first 320 ms) so upward bounce never vaults onto roof! */
                if (elapsed < 320 || dist_from_target < 0.55f) {
                    float v_along = vx_des * ux + vy_des * uy;
                    if (v_along > -1.35f) {
                        float dv = -1.35f - v_along;
                        vx_des += dv * ux;
                        vy_des += dv * uy;
                    }
                }
                float vf_des, vl_des;
                strike_launch_to_body_xy(&mc->est, msp->yaw_deg, vx_des, vy_des, &vf_des, &vl_des);

                float af = 3.0f * (vf_des - mc->est.vel_fwd_m_s) + c1 * vf_des - mc->est.trim_fwd_m_s2;
                float al = 2.6f * (vl_des - mc->est.vel_left_m_s) + c1 * vl_des - mc->est.trim_left_m_s2;
                float min_ret_vz = (mc->est.arena_z_m > z_aim_ret + 0.16f) ? -1.15f : -0.55f;
                float vz_des = clipf(3.0f * (mc->retreat_height_m - mc->est.arena_z_m), min_ret_vz, 0.65f);
                if (mc->est.arena_z_m > z_aim_ret + 0.14f && mc->hover_bias_valid)
                    mc->vertical_integral += clipf(step_dt * 2.0f, 0.0f, 0.25f) * (mc->learned_hover_bias - mc->vertical_integral);
                float y_rate = clipf(-3.2f * wrap_deg(aim_yaw_cw - msp->yaw_deg) * DEG2RAD -
                                     0.28f * msp->rates_rad_s[2], -2.6f, 2.6f);

                float ret_max_tilt = (dist_from_target < 0.55f || elapsed < 320) ? 0.30f : 0.26f;
                accel_body_to_rates_and_thrust(mc, msp, af, al, vz_des, y_rate,
                                               ret_max_tilt, 4.2f, 2.8f, vertical_cos, step_dt,
                                               !suppress_upward_step, &thrust, rates);
                pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                                   MISSION_RETREAT,
                                   !nose_on_target ? "retreat_holonomic_realign" : "retreat_snapback",
                                   step_dt);
                return 0;
            }
        } else {
            float v_ret = yaw_aligned ? mc->cfg.retreat_speed_m_s : 0.0f;
            float vf_des = -v_ret * cosf(yaw_err_rad);
            float vl_des = v_ret * sinf(yaw_err_rad);
            mc->retreat_traveled_m += v_ret * step_dt;
            if (mc->retreat_traveled_m >= mc->retreat_target_dist_m || elapsed >= 2200) {
                mc->search_altitude_m = resolve_search_altitude(&mc->cfg);
                enter_state(mc, MISSION_SEARCH, now_ms, "retreat_done_search");
            } else {
                float af = 2.4f * (vf_des - mc->est.vel_fwd_m_s) + c1 * vf_des - mc->est.trim_fwd_m_s2;
                float al = 2.1f * (vl_des - mc->est.vel_left_m_s) + c1 * vl_des - mc->est.trim_left_m_s2;
                float vz_des = clipf(2.2f * (mc->retreat_height_m - mc->est.arena_z_m), -0.55f, 0.65f);
                float y_rate = clipf(-2.8f * yaw_err_rad - 0.30f * msp->rates_rad_s[2], -2.4f, 2.4f);
                accel_body_to_rates_and_thrust(mc, msp, af, al, vz_des, y_rate,
                                               0.26f, 3.8f, 2.2f, vertical_cos, step_dt, 1,
                                               &thrust, rates);
                pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                                   MISSION_RETREAT, "retreat_after_miss", step_dt);
                return 0;
            }
        }
    }

    /* ════════════════════════════════════════════════════════════════════════
     * 7. Crash Recovery, CrashFlip Turtle, & Low-Battery / Fault Landing
     * ════════════════════════════════════════════════════════════════════════ */
    elapsed = now_ms >= mc->state_entered_ms ? now_ms - mc->state_entered_ms : 0;
    switch (mc->state) {
    case MISSION_GROUND_RECOVER: {
        float gyro_norm = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                                msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                                msp->rates_rad_s[2] * msp->rates_rad_s[2]);
        if (mc->low_battery_latched || mc->camera_fault_latched) {
            enter_state(mc, MISSION_LANDED_DONE, now_ms, "ground_abort_done");
            pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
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
                    pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                                    MISSION_GROUND_RECOVER, "ground_ahrs_converging");
                    return 0;
                }
                mc->turtle_attempts = 0;
                mc->yaw_target_deg = msp->yaw_deg;
                if (mc->impact_count > 0 || mc->est.pad_launched || mc->est.target_init)
                    mc->midflight_relaunch = 1;
                strike_estimator_start_session(&mc->est, msp->yaw_deg, 0.035f);
                mc->thrust_n = 0.0f;
                enter_state(mc, MISSION_TAKEOFF, now_ms, "ground_upright_retakeoff");
                pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_NORMAL,
                                mc->state, mc->reason);
                return 0;
            }
            if (mc->turtle_attempts >= mc->cfg.max_turtle_attempts) {
                enter_state(mc, MISSION_FAULT_DISARM, now_ms, "turtle_attempts_exhausted");
                pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                                mc->state, mc->reason);
                return 0;
            }
            ++mc->turtle_attempts;
            ++mc->total_turtle_flips;
            if (fabsf(g_b[0]) > fabsf(g_b[1]) + 0.20f) {
                mc->turtle_use_pitch = 1;
                int nat = (g_b[0] >= 0.0f) ? -1 : 1;
                mc->turtle_direction = (mc->turtle_attempts % 2 == 1) ? nat : -nat;
            } else {
                mc->turtle_use_pitch = (mc->turtle_attempts >= 3) ? 1 : 0;
                if (mc->turtle_use_pitch)
                    mc->turtle_direction = (g_b[0] >= 0.0f) ? -1 : 1;
                else if (mc->turtle_attempts == 1)
                    mc->turtle_direction = (g_b[1] >= 0.0f) ? 1 : -1;
                else
                    mc->turtle_direction = -mc->turtle_direction;
            }
            enter_state(mc, MISSION_TURTLE_PREP, now_ms, "turtle_mode_engaging");
            pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_CRASHFLIP,
                            mc->state, mc->reason);
            return 0;
        }
        pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                        MISSION_GROUND_RECOVER, "ground_ahrs_settling");
        return 0;
    }

    case MISSION_TURTLE_PREP:
        if (fc_crashflip && fc_armed) {
            mc->turtle_flip_started_ms = now_ms;
            mc->turtle_entry_cos_tilt = cos_tilt;
            enter_state(mc, MISSION_TURTLE_FLIP, now_ms, "turtle_flipping");
        } else if (elapsed >= 1500) {
            enter_state(mc, MISSION_GROUND_RECOVER, now_ms, "turtle_prep_timeout");
        }
        pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_CRASHFLIP,
                        mc->state, mc->reason);
        return 0;

    case MISSION_TURTLE_FLIP: {
        float flip_rate = mc->turtle_use_pitch ? fabsf(msp->rates_rad_s[1]) : fabsf(msp->rates_rad_s[0]);
        int committed = (mc->turtle_entry_cos_tilt < 0.0f) ?
            ((cos_tilt >= 0.12f) || (cos_tilt >= -0.25f && flip_rate >= 5.5f)) :
            ((elapsed >= 60) && (cos_tilt >= 0.72f || (cos_tilt >= mc->turtle_entry_cos_tilt + 0.25f && flip_rate >= 3.5f)));
        if (committed || elapsed >= mc->cfg.turtle_pulse_ms) {
            enter_state(mc, MISSION_TURTLE_SETTLE, now_ms,
                        committed ? "turtle_inertial_cutoff" : "turtle_pulse_done");
            pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                            mc->state, mc->reason);
            return 0;
        }
        float defl = clipf(mc->cfg.turtle_stick_deflection + 0.14f * (float)(mc->turtle_attempts - 1),
                           0.55f, 0.95f);
        int delta = (int)(defl * 500.0f) * mc->turtle_direction;
        uint16_t r_rc = mc->turtle_use_pitch ? 1500 : (uint16_t)(1500 + delta);
        uint16_t p_rc = mc->turtle_use_pitch ? (uint16_t)(1500 + delta) : 1500;
        pack_raw_output(mc, out, r_rc, p_rc, 1500, 1000, DRONE_FC_MODE_CRASHFLIP,
                        MISSION_TURTLE_FLIP, "turtle_flip_burst");
        return 0;
    }

    case MISSION_TURTLE_SETTLE: {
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
                    pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                                    MISSION_TURTLE_SETTLE, "turtle_ahrs_converging");
                    return 0;
                }
                mc->turtle_attempts = 0;
                mc->yaw_target_deg = msp->yaw_deg;
                if (mc->impact_count > 0 || mc->est.pad_launched || mc->est.target_init)
                    mc->midflight_relaunch = 1;
                strike_estimator_start_session(&mc->est, msp->yaw_deg, 0.035f);
                mc->thrust_n = 0.0f;
                enter_state(mc, MISSION_TAKEOFF, now_ms, "turtle_success_retakeoff");
                pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_NORMAL,
                                mc->state, mc->reason);
                return 0;
            }
            enter_state(mc, MISSION_GROUND_RECOVER, now_ms, "turtle_retry");
        }
        pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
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
        int open_desc = mc->land_range_bad_since_ms && (now_ms - mc->land_range_bad_since_ms >= 350);
        float raw_agl = tof_ok ? mtf->distance_mm * 0.001f * vertical_cos : mc->est.arena_z_m;
        if (open_desc) {
            float open_s = (now_ms - mc->land_range_bad_since_ms) * 0.001f;
            float blend = clipf(open_s / 1.5f, 0.0f, 1.0f);
            float flim = force_limit_for_battery(msp);
            float wanted = clipf(mc->landing_hover_force_n * (1.0f - 0.12f * blend) /
                                 fmaxf(0.65f, vertical_cos), 0.0f, flim);
            mc->thrust_n = step_dt > 0.0f ?
                clipf(wanted, mc->thrust_n - 2.0f * step_dt, mc->thrust_n + 2.0f * step_dt) : wanted;
            thrust = mc->thrust_n;
        } else {
            float dr = raw_agl < 0.22f ? 0.14f : 0.34f;
            mc->height_target_m = fmaxf(0.0f, fminf(mc->height_target_m, raw_agl + 0.05f) - dr * step_dt);
            float vz_des = clipf(2.2f * (mc->height_target_m - raw_agl), -dr, -0.05f);
            compute_vertical_accel(mc, msp, vz_des, vertical_cos, step_dt, 1, &thrust);
        }

        float gyro_norm = sqrtf(msp->rates_rad_s[0] * msp->rates_rad_s[0] +
                                msp->rates_rad_s[1] * msp->rates_rad_s[1] +
                                msp->rates_rad_s[2] * msp->rates_rad_s[2]);
        int close_tof = tof_ok && raw_agl <= 0.09f && fabsf(mc->est.vz_m_s) < 0.30f &&
                        gyro_norm < 0.50f && elapsed >= 450;
        int close_open = 0;
        if (open_desc && (now_ms - mc->land_range_bad_since_ms >= 1200)) {
            int quiet = gyro_norm < 0.35f && fabsf(msp->mission_accel_g[2] - 1.0f) < 0.18f;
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
                    pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                                    mc->state, mc->reason);
                    return 0;
                }
            }
        } else {
            mc->touchdown_since_ms = 0;
            mc->landing_settle_force_n = mc->landing_hover_force_n;
        }

        float af = mc->est.flow_valid ? clipf(-2.2f * mc->est.vel_fwd_m_s, -1.2f, 1.2f) : 0.0f;
        float al = mc->est.flow_valid ? clipf(-2.2f * mc->est.vel_left_m_s, -1.2f, 1.2f) : 0.0f;
        float tp = clipf(atan2f(af, GRAV), -0.14f, 0.14f);
        float tr = clipf(atan2f(-al, GRAV), -0.14f, 0.14f);
        rates[0] = clipf(4.5f * (tr - mc->est.pred_att_deg[0] * DEG2RAD) - 0.09f * msp->rates_rad_s[0], -1.5f, 1.5f);
        rates[1] = clipf(4.5f * (tp - mc->est.pred_att_deg[1] * DEG2RAD) - 0.09f * msp->rates_rad_s[1], -1.5f, 1.5f);
        rates[2] = clipf(-2.0f * wrap_deg(mc->yaw_target_deg - msp->yaw_deg) * DEG2RAD -
                         0.30f * msp->rates_rad_s[2], -1.5f, 1.5f);
        pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                           MISSION_LOW_BATTERY_LAND,
                           open_desc ? "landing_open_loop_tof_lost" :
                           mc->camera_fault_latched ? "camera_fault_descending" : "low_battery_descending",
                           step_dt);
        return 0;
    }

    case MISSION_LANDED_DONE:
    case MISSION_FAULT_DISARM:
        pack_raw_output(mc, out, 1500, 1500, 1500, 1000, DRONE_FC_MODE_HOLD_DISARM,
                        mc->state, mc->reason);
        return 0;

    default:
        break;
    }

    compute_vertical_accel(mc, msp, 0.0f, vertical_cos, step_dt, 0, &thrust);
    pack_action_output(mc, out, thrust, rates, DRONE_FC_MODE_NORMAL, 1,
                       mc->state, mc->reason, step_dt);
    return 0;
}
