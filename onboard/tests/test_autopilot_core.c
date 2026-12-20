#include "../autopilot_core.h"
#include "../flight_control.h"
#include "../hardware_config.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_adaptive_standoff_and_tw_cap(void)
{
    float v_eff1 = 0, v_eff2 = 0, v_eff3 = 0, tw = 0;
    int cap1 = 0, cap2 = 0, cap3 = 0;

    float d14 = autopilot_compute_standoff(1.4f, 1.0f, 3.8f, &v_eff1, &cap1, &tw);
    float d26 = autopilot_compute_standoff(2.6f, 1.0f, 3.8f, &v_eff2, &cap2, &tw);
    float d30 = autopilot_compute_standoff(3.0f, 1.0f, 3.8f, &v_eff3, &cap3, &tw);

    assert(d14 >= 0.84f && d14 <= 0.95f);
    assert(d26 > d14 && d26 >= 1.05f && d26 <= 1.65f);
    assert(d30 >= d26 && d30 <= 1.851f);
    assert(fabsf(v_eff1 - 1.4f) < 0.05f && !cap1);

    /* Low battery sag: graceful speed cap must activate rather than starving vertical lift */
    float v_low = 0, tw_low = 0;
    int cap_low = 0;
#if DRONE_HW_VERSION == 2
    (void)autopilot_compute_standoff(2.8f, 0.85f, 6.20f, &v_low, &cap_low, &tw_low);
    assert(tw_low > 1.5f && v_low <= 2.8f);
#else
    (void)autopilot_compute_standoff(2.8f, 0.85f, 3.05f, &v_low, &cap_low, &tw_low);
    assert(cap_low == 1 && v_low < 2.8f);
#endif
    printf("test_adaptive_standoff_and_tw_cap PASS (d1.4=%.2f d2.6=%.2f d3.0=%.2f v_low=%.2f)\n",
           d14, d26, d30, v_low);
}

static void test_20m_profile_and_fsm_transitions(void)
{
    AutopilotConfig cfg;
    autopilot_config_default(&cfg);
    autopilot_apply_profile_defaults(&cfg, AP_PROFILE_CROSS_ARENA_20M);
    assert(cfg.waypoint_count == 3);

    AutopilotCore ap;
    autopilot_core_reset(&ap, &cfg);

    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = HARDWARE_BATTERY_CELLS;
    msp.battery_volts = (DRONE_HW_VERSION == 2) ? 8.10f : 3.95f;
    msp.mission_supported = 1; msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 35;

    AutopilotInput in = {0};
    in.human_arm = 1; in.human_override = 1; in.fc_armed = 1; in.interlock_ok = 1;
    in.msp = &msp; in.mtf = &mtf;

    AutopilotOutput out;
    /* 1. Preflight gyro calibration (~0.9 s) -> TAKEOFF_CLIMB */
    for (int k = 0; k < 70; ++k) {
        uint64_t ms = (uint64_t)(k * 14);
        msp.last_mission_ms = ms;
        mtf.range_received_ms = ms;
        assert(autopilot_core_step(&ap, ms, &in, &out) == 0);
    }
    assert(ap.state == AP_TAKEOFF_CLIMB);

    /* 2. Climb to takeoff_altitude -> TRANSIT_CORRIDOR (never stuck guessing cliff!) */
    for (int k = 70; k < 140; ++k) {
        uint64_t ms = (uint64_t)(k * 14);
        msp.last_mission_ms = ms;
        mtf.distance_mm = 500;
        mtf.range_received_ms = ms;
        ap.eskf.z_arena_m = 0.50f;
        assert(autopilot_core_step(&ap, ms, &in, &out) == 0);
        if (ap.state == AP_TRANSIT_CORRIDOR) break;
    }
    assert(ap.state == AP_TRANSIT_CORRIDOR);

    /* 3. Verify 75-deg post-impact tilt arrest stays active without cutting RC */
    ap.state = AP_IMPACT_ARREST;
    ap.state_entered_ms = 2000;
    msp.roll_deg = 70.0f;
    msp.pitch_deg = 0.0f;
    msp.rates_rad_s[0] = 4.0f;
    assert(autopilot_core_step(&ap, 2014, &in, &out) == 0);
    assert(out.rc_valid == 1 && out.action[1] < 0.0f);

    /* 4. Once upright & quiet, transitions cleanly to RETREAT_RESET */
    msp.roll_deg = 5.0f;
    msp.rates_rad_s[0] = 0.2f;
    assert(autopilot_core_step(&ap, 2200, &in, &out) == 0);
    assert(ap.state == AP_RETREAT_RESET);

    puts("test_20m_profile_and_fsm_transitions PASS");
}

static void test_commit_gate_and_strike_controls(void)
{
    AutopilotConfig cfg;
    autopilot_config_default(&cfg);
    cfg.strike_speed_m_s = 1.20f;
    cfg.aim_altitude_m = 1.06f;

    AutopilotCore ap;
    autopilot_core_reset(&ap, &cfg);

    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = HARDWARE_BATTERY_CELLS;
    msp.battery_volts = (DRONE_HW_VERSION == 2) ? 7.40f : 3.25f;
    msp.mission_supported = 1; msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 1000;

    AutopilotInput in = {0};
    in.human_arm = 1; in.human_override = 1; in.fc_armed = 1; in.interlock_ok = 1;
    in.msp = &msp; in.mtf = &mtf;
    AutopilotOutput out;

    assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
    ap.state = AP_STANDOFF_ALIGN;
    ap.state_entered_ms = 1000;
    ap.eskf.calib_done = 1;
    ap.eskf.target_locked = 1;
    ap.eskf.last_vis_kind = VISION_LAMP_PAIR;
    ap.eskf.z_arena_m = 1.00f;
    ap.eskf.h_agl_m = 1.00f;
    ap.eskf.prev_raw_tof_m = 1.00f;
    ap.eskf.armor_yaw_rad = 3.14159265f;

    /* 1. Must NOT fallback-commit from 2.10 m away even after > 2 s in STANDOFF_ALIGN */
    ap.eskf.x[0] = 2.10f; ap.eskf.x[1] = 0.0f; ap.eskf.x[2] = 0.01f;
    ap.eskf.x[3] = 0.70f; ap.eskf.x[4] = 0.0f; ap.eskf.x[5] = 0.0f;
    ap.eskf.last_vis_ms = 3500;
    msp.last_mission_ms = 3500;
    mtf.range_received_ms = 3500;
    assert(autopilot_core_step(&ap, 3500, &in, &out) == 0);
    assert(ap.state == AP_STANDOFF_ALIGN);

    /* 2. Must NOT commit at standoff while genuinely sinking at -0.15 m/s */
    ap.eskf.x[0] = 0.90f; ap.eskf.x[3] = 0.05f; ap.eskf.x[5] = -0.15f;
    mtf.distance_mm = 997; /* -3 mm over 20 ms = -0.15 m/s */
    ap.eskf.last_vis_ms = 3520;
    msp.last_mission_ms = 3520;
    mtf.range_received_ms = 3520;
    assert(autopilot_core_step(&ap, 3520, &in, &out) == 0);
    assert(ap.state == AP_STANDOFF_ALIGN);

    /* 3. During AP_TERMINAL_BALLISTIC overspeeding at 1.75 m/s (target 1.20 m/s) and
     * 8 cm below armor, controller must pitch back (action[2] < 0) and adapt hover_az_trim UP */
    ap.state = AP_TERMINAL_BALLISTIC;
    ap.state_entered_ms = 4000;
    ap.ballistic_fwd_speed_m_s = 1.20f;
    ap.ballistic_hold_yaw_deg = 0.0f;
    ap.hover_az_trim = 0.0f;
    ap.eskf.x[0] = 0.35f; ap.eskf.x[1] = 0.0f; ap.eskf.x[2] = 0.08f;
    ap.eskf.x[3] = 1.75f; ap.eskf.x[4] = 0.0f; ap.eskf.x[5] = -0.05f;
    ap.eskf.x[6] = -0.40f; ap.eskf.x[7] = 0.0f; ap.eskf.x[8] = 0.94f;
    ap.last_step_ms = 4086;
    msp.pitch_deg = 8.0f;
    msp.last_mission_ms = 4100;
    mtf.range_received_ms = 4100;
    assert(autopilot_core_step(&ap, 4100, &in, &out) == 0);
    assert(out.action[2] < -0.05f);
    assert(ap.hover_az_trim > 0.005f);

    /* 4. At 1.20 m/s, ballistic timeout must NOT expire at 470 ms (needs ~680 ms window) */
    ap.ballistic_traveled_m = 0.45f;
    msp.last_mission_ms = 4470;
    mtf.range_received_ms = 4470;
    assert(autopilot_core_step(&ap, 4470, &in, &out) == 0);
    assert(ap.state == AP_TERMINAL_BALLISTIC);

    /* 5. Secondary impact during AP_RETREAT_RESET re-enters AP_IMPACT_ARREST WITHOUT
     * teleporting tgt_x back to 0.15 m, and exits cleanly to AP_LONG_RANGE_FUNNEL! */
    ap.state = AP_RETREAT_RESET;
    ap.state_entered_ms = 5000;
    ap.eskf.x[0] = 1.60f;
    msp.mission_impact_peak_g = 8.2f;
    msp.mission_forward_decel_peak_g = 8.1f;
    msp.last_mission_ms = 5200;
    mtf.range_received_ms = 5200;
    assert(autopilot_core_step(&ap, 5200, &in, &out) == 0);
    assert(ap.state == AP_IMPACT_ARREST);
    assert(ap.retreat_aborted_to_funnel == 1);
    assert(ap.eskf.x[0] > 1.0f);

    /* Once upright & calm, secondary arrest goes straight to AP_LONG_RANGE_FUNNEL (no blind retreat!) */
    msp.mission_impact_peak_g = 0.5f;
    msp.mission_forward_decel_peak_g = 0.0f;
    msp.roll_deg = 2.0f; msp.pitch_deg = 2.0f;
    msp.rates_rad_s[0] = 0.0f; msp.rates_rad_s[1] = 0.0f; msp.rates_rad_s[2] = 0.0f;
    msp.last_mission_ms = 5400;
    mtf.range_received_ms = 5400;
    assert(autopilot_core_step(&ap, 5400, &in, &out) == 0);
    assert(ap.state == AP_LONG_RANGE_FUNNEL);

    /* 6. Near-floor AP_RETREAT_RESET (h=0.25 m) must NOT pitch backward (climb-first guard!) */
    ap.state = AP_RETREAT_RESET;
    ap.state_entered_ms = 6000;
    ap.retreat_target_m = 0.85f;
    ap.eskf.x[0] = 0.25f; ap.eskf.x[3] = 0.0f;
    ap.eskf.h_agl_m = 0.25f; ap.eskf.z_arena_m = 0.25f;
    ap.eskf.x[6] = 0.0f; ap.eskf.x[7] = 0.0f;
    mtf.distance_mm = 250;
    msp.pitch_deg = 0.0f;
    ap.last_step_ms = 6186;
    msp.last_mission_ms = 6200;
    mtf.range_received_ms = 6200;
    assert(autopilot_core_step(&ap, 6200, &in, &out) == 0);
    assert(fabsf(out.action[2]) < 0.05f);

    puts("test_commit_gate_and_strike_controls PASS");
}

static void test_escape_arrest_and_retreat_handoff(void)
{
    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = HARDWARE_BATTERY_CELLS;
    msp.battery_volts = (DRONE_HW_VERSION == 2) ? 7.80f : 3.70f;
    msp.mission_supported = 1; msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 1040;
    mtf.valid = 1; mtf.flow_quality = 110;

    AutopilotInput in = {0};
    in.human_arm = 1; in.human_override = 1; in.fc_armed = 1; in.interlock_ok = 1;
    in.msp = &msp; in.mtf = &mtf;
    AutopilotOutput out;

    /* 1. Dangerous high-tilt into-Base impact (+50 deg pitch toward Base + -10 rad/s yaw spin):
     *    MUST cut thrust (no 1.72 N horizontal fling!), command 0 yaw rate (no mixer starvation),
     *    and actively pitch nose-up away from Base with gyro-lead cross-coupling! */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
        ap.state = AP_IMPACT_ARREST;
        ap.state_entered_ms = 2000;
        ap.eskf.calib_done = 1;
        ap.eskf.target_locked = 1;
        ap.eskf.target_anchored = 1;
        ap.eskf.armor_yaw_rad = 3.14159265f; /* Base at +X, escape toward -X */
        ap.eskf.z_arena_m = 1.04f;
        ap.eskf.h_agl_m = 1.04f;
        ap.eskf.tof_valid = 1;
        ap.eskf.flow_valid = 1;
        msp.roll_deg = 0.0f;
        msp.pitch_deg = 50.0f; /* pitched heavily INTO Base! */
        msp.rates_rad_s[0] = 0.0f;
        msp.rates_rad_s[1] = 2.0f;
        msp.rates_rad_s[2] = -10.0f; /* violent CW yaw spin */
        msp.last_mission_ms = 2020;
        mtf.range_received_ms = 2020;
        mtf.received_ms = 2020;
        assert(autopilot_core_step(&ap, 2020, &in, &out) == 0);
        assert(out.rc_valid == 1);
        float mg = HARDWARE_MASS_KG * 9.81f;
        assert(out.thrust_n < 0.75f * mg);      /* thrust cut prevents horizontal fling! */
        assert(fabsf(out.action[3]) < 1e-6f);   /* zero yaw command protects 1S mixer! */
        assert(out.action[2] < -0.25f);         /* strong pitch-back away from Base */
        assert(fabsf(out.action[1]) > 0.05f);   /* gyro-lead precession anticipation active */
    }

    /* 2. Yaw-decoupled fast exit + residual yaw spin must NOT false-trigger secondary impact */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
        ap.state = AP_IMPACT_ARREST;
        ap.state_entered_ms = 2000;
        ap.arrest_peak_tilt_rad = 0.25f;
        ap.eskf.calib_done = 1;
        ap.eskf.target_locked = 1;
        ap.eskf.target_anchored = 1;
        ap.eskf.armor_yaw_rad = 3.14159265f;
        ap.eskf.z_arena_m = 1.04f;
        ap.eskf.h_agl_m = 1.04f;
        ap.eskf.tof_valid = 1;
        ap.eskf.flow_valid = 1;
        msp.roll_deg = 2.0f;
        msp.pitch_deg = -12.0f; /* already bounced away from Base! */
        msp.rates_rad_s[0] = 0.2f;
        msp.rates_rad_s[1] = 0.2f;
        msp.rates_rad_s[2] = -7.5f; /* residual yaw spin still high */
        msp.last_mission_ms = 2070;
        mtf.range_received_ms = 2070;
        mtf.received_ms = 2070;
        assert(autopilot_core_step(&ap, 2070, &in, &out) == 0);
        assert(ap.state == AP_RETREAT_RESET);
        assert(ap.retreat_yaw_calm == 0);

        /* At elapsed_ms=200 in RETREAT with residual wz=-6.0 and no shock/tilt: stay in RETREAT! */
        msp.rates_rad_s[2] = -6.0f;
        msp.last_mission_ms = 2270;
        mtf.range_received_ms = 2270;
        mtf.received_ms = 2270;
        assert(autopilot_core_step(&ap, 2270, &in, &out) == 0);
        assert(ap.state == AP_RETREAT_RESET);
    }

    /* 3. Two-phase retreat: pitch-forward visual catch & rear wall protection */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
        ap.state = AP_RETREAT_RESET;
        ap.state_entered_ms = 2000;
        ap.retreat_target_m = 1.05f;
        ap.eskf.calib_done = 1;
        ap.eskf.target_locked = 1;
        ap.eskf.target_anchored = 1;
        ap.eskf.armor_yaw_rad = 3.14159265f;
        ap.eskf.z_arena_m = 1.04f;
        ap.eskf.h_agl_m = 1.04f;
        ap.eskf.tof_valid = 1;
        ap.eskf.flow_valid = 1;
        ap.eskf.x[0] = 0.72f; /* past r_brake_trigger (~0.63 m) */
        ap.eskf.x[1] = 0.0f;
        ap.eskf.x[2] = 0.01f;
        ap.eskf.x[3] = -1.25f; /* moving backward rapidly */
        ap.eskf.x[4] = 0.0f;
        ap.eskf.x[5] = 0.0f;
        msp.roll_deg = 0.0f;
        msp.pitch_deg = -4.0f;
        msp.rates_rad_s[0] = msp.rates_rad_s[1] = msp.rates_rad_s[2] = 0.0f;
        ap.last_step_ms = 2286;
        msp.last_mission_ms = 2300;
        mtf.range_received_ms = 2300;
        mtf.received_ms = 2300;
        assert(autopilot_core_step(&ap, 2300, &in, &out) == 0);
        assert(ap.retreat_braking_phase == 1);
        assert(out.action[2] > 0.05f); /* positive pitch-forward braking tilts +14 deg camera onto armor! */
    }

    /* 4. Retreat braking handoff cleanly enters verified STANDOFF_ALIGN */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
        ap.state = AP_RETREAT_RESET;
        ap.state_entered_ms = 2000;
        ap.retreat_target_m = ap.d_standoff_m;
        ap.retreat_braking_phase = 1;
        ap.retreat_seen_fresh = 1;
        ap.eskf.calib_done = 1;
        ap.eskf.target_locked = 1;
        ap.eskf.target_anchored = 1;
        ap.eskf.last_vis_kind = VISION_LAMP_PAIR;
        ap.eskf.vis_streak = 5;
        ap.eskf.armor_yaw_rad = 3.14159265f;
        ap.eskf.z_arena_m = 1.04f;
        ap.eskf.h_agl_m = 1.04f;
        ap.eskf.tof_valid = 1;
        ap.eskf.flow_valid = 1;
        msp.roll_deg = 0.0f;
        msp.pitch_deg = 4.0f;
        msp.rates_rad_s[0] = msp.rates_rad_s[1] = msp.rates_rad_s[2] = 0.0f;
        Mtf02Sample mtf_local = mtf;
        in.mtf = &mtf_local;

        for (int k = 0; k < 4; ++k) {
            uint64_t ms = 2400 + (uint64_t)(k * 14);
            ap.eskf.last_vis_ms = ms;
            ap.eskf.x[0] = ap.d_standoff_m;
            ap.eskf.x[1] = 0.0f;
            ap.eskf.x[2] = 0.010f;
            ap.eskf.x[3] = -0.10f;
            ap.eskf.x[4] = 0.0f;
            ap.eskf.x[5] = 0.0f;
            memset(ap.eskf.P, 0, sizeof(ap.eskf.P));
            ap.eskf.P[0][0] = 0.0002f;
            ap.eskf.P[1][1] = 0.0002f;
            ap.eskf.P[2][2] = 0.0002f;
            msp.last_mission_ms = ms;
            mtf_local.range_received_ms = ms;
            mtf_local.received_ms = ms;
            assert(autopilot_core_step(&ap, ms, &in, &out) == 0);
            if (ap.state != AP_RETREAT_RESET) break;
        }
        assert(ap.state == AP_STANDOFF_ALIGN);
    }

    puts("test_escape_arrest_and_retreat_handoff PASS");
}

static void test_real_flight_impact_damping_and_speed_lead(void)
{
    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = HARDWARE_BATTERY_CELLS;
    msp.battery_volts = (DRONE_HW_VERSION == 2) ? 7.50f : 3.44f;
    msp.mission_supported = 1; msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 1050;
    mtf.valid = 1; mtf.flow_quality = 110;

    AutopilotInput in = {0};
    in.human_arm = 1; in.human_override = 1; in.fc_armed = 1; in.interlock_ok = 1;
    in.msp = &msp; in.mtf = &mtf;
    AutopilotOutput out;

    /* 1. Flight 1 pitch-down overshoot regression: at pitch=+19 deg & v_fwd=1.38 m/s with
     *    strike_speed=1.45 m/s, 45 ms pitch lead predicts v_fwd_pred=1.52 > 1.47 and MUST
     *    begin pitching back immediately instead of holding +19 deg into 2.33 m/s! */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        cfg.strike_speed_m_s = 1.45f;
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
        ap.state = AP_COMMIT_STRIKE;
        ap.state_entered_ms = 2000;
        ap.eskf.calib_done = 1;
        ap.eskf.target_locked = 1;
        ap.eskf.armor_yaw_rad = 3.14159265f;
        ap.eskf.x[0] = 0.55f;
        ap.eskf.x[3] = 1.38f;
        msp.pitch_deg = 19.0f;
        msp.last_mission_ms = 2100;
        mtf.range_received_ms = 2100;
        mtf.received_ms = 2100;
        mtf.flow_rate_y_rad_s = -1.38f / 1.05f; /* consistent with v_fwd = +1.38 m/s */
        assert(autopilot_core_step(&ap, 2100, &in, &out) == 0);
        assert(out.action[2] < -0.10f); /* must pitch back proactively! */
        mtf.flow_rate_y_rad_s = 0.0f;
    }

    /* 2. Flight 1 AP_IMPACT_ARREST whip-back & low-thrust collapse regression:
     *    (a) At pitch=+24 deg, wy=-5.2 rad/s, wz=+9.5 rad/s, damped PD must actively brake
     *        the -5.2 rad/s whip-back (positive pitch rate command) instead of fueling it!
     *    (b) At pitch=-58 deg (danger=1), thrust MUST remain >= 0.52*mg (never 0.37 N free-fall!). */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
        ap.state = AP_IMPACT_ARREST;
        ap.state_entered_ms = 2000;
        ap.eskf.calib_done = 1;
        ap.eskf.target_locked = 1;
        ap.eskf.target_anchored = 1;
        ap.eskf.armor_yaw_rad = 3.14159265f;
        ap.eskf.z_arena_m = 1.05f;
        ap.eskf.h_agl_m = 1.05f;
        ap.eskf.tof_valid = 1;
        ap.eskf.flow_valid = 1;

        msp.roll_deg = 5.0f;
        msp.pitch_deg = 24.0f;
        msp.yaw_deg = 120.0f;
        msp.rates_rad_s[0] = 0.0f;
        msp.rates_rad_s[1] = -5.2f;
        msp.rates_rad_s[2] = 9.5f;
        msp.last_mission_ms = 2120;
        mtf.range_received_ms = 2120;
        mtf.received_ms = 2120;
        assert(autopilot_core_step(&ap, 2120, &in, &out) == 0);
        assert(out.action[2] > 0.02f); /* actively braking -5.2 rad/s pitch whip-back! */

        msp.roll_deg = 10.0f;
        msp.pitch_deg = -58.0f;
        msp.rates_rad_s[0] = 6.0f;
        msp.rates_rad_s[1] = -4.5f;
        msp.rates_rad_s[2] = 6.5f;
        msp.last_mission_ms = 2200;
        mtf.range_received_ms = 2200;
        mtf.received_ms = 2200;
        assert(autopilot_core_step(&ap, 2200, &in, &out) == 0);
        float mg = HARDWARE_MASS_KG * 9.81f;
        assert(out.thrust_n >= 0.51f * mg); /* preserves Betaflight 1S attitude torque! */
    }

    puts("test_real_flight_impact_damping_and_speed_lead PASS");
}

static void test_anchored_lost_vision_research_and_calm_retreat(void)
{
    /* 1. Flight 1 post-Hit-4 regression:
     *    Even when target_anchored == 1, if vision is stale (> 350 ms) while h=1.45 m > 1.05 m,
     *    AP_STANDOFF_ALIGN MUST command descent back to ~1.05 m (thrust < mg) even if open-loop
     *    eskf.x[2] drifted to +0.02, AND after > 2200 ms without vision it MUST drop back to
     *    AP_LONG_RANGE_FUNNEL ("standoff_anchored_research") instead of hovering blindly forever! */
    AutopilotConfig cfg;
    autopilot_config_default(&cfg);
    cfg.profile = AP_PROFILE_LOCAL_FLOOR;
    cfg.aim_altitude_m = 1.05f;
    AutopilotCore ap;
    autopilot_core_reset(&ap, &cfg);

    MspClient msp;
    memset(&msp, 0, sizeof(msp));
    msp.attitude_valid = 1;
    msp.battery_valid = 1;
    msp.battery_volts = (DRONE_HW_VERSION == 2) ? 7.70f : 3.60f;
    msp.rc_count = 8;

    Mtf02Sample mtf;
    memset(&mtf, 0, sizeof(mtf));
    mtf.valid = 1;
    mtf.range_valid = 1;
    mtf.range_quality = 100;
    mtf.flow_quality = 90;
    mtf.distance_mm = 1450;

    AutopilotInput in;
    memset(&in, 0, sizeof(in));
    in.human_arm = 1;
    in.human_override = 1;
    in.fc_armed = 1;
    in.interlock_ok = 1;
    in.mtf_alignment = 8;
    in.msp = &msp;
    in.mtf = &mtf;

    AutopilotOutput out;
    assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
    ap.state = AP_STANDOFF_ALIGN;
    ap.state_entered_ms = 2000;
    ap.eskf.calib_done = 1;
    ap.eskf.target_locked = 1;
    ap.eskf.target_anchored = 1;
    ap.eskf.last_vis_ms = 2000;
    ap.eskf.armor_yaw_rad = 3.14159265f;
    ap.eskf.x[9] = 3.14159265f;
    ap.eskf.x[0] = 0.90f;
    ap.eskf.x[1] = 0.0f;
    ap.eskf.x[2] = 0.02f; /* drifted open-loop! */
    ap.eskf.z_arena_m = 1.405f;
    ap.eskf.h_agl_m = 1.405f;
    ap.eskf.prev_raw_tof_m = 1.405f;
    ap.eskf.has_prev_raw_tof = 1;
    ap.eskf.tof_initialized = 1;
    ap.eskf.tof_valid = 1;
    ap.eskf.flow_valid = 1;
    ap.eskf.target_world_anchor[2] = 1.05f;

    /* At t=2600 ms (600 ms without vision): stays in standoff, descends toward 1.05 m */
    mtf.range_received_ms = 2600;
    mtf.received_ms = 2600;
    assert(autopilot_core_step(&ap, 2600, &in, &out) == 0);
    assert(ap.state == AP_STANDOFF_ALIGN);
    float mg = HARDWARE_MASS_KG * 9.81f;
    assert(out.thrust_n < 0.92f * mg);

    /* At t=4300 ms (> 2200 ms without vision): drops back to AP_LONG_RANGE_FUNNEL scan! */
    mtf.range_received_ms = 4300;
    mtf.received_ms = 4300;
    assert(autopilot_core_step(&ap, 4300, &in, &out) == 0);
    assert(ap.state == AP_LONG_RANGE_FUNNEL);

    /* 2. Flight-0029 Strike #22 over-the-top high-miss regression:
     *    In AP_TERMINAL_BALLISTIC at v_fwd = 2.1 m/s, rel_z = -0.02 m (2 cm high), vz = +0.08 m/s,
     *    the controller MUST actively push DOWN (thrust < 0.94*mg, zero phantom +0.20*v_h^2 upward
     *    feedforward) AND MUST NOT command an aggressive -14 deg nose-up flare (pitch rate >= -0.25)! */
    {
        AutopilotCore ap2;
        autopilot_core_reset(&ap2, &cfg);
        assert(autopilot_core_step(&ap2, 1000, &in, &out) == 0);
        ap2.state = AP_TERMINAL_BALLISTIC;
        ap2.state_entered_ms = 2000;
        ap2.ballistic_fwd_speed_m_s = 1.45f;
        ap2.ballistic_hold_yaw_deg = 0.0f;
        ap2.eskf.calib_done = 1;
        ap2.eskf.target_locked = 1;
        ap2.eskf.target_anchored = 1;
        ap2.eskf.last_vis_ms = 2000;
        ap2.eskf.last_tof_ms = 2000;
        ap2.eskf.delayed_thrust_n = mg;
        ap2.eskf.thrust_q_count = 0;
        ap2.last_step_ms = 2006;
        ap2.eskf.armor_yaw_rad = 3.14159265f;
        ap2.eskf.x[9] = 3.14159265f;
        ap2.eskf.x[0] = 0.25f;
        ap2.eskf.x[1] = 0.0f;
        ap2.eskf.x[2] = -0.02f; /* 2 cm ABOVE armor center */
        ap2.eskf.x[3] = 2.10f;  /* overshot speed */
        ap2.eskf.x[5] = 0.08f;  /* still climbing */
        ap2.eskf.vz_m_s = 0.08f;
        ap2.eskf.z_arena_m = 1.10f;
        ap2.eskf.h_agl_m = 1.10f;
        ap2.eskf.prev_raw_tof_m = 1.098f;
        ap2.eskf.has_prev_raw_tof = 1;
        ap2.eskf.tof_initialized = 1;
        ap2.eskf.tof_valid = 1;
        ap2.eskf.flow_valid = 1;
        msp.pitch_deg = -4.5f;
        mtf.distance_mm = 1105; /* climbing consistent with +0.08 m/s */
        mtf.flow_rate_y_rad_s = -2.10f / 1.10f;
        mtf.range_received_ms = 2020;
        mtf.received_ms = 2020;
        assert(autopilot_core_step(&ap2, 2020, &in, &out) == 0);
        assert(out.thrust_n < 0.94f * mg); /* actively pushes DOWN instead of climbing! */
        assert(out.action[2] > -0.15f);    /* already at -4.5 deg nose-up: MUST NOT flare to -14 deg! */
    }

    puts("test_anchored_lost_vision_research_and_calm_retreat PASS");
}

static void test_impact_arrest_falling_lift_and_fast_green_cruise(void)
{
    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = HARDWARE_BATTERY_CELLS;
    msp.battery_volts = (DRONE_HW_VERSION == 2) ? 7.40f : 3.25f;
    msp.mission_supported = 1; msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 850;
    mtf.valid = 1; mtf.flow_quality = 90;

    AutopilotInput in = {0};
    in.human_arm = 1; in.human_override = 1; in.fc_armed = 1; in.interlock_ok = 1;
    in.msp = &msp; in.mtf = &mtf;
    AutopilotOutput out;
    const float mg = HARDWARE_MASS_KG * 9.81f;

    /* 1. Hit-9 regression: pitched-back -41 deg AWAY from Base while falling at vz=-0.75 m/s
     *    MUST preserve arrest thrust >= 1.05*mg (never starve down to 0.75 N free-fall!). */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
        ap.state = AP_IMPACT_ARREST;
        ap.state_entered_ms = 2000;
        ap.eskf.calib_done = 1;
        ap.eskf.target_locked = 1;
        ap.eskf.target_anchored = 1;
        ap.eskf.armor_yaw_rad = 3.14159265f;
        ap.eskf.z_arena_m = 0.85f;
        ap.eskf.h_agl_m = 0.85f;
        ap.eskf.tof_initialized = 1;
        ap.eskf.tof_valid = 1;
        ap.eskf.last_tof_ms = 2180;
        ap.eskf.prev_raw_tof_m = 0.86f;
        ap.eskf.has_prev_raw_tof = 1;
        ap.eskf.vz_m_s = -0.75f;
        ap.eskf.x[5] = -0.75f;
        msp.roll_deg = -15.0f;
        msp.pitch_deg = -41.0f; /* nose-up away from Base (into_base < 0) */
        msp.last_mission_ms = 2200;
        mtf.range_received_ms = 2200;
        mtf.received_ms = 2200;
        assert(autopilot_core_step(&ap, 2200, &in, &out) == 0);
        assert(out.thrust_n >= 1.05f * mg);
    }

    /* 2. Far-range green homing cruises smoothly with zero far-range yaw_weave wagging
     *    and commands forward pitch above 2.05 m/s old cap when cruise_speed_m_s = 2.60. */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        cfg.cruise_speed_m_s = 2.60f;
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
        ap.state = AP_LONG_RANGE_FUNNEL;
        ap.state_entered_ms = 2000;
        ap.eskf.calib_done = 1;
        ap.eskf.green_locked = 1;
        ap.eskf.green_streak = 10;
        ap.eskf.last_green_ms = 2785;
        ap.eskf.green_ray_w[0] = 1.0f;
        ap.eskf.green_ray_w[1] = 0.0f;
        ap.eskf.green_ray_w[2] = 0.02f;
        ap.eskf.green_yaw_rad = 0.0f;
        ap.eskf.green_area_px = 280.0f;
        ap.eskf.z_arena_m = 1.05f;
        ap.eskf.h_agl_m = 1.05f;
        ap.eskf.tof_initialized = 1;
        ap.eskf.tof_valid = 1;
        ap.eskf.x[3] = 2.05f; /* already at old 2.05 m/s cap -> must STILL pitch forward toward 2.60! */
        msp.roll_deg = 0.0f;
        msp.pitch_deg = 0.0f;
        msp.yaw_deg = 0.0f;
        msp.last_mission_ms = 2785; /* sin(1.8 * 0.785) ~ 1.0 -> would have wagged yaw under old code */
        mtf.distance_mm = 1050;
        mtf.range_received_ms = 2785;
        mtf.received_ms = 2785;
        mtf.flow_rate_y_rad_s = -2.05f / 1.05f;
        assert(autopilot_core_step(&ap, 2785, &in, &out) == 0);
        assert(out.action[2] > 0.04f);        /* accelerates beyond old 2.05 m/s cap */
        assert(fabsf(out.action[3]) < 0.02f); /* zero far-range yaw weave */
    }

    puts("test_impact_arrest_falling_lift_and_fast_green_cruise PASS");
}

static void test_airborne_start_yaw_calm_and_ground_takeoff_level(void)
{
    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = HARDWARE_BATTERY_CELLS;
    msp.battery_volts = (DRONE_HW_VERSION == 2) ? 7.90f : 3.70f;
    msp.mission_supported = 1; msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 1070;
    mtf.valid = 1; mtf.flow_quality = 110;

    AutopilotInput in = {0};
    in.human_arm = 1; in.human_override = 1; in.fc_armed = 1; in.interlock_ok = 1;
    in.msp = &msp; in.mtf = &mtf;
    AutopilotOutput out;

    /* 1. Bug #008 Ep #8 + restored scan speed: airborne_start at 1.07 m holds heading calmly
     *    for the first 0.5 s, then resumes full 72 deg/s / <= 1.6 rad/s wide-angle yaw scan. */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        float max_yaw_first_450ms = 0.0f;
        float max_yaw_all_scan = 0.0f;
        for (int k = 0; k < 400; ++k) {
            uint64_t t = 1000 + (uint64_t)(k * 14);
            msp.last_mission_ms = t;
            mtf.range_received_ms = t;
            mtf.received_ms = t;
            assert(autopilot_core_step(&ap, t, &in, &out) == 0);
            assert(ap.state == AP_LONG_RANGE_FUNNEL);
            float yr = fabsf(out.action[3] * FLIGHT_MAX_RATE_RAD_S);
            if (t - 1000 < 450 && yr > max_yaw_first_450ms) max_yaw_first_450ms = yr;
            if (yr > max_yaw_all_scan) max_yaw_all_scan = yr;
        }
        assert(max_yaw_first_450ms < 0.05f);
        assert(max_yaw_all_scan > 1.00f && max_yaw_all_scan <= 1.62f);
    }

    /* 2. Bug #008 Ep #11: ground takeoff (tof=20 mm) stays dead-level even if ESKF carries
     *    residual lateral velocity, so the quad lifts cleanly off the floor. */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        mtf.distance_mm = 20;
        mtf.range_received_ms = 1000;
        mtf.received_ms = 1000;
        msp.last_mission_ms = 1000;
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
        ap.state = AP_TAKEOFF_CLIMB;
        ap.state_entered_ms = 1900;
        ap.eskf.calib_done = 1;
        ap.eskf.tof_initialized = 1;
        ap.eskf.tof_valid = 1;
        ap.eskf.h_agl_m = 0.02f;
        ap.eskf.z_arena_m = 0.02f;
        ap.eskf.x[3] = 2.0f;
        ap.eskf.x[4] = -3.5f;
        msp.roll_deg = 0.0f;
        msp.pitch_deg = 0.0f;
        msp.last_mission_ms = 2000;
        mtf.range_received_ms = 2000;
        mtf.received_ms = 2000;
        assert(autopilot_core_step(&ap, 2000, &in, &out) == 0);
        assert(fabsf(out.action[1] * FLIGHT_MAX_RATE_RAD_S) < 0.10f);
        assert(fabsf(out.action[2] * FLIGHT_MAX_RATE_RAD_S) < 0.10f);
    }

    puts("test_airborne_start_yaw_calm_and_ground_takeoff_level PASS");
}

static void test_v2_vibration_floor_no_false_impact_and_real_hit_detect(void)
{
    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = HARDWARE_BATTERY_CELLS;
    msp.battery_volts = (DRONE_HW_VERSION == 2) ? 8.00f : 3.80f;
    msp.mission_supported = 1; msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 1050;
    mtf.valid = 1; mtf.flow_quality = 95;

    AutopilotInput in = {0};
    in.human_arm = 1; in.human_override = 1; in.fc_armed = 1; in.interlock_ok = 1;
    in.msp = &msp; in.mtf = &mtf;
    AutopilotOutput out;

    /* 1. Bug #010 regression: even if runtime_params passes legacy V1 impact_g=1.00,
     *    V2 hover vibration (imp=2.4..3.2 g, fwd=1.6..2.3 g) learned during standoff MUST
     *    NOT false-trigger commit_impact at r_fwd=0.60 m OR retreat_secondary_impact! */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        cfg.impact_fwd_decel_g = 1.00f;
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        mtf.range_received_ms = 1000;
        mtf.received_ms = 1000;
        msp.last_mission_ms = 1000;
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);

        ap.state = AP_STANDOFF_ALIGN;
        ap.state_entered_ms = 1000;
        ap.eskf.calib_done = 1;
        ap.eskf.target_locked = 1;
        ap.eskf.last_vis_kind = VISION_LAMP_PAIR;
        ap.eskf.armor_yaw_rad = 3.14159265f;
        ap.eskf.x[0] = 1.05f;
        ap.eskf.x[1] = 0.0f;
        ap.eskf.x[2] = 0.01f;
        ap.eskf.z_arena_m = 1.05f;
        ap.eskf.h_agl_m = 1.05f;
        ap.eskf.tof_valid = 1;
        ap.eskf.flow_valid = 1;

        for (int k = 1; k <= 50; ++k) {
            uint64_t t = 1000 + (uint64_t)(k * 14);
            ap.eskf.last_vis_ms = t;
            ap.eskf.x[0] = 1.05f;
            ap.eskf.x[1] = 0.0f;
            ap.eskf.x[2] = 0.01f;
            msp.mission_impact_peak_g = (k % 2 == 0) ? 2.80f : 3.20f;
            msp.mission_forward_decel_peak_g = (k % 2 == 0) ? 1.85f : 2.30f;
            msp.last_mission_ms = t;
            mtf.range_received_ms = t;
            mtf.received_ms = t;
            assert(autopilot_core_step(&ap, t, &in, &out) == 0);
        }
        assert(ap.vib_fwd_floor_g > 1.80f && ap.vib_tot_floor_g > 2.60f);

        /* Enter AP_COMMIT_STRIKE at r=0.60 m with V2 motor buzz (fwd=2.55, imp=3.14): no false hit! */
        ap.state = AP_COMMIT_STRIKE;
        ap.state_entered_ms = 1800;
        ap.eskf.x[0] = 0.60f;
        ap.eskf.x[1] = 0.0f;
        ap.eskf.x[2] = 0.01f;
        ap.eskf.x[3] = 0.80f;
        msp.pitch_deg = 12.0f;
        msp.mission_impact_peak_g = 3.14f;
        msp.mission_forward_decel_peak_g = 2.55f;
        for (int k = 1; k <= 20; ++k) {
            uint64_t t = 1800 + (uint64_t)(k * 14);
            ap.eskf.x[0] = 0.60f; /* stay inside r_fwd < 0.65 early-impact gate */
            ap.eskf.last_vis_ms = t;
            msp.last_mission_ms = t;
            mtf.range_received_ms = t;
            mtf.received_ms = t;
            assert(autopilot_core_step(&ap, t, &in, &out) == 0);
            assert(ap.state == AP_COMMIT_STRIKE);
        }

        /* In AP_RETREAT_RESET at elapsed=200 ms with same V2 buzz: no false secondary impact! */
        ap.state = AP_RETREAT_RESET;
        ap.state_entered_ms = 2200;
        ap.retreat_target_m = 1.05f;
        msp.pitch_deg = -7.0f;
        msp.mission_impact_peak_g = 2.62f;
        msp.mission_forward_decel_peak_g = 2.55f;
        msp.last_mission_ms = 2400;
        mtf.range_received_ms = 2400;
        mtf.received_ms = 2400;
        assert(autopilot_core_step(&ap, 2400, &in, &out) == 0);
        assert(ap.state == AP_RETREAT_RESET);

        /* Real armor collision in AP_TERMINAL_BALLISTIC (imp=7.5 g, fwd=6.0 g) MUST trigger! */
        ap.state = AP_TERMINAL_BALLISTIC;
        ap.state_entered_ms = 2500;
        ap.ballistic_fwd_speed_m_s = 1.45f;
        ap.eskf.x[0] = 0.16f;
        ap.eskf.x[3] = 1.45f;
        msp.pitch_deg = 6.0f;
        msp.mission_impact_peak_g = 7.50f;
        msp.mission_forward_decel_peak_g = 6.00f;
        msp.last_mission_ms = 2560;
        mtf.range_received_ms = 2560;
        mtf.received_ms = 2560;
        assert(autopilot_core_step(&ap, 2560, &in, &out) == 0);
        assert(ap.state == AP_IMPACT_ARREST);
        assert(ap.impact_count == 1);
    }

    /* 2. Quiet V1 baseline (fwd=0.15 g, imp=0.80 g) still triggers on gentle 3.39 / 3.33 g hit edge */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        cfg.impact_fwd_decel_g = 1.00f;
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        mtf.range_received_ms = 1000;
        mtf.received_ms = 1000;
        msp.last_mission_ms = 1000;
        assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
        ap.vib_fwd_floor_g = 0.15f;
        ap.vib_tot_floor_g = 1.60f;
        ap.state = AP_TERMINAL_BALLISTIC;
        ap.state_entered_ms = 2000;
        ap.ballistic_fwd_speed_m_s = 1.45f;
        ap.eskf.calib_done = 1;
        ap.eskf.target_locked = 1;
        ap.eskf.armor_yaw_rad = 3.14159265f;
        ap.eskf.x[0] = 0.15f;
        ap.eskf.x[3] = 1.20f;
        msp.pitch_deg = 2.0f;
        msp.mission_impact_peak_g = 3.39f;
        msp.mission_forward_decel_peak_g = 3.33f;
        msp.last_mission_ms = 2050;
        mtf.range_received_ms = 2050;
        mtf.received_ms = 2050;
        assert(autopilot_core_step(&ap, 2050, &in, &out) == 0);
        assert(ap.state == AP_IMPACT_ARREST);
        assert(ap.impact_count == 1);
    }

    puts("test_v2_vibration_floor_no_false_impact_and_real_hit_detect PASS");
}

static void test_v2_impact_arrest_headroom_and_early_wall_cut(void)
{
    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = HARDWARE_BATTERY_CELLS;
    msp.battery_volts = (DRONE_HW_VERSION == 2) ? 8.00f : 3.80f;
    msp.mission_supported = 1; msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 1050;
    mtf.valid = 1; mtf.flow_quality = 95;

    AutopilotInput in = {0};
    in.human_arm = 1; in.human_override = 1; in.fc_armed = 1; in.interlock_ok = 1;
    in.msp = &msp; in.mtf = &mtf;
    AutopilotOutput out;
    const float mg = HARDWARE_MASS_KG * 9.81f;

    AutopilotConfig cfg;
    autopilot_config_default(&cfg);
    AutopilotCore ap;
    autopilot_core_reset(&ap, &cfg);
    mtf.range_received_ms = 1000;
    mtf.received_ms = 1000;
    msp.last_mission_ms = 1000;
    assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);

    ap.state = AP_IMPACT_ARREST;
    ap.state_entered_ms = 2000;
    ap.eskf.calib_done = 1;
    ap.eskf.target_locked = 1;
    ap.eskf.target_anchored = 1;
    ap.eskf.armor_yaw_rad = 3.14159265f; /* Base at +X */
    ap.eskf.z_arena_m = 1.05f;
    ap.eskf.h_agl_m = 1.05f;
    ap.eskf.tof_valid = 1;
    ap.eskf.flow_valid = 1;

    /* 1. Bug #011 Hit #2/#3: pitched +24 deg INTO Base right after impact MUST cut thrust
     *    below 0.72*mg (instead of pushing at 1.0*mg into a 2nd wall hit) and cap pitch rate <= 4.2 rad/s! */
    msp.roll_deg = -10.0f;
    msp.pitch_deg = 24.0f;
    msp.rates_rad_s[0] = -2.0f;
    msp.rates_rad_s[1] = 4.5f;
    msp.rates_rad_s[2] = 2.0f;
    msp.last_mission_ms = 2060;
    mtf.range_received_ms = 2060;
    mtf.received_ms = 2060;
    assert(autopilot_core_step(&ap, 2060, &in, &out) == 0);
    assert(out.thrust_n <= 0.72f * mg);
    assert(fabsf(out.action[2] * FLIGHT_MAX_RATE_RAD_S) <= 4.25f);

    /* 2. Bug #011 Hit #3 severe side-roll (-53 deg) + fast sink (-2.4 m/s) MUST NOT pump 2.2 N
     *    (2.1*mg) thrust that pins M2=2047 and desyncs ESC: cap <= 1.15*mg while cos_tilt < 0.65! */
    msp.roll_deg = -53.0f;
    msp.pitch_deg = -13.0f;
    msp.rates_rad_s[0] = -2.7f;
    msp.rates_rad_s[1] = -5.5f;
    msp.rates_rad_s[2] = 3.1f;
    ap.eskf.z_arena_m = 0.85f;
    ap.eskf.h_agl_m = 0.85f;
    ap.eskf.vz_m_s = -2.4f;
    ap.eskf.x[5] = -2.4f;
    msp.last_mission_ms = 2120;
    mtf.range_received_ms = 2120;
    mtf.received_ms = 2120;
    assert(autopilot_core_step(&ap, 2120, &in, &out) == 0);
    assert(out.thrust_n <= 1.16f * mg);
    assert(fabsf(out.action[1] * FLIGHT_MAX_RATE_RAD_S) <= 4.25f);

    puts("test_v2_impact_arrest_headroom_and_early_wall_cut PASS");
}

static void test_rotating_outpost_phase_commit_and_ttg(void)
{
    /* 1. Verify AP_PROFILE_SAME_SIDE_PAD1 selects Outpost descent waypoint vs Base 2-wp route */
    {
        AutopilotConfig c_op, c_base;
        autopilot_config_default(&c_op);
        c_op.target_mode = AP_TARGET_OUTPOST;
        autopilot_apply_profile_defaults(&c_op, AP_PROFILE_SAME_SIDE_PAD1);
        assert(c_op.waypoint_count == 1 && c_op.waypoints[0].z_arena_m < 1.40f);

        autopilot_config_default(&c_base);
        c_base.target_mode = AP_TARGET_BASE;
        autopilot_apply_profile_defaults(&c_base, AP_PROFILE_SAME_SIDE_PAD1);
        assert(c_base.waypoint_count == 2);
    }

    AutopilotConfig cfg;
    autopilot_config_default(&cfg);
    cfg.target_mode = AP_TARGET_OUTPOST;
    cfg.aim_altitude_m = 1.46f;
    cfg.strike_speed_m_s = 1.45f;

    AutopilotCore ap;
    autopilot_core_reset(&ap, &cfg);

    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = HARDWARE_BATTERY_CELLS;
    msp.battery_volts = (DRONE_HW_VERSION == 2) ? 8.00f : 3.80f;
    msp.mission_supported = 1; msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 1450;
    mtf.valid = 1; mtf.flow_quality = 95;

    AutopilotInput in = {0};
    in.human_arm = 1; in.human_override = 1; in.fc_armed = 1; in.interlock_ok = 1;
    in.msp = &msp; in.mtf = &mtf;
    AutopilotOutput out;

    mtf.range_received_ms = 1000; mtf.received_ms = 1000; msp.last_mission_ms = 1000;
    assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);

    /* Configure settled rotating Outpost lock at r_front = 0.90 m (axis at x = 1.168 m) */
    ap.state = AP_STANDOFF_ALIGN;
    ap.state_entered_ms = 2000;
    ap.eskf.calib_done = 1;
    ap.eskf.target_locked = 1;
    ap.eskf.tof_valid = 1;
    ap.eskf.tof_initialized = 1;
    ap.eskf.z_arena_m = 1.405f;
    ap.eskf.h_agl_m = 1.405f;
    ap.eskf.prev_raw_tof_m = 1.405f;
    ap.eskf.ego_pos[0] = 0.0f; ap.eskf.ego_pos[1] = 0.0f;
    ap.eskf.x[3] = 0.0f; ap.eskf.x[4] = 0.0f; ap.eskf.x[5] = 0.0f;
    ap.eskf.outpost.enabled = 1;
    ap.eskf.outpost.axis_valid = 1;
    ap.eskf.outpost.locked = 1;
    ap.eskf.outpost.stationary = 0;
    ap.eskf.outpost.omega_sign = 1;
    ap.eskf.outpost.omega_rad_s = OUTPOST_OMEGA_MAG_RAD_S;
    ap.eskf.outpost.axis_xy[0] = 0.90f + OUTPOST_RADIUS_M;
    ap.eskf.outpost.axis_xy[1] = 0.0f;
    ap.eskf.outpost.layout_complete = 1;
    ap.eskf.outpost.mean_z_m = 1.46f;
    ap.eskf.outpost.plate_z[0] = 1.46f;
    ap.eskf.outpost.plate_z[1] = 1.36f;
    ap.eskf.outpost.plate_z[2] = 1.56f;
    ap.eskf.outpost.plate_hits[0] = 5;
    ap.eskf.outpost.plate_hits[1] = 5;
    ap.eskf.outpost.plate_hits[2] = 5;
    ap.eskf.outpost.t_ref_s = 3.0;
    ap.eskf.outpost.last_obs_ms = 2980;
    ap.outpost_atk_yaw_rad = 0.0f;
    ap.outpost_atk_yaw_set = 1;

    /* 2. Out-of-phase (plate 0 crossing in 1.25 s vs ~0.88 s flight time): MUST NOT commit */
    ap.eskf.outpost.phase0_rad = 3.14159265f - OUTPOST_OMEGA_MAG_RAD_S * 1.25f;
    ap.last_step_ms = 2986;
    mtf.range_received_ms = 3000; mtf.received_ms = 3000; msp.last_mission_ms = 3000;
    assert(autopilot_core_step(&ap, 3000, &in, &out) == 0);
    assert(ap.state == AP_STANDOFF_ALIGN);

    /* 3. Inside phase window (plate 0 crossing in 0.95 s) BUT climbing at +0.22 m/s: MUST NOT commit */
    ap.eskf.outpost.phase0_rad = 3.14159265f - OUTPOST_OMEGA_MAG_RAD_S * 0.95f;
    ap.eskf.x[5] = 0.22f;
    ap.eskf.vz_m_s = 0.22f;
    mtf.distance_mm = 1408;
    mtf.range_received_ms = 3014; mtf.received_ms = 3014; msp.last_mission_ms = 3014;
    assert(autopilot_core_step(&ap, 3014, &in, &out) == 0);
    assert(ap.state == AP_STANDOFF_ALIGN);

    /* 4. Inside phase window & vertically calm -> MUST commit to AP_COMMIT_STRIKE */
    ap.eskf.x[5] = 0.0f;
    ap.eskf.vz_m_s = 0.0f;
    mtf.distance_mm = 1405;
    ap.eskf.z_arena_m = 1.405f;
    ap.eskf.outpost.t_ref_s = 3.028;
    ap.eskf.outpost.phase0_rad = 3.14159265f - OUTPOST_OMEGA_MAG_RAD_S * 0.95f;
    ap.eskf.outpost.last_obs_ms = 3020;
    mtf.range_received_ms = 3028; mtf.received_ms = 3028; msp.last_mission_ms = 3028;
    assert(autopilot_core_step(&ap, 3028, &in, &out) == 0);
    assert(ap.state == AP_COMMIT_STRIKE);
    assert(ap.outpost_strike_plate == 0);

    /* 5. In AP_COMMIT_STRIKE: tight TTG (0.60 m left, 0.36 s to go, v=0.2 m/s) commands strong
     *    forward pitch; overspeeding early (0.35 m left, 0.45 s to go, v=1.9 m/s) pitches back! */
    ap.state_entered_ms = 2800;
    ap.eskf.ego_pos[0] = 0.30f; /* r_front = 0.60 m */
    ap.eskf.x[3] = 0.20f;
    ap.eskf.outpost.t_ref_s = 3.042;
    ap.eskf.outpost.phase0_rad = 3.14159265f - OUTPOST_OMEGA_MAG_RAD_S * 0.36f;
    mtf.range_received_ms = 3042; mtf.received_ms = 3042; msp.last_mission_ms = 3042;
    assert(autopilot_core_step(&ap, 3042, &in, &out) == 0);
    assert(out.action[2] > 0.08f);

    ap.eskf.ego_pos[0] = 0.50f; /* r_front = 0.40 m -> r_rem = 0.34 m */
    ap.eskf.x[3] = 1.95f;
    msp.pitch_deg = 12.0f;
    ap.eskf.outpost.t_ref_s = 3.056;
    ap.eskf.outpost.phase0_rad = 3.14159265f - OUTPOST_OMEGA_MAG_RAD_S * 0.45f;
    mtf.range_received_ms = 3056; mtf.received_ms = 3056; msp.last_mission_ms = 3056;
    assert(autopilot_core_step(&ap, 3056, &in, &out) == 0);
    assert(out.action[2] < -0.05f);

    /* 6. Azimuthal symmetry: drone drifted +0.25 m sideways in AP_STANDOFF_ALIGN aligns to live
     *    radial line (lat_axis == 0) and commits cleanly without fighting a stale attack corridor! */
    ap.state = AP_STANDOFF_ALIGN;
    ap.state_entered_ms = 3100;
    ap.outpost_strike_plate = -1;
    ap.eskf.ego_pos[0] = 0.02f;
    ap.eskf.ego_pos[1] = 0.25f;
    ap.eskf.x[3] = 0.0f; ap.eskf.x[4] = 0.0f; ap.eskf.x[5] = 0.0f;
    ap.eskf.vz_m_s = 0.0f;
    ap.eskf.z_arena_m = 1.405f;
    msp.pitch_deg = 0.0f;
    float dx_sym = ap.eskf.outpost.axis_xy[0] - ap.eskf.ego_pos[0];
    float dy_sym = ap.eskf.outpost.axis_xy[1] - ap.eskf.ego_pos[1];
    float atk_sym = atan2f(dy_sym, dx_sym);
    float psi_sym = atk_sym + 3.14159265f;
    ap.eskf.outpost.t_ref_s = 3.200;
    ap.eskf.outpost.phase0_rad = psi_sym - OUTPOST_OMEGA_MAG_RAD_S * 0.96f;
    ap.eskf.outpost.last_obs_ms = 3190;
    ap.last_step_ms = 3186;
    mtf.distance_mm = 1405;
    for (uint64_t ts = 3200; ts <= 3320 && ap.state != AP_COMMIT_STRIKE; ts += 14) {
        mtf.range_received_ms = ts; mtf.received_ms = ts; msp.last_mission_ms = ts;
        assert(autopilot_core_step(&ap, ts, &in, &out) == 0);
    }
    assert(ap.state == AP_COMMIT_STRIKE);
    assert(fabsf(ap.outpost_atk_yaw_rad - atk_sym) < 0.02f);

    puts("test_rotating_outpost_phase_commit_and_ttg PASS");
}

int main(void)
{
    test_adaptive_standoff_and_tw_cap();
    test_20m_profile_and_fsm_transitions();
    test_commit_gate_and_strike_controls();
    test_escape_arrest_and_retreat_handoff();
    test_real_flight_impact_damping_and_speed_lead();
    test_anchored_lost_vision_research_and_calm_retreat();
    test_impact_arrest_falling_lift_and_fast_green_cruise();
    test_airborne_start_yaw_calm_and_ground_takeoff_level();
    test_v2_vibration_floor_no_false_impact_and_real_hit_detect();
    test_v2_impact_arrest_headroom_and_early_wall_cut();
    test_rotating_outpost_phase_commit_and_ttg();
    return 0;
}
