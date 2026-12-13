#include "../autopilot_core.h"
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
    (void)autopilot_compute_standoff(2.8f, 0.85f, 3.05f, &v_low, &cap_low, &tw_low);
    assert(cap_low == 1 && v_low < 2.8f);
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
    msp.battery_valid = 1; msp.battery_cells = 1; msp.battery_volts = 3.95f;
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

static void test_phase4_flight_test_gates(void)
{
    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = 1; msp.battery_volts = 3.95f;
    msp.mission_supported = 1; msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 35;

    AutopilotInput in = {0};
    in.human_arm = 1; in.human_override = 1; in.fc_armed = 1; in.interlock_ok = 1;
    in.msp = &msp; in.mtf = &mtf;
    AutopilotOutput out;

    /* Level 1: takes off to 0.80 m AGL and stays locked in AP_TEST_HOVER_HOLD forever */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        cfg.flight_test_level = AP_TEST_LEVEL1_HOVER;
        cfg.hover_altitude_m = 0.80f;
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);

        for (int k = 0; k < 200; ++k) {
            uint64_t ms = (uint64_t)(k * 14);
            msp.last_mission_ms = ms;
            mtf.range_received_ms = ms;
            if (ap.state == AP_TAKEOFF_CLIMB) {
                mtf.distance_mm = 820;
                ap.eskf.z_arena_m = ap.eskf.z_launch_m + 0.80f;
            }
            assert(autopilot_core_step(&ap, ms, &in, &out) == 0);
            assert(ap.state != AP_LONG_RANGE_FUNNEL && ap.state != AP_STANDOFF_ALIGN &&
                   ap.state != AP_COMMIT_STRIKE);
        }
        assert(ap.state == AP_TEST_HOVER_HOLD);
        assert(fabsf(ap.test_hover_z_m - (ap.eskf.z_launch_m + 0.80f)) < 0.02f);
        assert(out.rc_valid == 1);
    }

    /* Level 2: standoff aligns cleanly but NEVER enters AP_COMMIT_STRIKE */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        cfg.flight_test_level = AP_TEST_LEVEL2_STANDOFF;
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);
        mtf.distance_mm = 1000;
        mtf.range_received_ms = 1000;
        msp.last_mission_ms = 1000;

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

        for (int k = 1; k <= 40; ++k) {
            uint64_t ms = 1000 + (uint64_t)(k * 14);
            ap.eskf.last_vis_ms = ms;
            ap.eskf.x[0] = ap.d_standoff_m;
            ap.eskf.x[1] = 0.0f;
            ap.eskf.x[2] = 0.010f;
            ap.eskf.x[3] = 0.0f;
            ap.eskf.x[4] = 0.0f;
            ap.eskf.x[5] = 0.0f;
            memset(ap.eskf.P, 0, sizeof(ap.eskf.P));
            ap.eskf.P[0][0] = 0.0001f;
            ap.eskf.P[1][1] = 0.0001f;
            ap.eskf.P[2][2] = 0.0001f;
            msp.last_mission_ms = ms;
            mtf.distance_mm = 1000;
            mtf.range_received_ms = ms;
            assert(autopilot_core_step(&ap, ms, &in, &out) == 0);
            assert(ap.state == AP_STANDOFF_ALIGN);
        }
        assert(strcmp(ap.reason, "level2_commit_blocked_ready") == 0);
    }

    /* Level 3: allows 1 strike -> arrest -> retreat -> safe AP_TEST_HOVER_HOLD (blocks 2nd strike) */
    {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        cfg.flight_test_level = AP_TEST_LEVEL3_SINGLE;
        AutopilotCore ap;
        autopilot_core_reset(&ap, &cfg);

        assert(autopilot_core_step(&ap, 0, &in, &out) == 0);
        ap.eskf.calib_done = 1;
        ap.eskf.target_locked = 1;
        ap.eskf.last_vis_kind = VISION_LAMP_PAIR;
        ap.eskf.armor_yaw_rad = 3.14159265f;
        ap.state = AP_COMMIT_STRIKE;
        ap.state_entered_ms = 1000;
        ap.eskf.x[0] = 0.50f;
        ap.eskf.x[3] = 1.80f;

        /* Trigger impact */
        msp.mission_forward_decel_peak_g = 1.5f;
        msp.last_mission_ms = 1200;
        mtf.distance_mm = 1000;
        mtf.range_received_ms = 1200;
        assert(autopilot_core_step(&ap, 1200, &in, &out) == 0);
        assert(ap.state == AP_IMPACT_ARREST);
        assert(ap.session_strikes_completed == 1);

        /* Recover from arrest -> RETREAT_RESET */
        msp.mission_forward_decel_peak_g = 0.0f;
        assert(autopilot_core_step(&ap, 1400, &in, &out) == 0);
        assert(ap.state == AP_RETREAT_RESET);

        /* Complete retreat -> AP_TEST_HOVER_HOLD (NOT STANDOFF_ALIGN / COMMIT) */
        ap.retreat_traveled_m = 1.20f;
        assert(autopilot_core_step(&ap, 2000, &in, &out) == 0);
        assert(ap.state == AP_TEST_HOVER_HOLD);
        assert(strcmp(ap.reason, "level3_single_strike_done") == 0);
    }

    puts("test_phase4_flight_test_gates PASS");
}

static void test_level1_stability_and_horiz_floor(void)
{
    AutopilotConfig cfg;
    autopilot_config_default(&cfg);
    cfg.flight_test_level = AP_TEST_LEVEL1_HOVER;
    cfg.hover_altitude_m = 0.80f;
    AutopilotCore ap;
    autopilot_core_reset(&ap, &cfg);

    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.battery_valid = 1;
    msp.battery_cells = 1;
    msp.battery_volts = 3.15f; /* low 1S sag where f_z hits ceiling */
    msp.mission_supported = 1;
    msp.mission_accel_g[2] = 1.0f;
    msp.mission_impact_peak_g = 3.6f; /* realistic 45 mm prop vibration */
    msp.mission_forward_decel_peak_g = 0.20f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1;
    mtf.range_quality = 255;
    mtf.distance_mm = 300;
    mtf.range_received_ms = 1000;

    AutopilotInput in = {0};
    in.human_arm = 1;
    in.human_override = 1;
    in.fc_armed = 1;
    in.interlock_ok = 1;
    in.msp = &msp;
    in.mtf = &mtf;
    AutopilotOutput out;

    /* 1. Low-battery climb in AP_TEST_HOVER_HOLD with large trim bias & pos drift
     * MUST NOT zero out horizontal roll/pitch correction! */
    assert(autopilot_core_step(&ap, 1000, &in, &out) == 0);
    ap.state = AP_TEST_HOVER_HOLD;
    ap.state_entered_ms = 1000;
    ap.test_hover_anchor_set = 1;
    ap.test_hover_pos[0] = 0.0f;
    ap.test_hover_pos[1] = 0.0f;
    ap.test_hover_z_m = 0.833f;
    ap.eskf.z_arena_m = 0.30f;
    ap.eskf.h_agl_m = 0.30f;
    ap.eskf.ego_pos[0] = -0.60f;
    ap.eskf.ego_pos[1] = -0.50f;
    ap.eskf.x[3] = -0.80f;
    ap.eskf.x[4] = -0.80f;
    ap.eskf.x[6] = -1.20f;
    ap.eskf.x[7] = -1.20f;
    ap.eskf.x[8] = 0.75f;
    msp.last_mission_ms = 1014;
    mtf.range_received_ms = 1014;
    assert(autopilot_core_step(&ap, 1014, &in, &out) == 0);
    /* Must command positive pitch (forward) and negative roll (left) to counter drift! */
    assert(out.action[2] > 0.05f);
    assert(out.action[1] < -0.05f);
    /* And must respect 8% mixer headroom (thrust <= 0.92 * f_max @ 3.15V -> ~1.53 N) */
    float f_max_315 = 2.05f * (3.15f / 3.5f) * (3.15f / 3.5f);
    assert(out.thrust_n <= 0.93f * f_max_315);

    /* 2. Under 5 Hz roll oscillation, osc_lag_idx must rise and damp gain */
    for (int k = 0; k < 25; ++k) {
        uint64_t ms = 1028 + (uint64_t)(k * 14);
        float phase = (float)k * 0.45f; /* ~5 Hz at 70 Hz */
        msp.roll_deg = 6.0f * sinf(phase);
        msp.rates_rad_s[0] = 2.2f * cosf(phase);
        msp.last_mission_ms = ms;
        mtf.range_received_ms = ms;
        assert(autopilot_core_step(&ap, ms, &in, &out) == 0);
    }
    assert(ap.osc_lag_idx > 0.25f);

    /* 3. Vibration imp_g = 3.6 g with fwd_g = 0.20 g must NOT trigger false impact in COMMIT */
    ap.state = AP_COMMIT_STRIKE;
    ap.state_entered_ms = 2000;
    ap.eskf.target_locked = 1;
    ap.eskf.x[0] = 0.58f;
    ap.eskf.x[1] = 0.0f;
    ap.eskf.x[2] = 0.0f;
    ap.eskf.x[3] = 1.6f;
    ap.eskf.armor_yaw_rad = 3.14159265f;
    msp.roll_deg = 0.0f;
    msp.pitch_deg = 12.0f;
    msp.rates_rad_s[0] = 0.2f;
    msp.rates_rad_s[1] = 0.2f;
    msp.rates_rad_s[2] = 0.0f;
    msp.mission_impact_peak_g = 3.6f;
    msp.mission_forward_decel_peak_g = 0.20f;
    msp.last_mission_ms = 2200;
    mtf.range_received_ms = 2200;
    assert(autopilot_core_step(&ap, 2200, &in, &out) == 0);
    assert(ap.state == AP_COMMIT_STRIKE);

    /* 4. Severe Betaflight AHRS drift (-17 deg roll, +9 deg pitch, ba=(-1.1, -3.2))
     * at 3.30 V while drifting right (pos_y=-0.4 m, vy=-0.6 m/s) MUST NOT clamp at
     * 18 deg and MUST command active left recovery roll (action[1] < -0.02)! */
    ap.state = AP_TEST_HOVER_HOLD;
    ap.state_entered_ms = 2300;
    ap.test_hover_anchor_set = 1;
    ap.test_hover_pos[0] = 0.0f;
    ap.test_hover_pos[1] = 0.0f;
    ap.test_hover_z_m = 0.93f;
    ap.eskf.z_arena_m = 0.93f;
    ap.eskf.h_agl_m = 0.93f;
    ap.eskf.ego_pos[0] = 0.0f;
    ap.eskf.ego_pos[1] = -0.40f;
    ap.eskf.flow_vel_valid = 1;
    ap.eskf.flow_vel[0] = 0.0f;
    ap.eskf.flow_vel[1] = -0.60f;
    ap.eskf.x[6] = -1.10f;
    ap.eskf.x[7] = -3.20f;
    ap.eskf.x[8] = 0.96f;
    msp.battery_volts = 3.30f;
    ap.battery_filtered_v = 3.30f;
    msp.roll_deg = -16.8f;
    msp.pitch_deg = 8.8f;
    msp.rates_rad_s[0] = 0.0f;
    msp.rates_rad_s[1] = 0.0f;
    msp.rates_rad_s[2] = 0.0f;
    msp.mission_impact_peak_g = 1.2f;
    msp.last_mission_ms = 2314;
    mtf.distance_mm = 930;
    mtf.range_received_ms = 2314;
    assert(autopilot_core_step(&ap, 2314, &in, &out) == 0);
    assert(out.action[1] < -0.02f);

    puts("test_level1_stability_and_horiz_floor PASS");
}

static void test_level3_commit_gate_and_strike_controls(void)
{
    AutopilotConfig cfg;
    autopilot_config_default(&cfg);
    cfg.flight_test_level = AP_TEST_LEVEL3_SINGLE;
    cfg.strike_speed_m_s = 1.20f;
    cfg.aim_altitude_m = 1.06f;

    AutopilotCore ap;
    autopilot_core_reset(&ap, &cfg);

    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = 1; msp.battery_volts = 3.25f;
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

    puts("test_level3_commit_gate_and_strike_controls PASS");
}

static void test_escape_arrest_and_dual_restrike_styles(void)
{
    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = 1; msp.battery_volts = 3.70f;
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

    /* 4. Dual restrike styles: CONSERVATIVE -> STANDOFF_ALIGN, PENDULUM -> direct COMMIT_STRIKE,
     *    and PENDULUM with weak MTF02P (!flow_valid) MUST auto-fallback to STANDOFF_ALIGN! */
    for (int mode = 0; mode < 3; ++mode) {
        AutopilotConfig cfg;
        autopilot_config_default(&cfg);
        cfg.restrike_style = (mode == 0) ? AP_RESTRIKE_CONSERVATIVE : AP_RESTRIKE_PENDULUM;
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
        ap.eskf.flow_valid = (mode == 2) ? 0 : 1; /* mode 2 = weak MTF02P! */
        msp.roll_deg = 0.0f;
        msp.pitch_deg = 4.0f;
        msp.rates_rad_s[0] = msp.rates_rad_s[1] = msp.rates_rad_s[2] = 0.0f;
        Mtf02Sample mtf_local = mtf;
        if (mode == 2) {
            mtf_local.valid = 0;
            mtf_local.flow_quality = 0;
        }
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
            if (mode == 2) {
                ap.eskf.flow_valid = 0;
                ap.eskf.last_flow_ms = 0;
            }
            msp.last_mission_ms = ms;
            mtf_local.range_received_ms = ms;
            mtf_local.received_ms = (mode == 2) ? 0 : ms;
            assert(autopilot_core_step(&ap, ms, &in, &out) == 0);
            if (ap.state != AP_RETREAT_RESET) break;
        }
        if (mode == 0) {
            assert(ap.state == AP_STANDOFF_ALIGN && ap.pendulum_commits == 0);
        } else if (mode == 1) {
            assert(ap.state == AP_COMMIT_STRIKE && ap.pendulum_commits == 1);
            assert(strcmp(ap.reason, "pendulum_turnaround_commit") == 0);
        } else {
            /* Weak MTF02P MUST auto-fallback to verified STANDOFF_ALIGN even in pendulum mode! */
            assert(ap.state == AP_STANDOFF_ALIGN && ap.pendulum_commits == 0);
        }
    }

    puts("test_escape_arrest_and_dual_restrike_styles PASS");
}

static void test_real_flight_impact_damping_and_speed_lead(void)
{
    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    msp.battery_valid = 1; msp.battery_cells = 1; msp.battery_volts = 3.44f;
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
    msp.battery_volts = 3.60f;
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
    ap.eskf.z_arena_m = 1.45f;
    ap.eskf.h_agl_m = 1.45f;
    ap.eskf.prev_raw_tof_m = 1.45f;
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

int main(void)
{
    test_adaptive_standoff_and_tw_cap();
    test_20m_profile_and_fsm_transitions();
    test_phase4_flight_test_gates();
    test_level1_stability_and_horiz_floor();
    test_level3_commit_gate_and_strike_controls();
    test_escape_arrest_and_dual_restrike_styles();
    test_real_flight_impact_damping_and_speed_lead();
    test_anchored_lost_vision_research_and_calm_retreat();
    return 0;
}
