#include "mission_control.h"
#include "flight_control.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static MspClient make_msp(uint64_t t, float roll, float pitch, float yaw,
                          float battery_v, int armed, int override_on,
                          int crashflip, int interlock, float impact_g,
                          float fwd_decel_g, int mission_ok)
{
    MspClient m;
    memset(&m, 0, sizeof(m));
    m.fd = -1;
    memcpy(m.fc_variant, "BTFL", 5);
    m.api_major = 1; m.api_minor = 48;
    m.fc_major = 26; m.fc_minor = 6; m.fc_patch = 2;
    m.bf_custom_snapshot = 1;
    m.snapshot_supported = 1;
    m.mission_supported = mission_ok;
    m.box_count = 3;
    m.box_ids[0] = 0; m.box_ids[1] = 50; m.box_ids[2] = 27;
    m.active_modes_length = 1;
    m.active_modes[0] = (armed ? 1U : 0U) | (override_on ? 2U : 0U);
    m.last_modes_ms = t;
    m.last_snapshot_ms = t;
    m.last_attitude_ms = t;
    m.last_imu_ms = t;
    m.last_mission_ms = mission_ok ? t : 0;
    m.last_battery_ms = t;
    m.attitude_valid = 1;
    m.imu_valid = 1;
    m.roll_deg = roll;
    m.pitch_deg = pitch;
    m.yaw_deg = yaw;
    m.battery_cells = 1;
    m.battery_valid = 1;
    m.battery_volts = battery_v;
    m.mission_fc_flags = (mission_ok ? DRONE_MISSION_FLAG_ACCEL_VALID : 0) |
                         (crashflip ? DRONE_MISSION_FLAG_CRASHFLIP_ACTIVE : 0) |
                         (interlock ? DRONE_MISSION_FLAG_INTERLOCK_OK : 0) |
                         (armed ? DRONE_MISSION_FLAG_ARMED : 0);
    float g_b[3];
    flight_gravity(roll, pitch, g_b);
    m.mission_accel_g[0] = -g_b[0];
    m.mission_accel_g[1] = -g_b[1];
    m.mission_accel_g[2] = -g_b[2];
    m.mission_impact_peak_g = impact_g;
    m.mission_forward_decel_peak_g = fwd_decel_g;
    return m;
}

static Mtf02Sample make_mtf(uint64_t t, int dist_mm, int flow_q)
{
    Mtf02Sample s;
    memset(&s, 0, sizeof(s));
    s.distance_mm = dist_mm;
    s.range_quality = dist_mm > 0 ? 1 : 0;
    s.range_valid = dist_mm > 0 ? 1 : 0;
    s.range_received_ms = t;
    s.flow_quality = (uint8_t)flow_q;
    s.flow_delta_ms = 20;
    s.flow_delta_us = 20000;
    s.valid = flow_q > 0;
    s.received_ms = t;
    s.received_us = t * 1000ULL;
    return s;
}

static void test_mandatory_0x2f31_gate(void)
{
    MissionController mc;
    MissionConfig cfg;
    mission_config_default(&cfg);
    mission_reset(&mc, &cfg);
    MissionOutput out;
    MissionVisionInput vis = {0};

    /* P0-4: Without 0x2F31 mission telemetry, mission MUST refuse to arm/fly */
    MspClient m = make_msp(1000, 0, 0, 0, 3.8f, 1, 1, 0, 0, 0.0f, 0.0f, 0);
    Mtf02Sample s = make_mtf(1000, 35, 120);
    assert(mission_step(&mc, 1000, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_IDLE && !out.rc_valid);
}

static void test_takeoff_early_intercept_vibration_and_impact(void)
{
    MissionController mc;
    MissionConfig cfg;
    mission_config_default(&cfg);
    mission_reset(&mc, &cfg);
    MissionOutput out;
    MissionVisionInput vis = {0};

    MspClient m = make_msp(1000, 0, 0, 0, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    Mtf02Sample s = make_mtf(1000, 35, 120);
    assert(mission_step(&mc, 1000, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_TAKEOFF && out.rc_valid);

    /* Climb to 0.55 m (below 1 m) and spot target -> immediate APPROACH! */
    vis.present = 1; vis.stable = 1; vis.new_frame = 1;
    vis.uv[0] = 0.05f; vis.uv[1] = 0.1f; vis.range_m = 2.0f;
    m = make_msp(1400, 0, 0, 0, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1400, 550, 120);
    assert(mission_step(&mc, 1400, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_APPROACH);

    /* P0-3: Strong 1.8 g vertical prop vibration at range=0.80 m must NOT false-trigger impact */
    vis.range_m = 0.80f;
    m = make_msp(1600, 0, 8.0f, 0, 3.8f, 1, 1, 0, 1, 1.8f, 0.3f, 1);
    s = make_mtf(1600, 950, 120);
    assert(mission_step(&mc, 1600, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_APPROACH && mc.impact_count == 0);

    /* Close to 0.36 m then lose target -> TERMINAL_RAM */
    vis.range_m = 0.36f;
    m = make_msp(1700, 0, 8.0f, 0, 3.8f, 1, 1, 0, 1, 0.4f, 0.1f, 1);
    s = make_mtf(1700, 950, 120);
    assert(mission_step(&mc, 1700, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);

    vis.present = 0; vis.stable = 0;
    m = make_msp(1720, 0, 8.0f, 0, 3.8f, 1, 1, 0, 1, 0.4f, 0.1f, 1);
    s = make_mtf(1720, 960, 120);
    assert(mission_step(&mc, 1720, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_TERMINAL_RAM);

    /* Directional forward-X deceleration spike 3.2 g -> IMPACT_RECOVER */
    m = make_msp(1880, 18.0f, -25.0f, 0, 3.8f, 1, 1, 0, 1, 3.5f, 3.2f, 1);
    s = make_mtf(1880, 940, 120);
    assert(mission_step(&mc, 1880, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_IMPACT_RECOVER);
    assert(mc.impact_count == 1 && mc.last_impact_succeeded == 1);
}

static void test_auto_turtle_ahrs_settle_camera_fault_and_tof_dropout_land(void)
{
    MissionController mc;
    MissionConfig cfg;
    mission_config_default(&cfg);
    mission_reset(&mc, &cfg);
    MissionOutput out;
    MissionVisionInput vis = {0};

    /* Start inverted (roll=175 deg) -> must wait >=850 ms AHRS settle before TURTLE_PREP */
    MspClient m = make_msp(1000, 175.0f, 0.0f, 0.0f, 3.75f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    Mtf02Sample s = make_mtf(1000, 40, 0);
    assert(mission_step(&mc, 1000, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_GROUND_RECOVER && out.fc_mode == DRONE_FC_MODE_HOLD_DISARM);

    /* At 500 ms still settling for Mahony AHRS */
    for (uint64_t t = 1020; t <= 1500; t += 20) {
        m = make_msp(t, 176.0f, 0.0f, 0.0f, 3.75f, 0, 1, 0, 1, 0.0f, 0.0f, 1);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(out.state == MISSION_GROUND_RECOVER);

    /* By 900 ms enters TURTLE_PREP */
    for (uint64_t t = 1520; t <= 1900; t += 20) {
        m = make_msp(t, 176.0f, 0.0f, 0.0f, 3.75f, 0, 1, 0, 1, 0.0f, 0.0f, 1);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(out.state == MISSION_TURTLE_PREP && out.fc_mode == DRONE_FC_MODE_CRASHFLIP);

    /* FC confirms crashflip armed -> TURTLE_FLIP -> early inertial cutoff at cos_tilt >= 0.12 (roll=80 deg) */
    m = make_msp(1960, 176.0f, 0.0f, 0.0f, 3.75f, 1, 1, 1, 1, 0.0f, 0.0f, 1);
    assert(mission_step(&mc, 1960, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_TURTLE_FLIP);

    m = make_msp(2060, 80.0f, 0.0f, 0.0f, 3.75f, 1, 1, 1, 1, 0.0f, 0.0f, 1);
    assert(mission_step(&mc, 2060, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_TURTLE_SETTLE && out.fc_mode == DRONE_FC_MODE_HOLD_DISARM);

    /* Full 850 ms AHRS settle upright -> TAKEOFF */
    for (uint64_t t = 2080; t <= 2960; t += 20) {
        m = make_msp(t, 3.0f, 1.0f, 0.0f, 3.75f, 0, 1, 0, 1, 0.0f, 0.0f, 1);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(out.state == MISSION_TAKEOFF && out.fc_mode == DRONE_FC_MODE_NORMAL);

    /* Climb airborne, then inject P0-6 camera fault -> MUST enter landing! */
    m = make_msp(3100, 0, 0, 0, 3.75f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(3100, 900, 120);
    assert(mission_step(&mc, 3100, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    vis.camera_fault = 1;
    m = make_msp(3120, 0, 0, 0, 3.75f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    assert(mission_step(&mc, 3120, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_LOW_BATTERY_LAND);

    /* P0-7: Drop ToF completely (distance=0, quality=0) during landing -> open-loop MUST finish landing! */
    for (uint64_t t = 3140; t <= 7500; t += 20) {
        m = make_msp(t, 0, 0, 0, 3.75f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 0, 0);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
        if (out.state == MISSION_LANDED_DONE) break;
    }
    assert(out.state == MISSION_LANDED_DONE && out.fc_mode == DRONE_FC_MODE_HOLD_DISARM);
}

static void test_online_drag_and_terminal_fade(void)
{
    MissionController mc;
    MissionConfig cfg;
    mission_config_default(&cfg);
    mission_reset(&mc, &cfg);
    assert(fabsf(mc.drag_c1_est - 0.80f) < 1e-5f);
    MissionOutput out;
    MissionVisionInput vis = {0};

    /* Enter airborne approach directly */
    vis.present = 1; vis.stable = 1; vis.new_frame = 1;
    vis.uv[0] = 0.0f; vis.uv[1] = 0.0f; vis.range_m = 2.5f;
    MspClient m = make_msp(1000, 0.0f, 4.0f, 0.0f, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    Mtf02Sample s = make_mtf(1000, 1000, 120);
    /* Under low drag c1=0.45 at steady 1.5 m/s, pitch = atan(0.45*1.5/9.81) = 3.936 deg. */
    float steady_pitch_deg = atanf(0.45f * 1.5f / 9.81f) * 57.2957795f;
    s.flow_rate_x_rad_s = 1.5f; /* alignment=8: body_fwd = -(-flow_x) * 1.0 = +1.5 m/s */
    for (uint64_t t = 1000; t <= 2600; t += 20) {
        m = make_msp(t, 0.0f, steady_pitch_deg, 0.0f, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 1000, 120);
        s.flow_rate_x_rad_s = 1.5f;
        vis.range_m = 2.0f;
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
        assert(out.state == MISSION_APPROACH);
    }
    assert(mc.drag_c1_est < 0.58f && mc.drag_c1_est > 0.35f);

    /* Terminal fade: same small bearing offset produces softer yaw command at 0.40 m than 1.20 m. */
    vis.uv[0] = 0.25f; vis.range_m = 1.20f;
    MissionOutput out_far, out_near;
    m = make_msp(2620, 0.0f, steady_pitch_deg, 0.0f, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(2620, 1000, 120); s.flow_rate_x_rad_s = 1.5f;
    assert(mission_step(&mc, 2620, &m, &s, 8, 0.0f, &vis, NULL, 0, &out_far) == 0);
    vis.range_m = 0.40f;
    m = make_msp(2640, 0.0f, steady_pitch_deg, 0.0f, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(2640, 1000, 120); s.flow_rate_x_rad_s = 1.5f;
    assert(mission_step(&mc, 2640, &m, &s, 8, 0.0f, &vis, NULL, 0, &out_near) == 0);
    assert(fabsf(out_near.action[3]) < fabsf(out_far.action[3]) * 0.65f);
}

static void test_audit_p0_regressions(void)
{
    MissionController mc;
    MissionConfig cfg;
    MissionOutput out;
    MissionVisionInput vis = {0};
    mission_config_default(&cfg);

    /* 1. Takeoff ToF dropout must abort to FAULT_DISARM (never climb blind 2.8s into ceiling) */
    mission_reset(&mc, &cfg);
    MspClient m = make_msp(1000, 0, 0, 0, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    Mtf02Sample s = make_mtf(1000, 35, 120);
    assert(mission_step(&mc, 1000, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_TAKEOFF);
    for (uint64_t t = 1020; t <= 2200; t += 20) {
        m = make_msp(t, 0, 0, 0, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 0, 0); /* ToF quality=0 blind-zone / dead laser */
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
        if (out.state == MISSION_FAULT_DISARM) break;
    }
    assert(out.state == MISSION_FAULT_DISARM && out.fc_mode == DRONE_FC_MODE_HOLD_DISARM);

    /* 2. Retreat lateral sign: approach_yaw=0 (North), yaw=+30 deg (N30E) ->
     *    retreat South requires moving RIGHT (v_left_des < 0 -> positive roll). */
    mission_reset(&mc, &cfg);
    mc.state = MISSION_RETREAT;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.approach_yaw_deg = 0.0f;
    mc.retreat_target_dist_m = 1.35f;
    mc.retreat_height_m = 1.0f;
    mc.height_m = 1.0f;
    m = make_msp(1020, 0, 0, 30.0f, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1020, 1000, 160); /* zero velocity -> a_left must be negative -> roll > 0 */
    assert(mission_step(&mc, 1020, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_RETREAT && out.action[1] > 0.02f);

    /* 3. Dark-floor visual velocity under pure yaw rate w_z=+0.8 rad/s at range=2.5 m:
     *    target sweeps right at dr_y/dt = -w_z*r_x = -2.0 m/s; Coriolis subtraction
     *    must keep vis_vel_left near 0 instead of +2.0 m/s. */
    mission_reset(&mc, &cfg);
    mc.state = MISSION_APPROACH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.height_m = 1.0f;
    vis.present = 1; vis.stable = 1; vis.new_frame = 1;
    vis.uv[0] = 0.0f; vis.uv[1] = 0.0f; vis.range_m = 2.5f;
    m = make_msp(1020, 0, 0, 0, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    m.rates_rad_s[2] = 0.8f;
    s = make_mtf(1020, 1000, 20); /* dark floor: flow_quality < 90 */
    assert(mission_step(&mc, 1020, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    /* After 20 ms at w_z=+0.8 rad/s, fixed target rotated -0.016 rad -> uv_x = +tan(0.016)/0.854 */
    vis.uv[0] = tanf(0.016f) / 0.8540813798f;
    m = make_msp(1040, 0, 0, -0.92f, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    m.rates_rad_s[2] = 0.8f;
    s = make_mtf(1040, 1000, 20);
    assert(mission_step(&mc, 1040, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(fabsf(mc.vis_vel_left_m_s) < 0.15f);
    assert(fabsf(mc.lateral_trim_m_s2) < 1e-5f); /* gated while |w_z| >= 0.45 */

    /* 4. Side-leaning turtle (roll=75 deg, cos_tilt=0.258) must NOT 0-ms cut off! */
    mission_reset(&mc, &cfg);
    vis.present = 0; vis.stable = 0; vis.new_frame = 0;
    mc.state = MISSION_TURTLE_PREP;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.turtle_attempts = 1;
    mc.turtle_direction = -1;
    m = make_msp(1020, 75.0f, 0, 0, 3.8f, 1, 1, 1, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1020, 40, 0);
    assert(mission_step(&mc, 1020, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_TURTLE_FLIP);
    m = make_msp(1040, 74.0f, 0, 0, 3.8f, 1, 1, 1, 1, 0.0f, 0.0f, 1);
    assert(mission_step(&mc, 1040, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_TURTLE_FLIP && out.use_raw_sticks && out.raw_semantic_rc[0] != 1500);
    /* 5. MISSION_SEARCH body-frame trim + low-quality flow (q=68 -> hysteresis 56):
     *    Under a persistent +0.35 m/s^2 (~2 deg) body-right roll bias while
     *    sweeping yaw continuously, search_trim_left must learn ~+0.35 m/s^2
     *    and hold_pos drift must stay bounded without dropping flow at q=56. */
    mission_reset(&mc, &cfg);
    mc.state = MISSION_SEARCH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.height_m = 0.84f;
    mc.search_altitude_m = 0.84f;
    float sx_n = 0.0f, sx_e = 0.0f, sv_n = 0.0f, sv_e = 0.0f, syaw = 0.0f;
    for (uint64_t t = 1020; t <= 8000; t += 20) {
        int q = (t < 2000) ? 70 : ((t % 400) < 100 ? 56 : 72);
        float cy = cosf(syaw * 0.01745329252f), sy = sinf(syaw * 0.01745329252f);
        float vf = cy * sv_n + sy * sv_e;
        float vl = sy * sv_n - cy * sv_e;
        m = make_msp(t, 0, 0, syaw, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 840, q);
        s.flow_rate_x_rad_s = vf / 0.84f;
        s.flow_rate_y_rad_s = -vl / 0.84f;
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
        assert(out.state == MISSION_SEARCH && mc.flow_valid == 1);
        /* Approximate plant: yaw follows search rate, body receives +0.35 m/s^2 right bias (-left) */
        syaw = fmodf(syaw + 48.0f * 0.02f, 360.0f);
        /* Out rates drive pitch/roll roughly proportional to target tilt */
        float a_fwd = 0.0f, a_left = mc.search_trim_left_m_s2 - 0.35f;
        float an = cy * a_fwd + sy * a_left - 1.2f * sx_n - 2.4f * sv_n;
        float ae = sy * a_fwd - cy * a_left - 1.2f * sx_e - 2.4f * sv_e;
        sv_n += an * 0.02f; sv_e += ae * 0.02f;
        sx_n += sv_n * 0.02f; sx_e += sv_e * 0.02f;
    }
    assert(mc.search_trim_left_m_s2 > 0.15f && hypotf(sx_n, sx_e) < 0.25f);

    /* 6. Pitch-dominant crash (pitch=+80 deg nose-down, roll=5 deg) must pulse PITCH (<1500) */
    mission_reset(&mc, &cfg);
    vis.present = 0; vis.stable = 0; vis.new_frame = 0;
    m = make_msp(1000, 5.0f, 80.0f, 0.0f, 3.8f, 0, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1000, 300, 0);
    for (uint64_t t = 1000; t <= 1920; t += 20) {
        m = make_msp(t, 5.0f, 80.0f, 0.0f, 3.8f, 0, 1, 0, 1, 0.0f, 0.0f, 1);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(out.state == MISSION_TURTLE_PREP && mc.turtle_use_pitch == 1);
    m = make_msp(1960, 5.0f, 80.0f, 0.0f, 3.8f, 1, 1, 1, 1, 0.0f, 0.0f, 1);
    assert(mission_step(&mc, 1960, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    m = make_msp(1980, 5.0f, 79.0f, 0.0f, 3.8f, 1, 1, 1, 1, 0.0f, 0.0f, 1);
    assert(mission_step(&mc, 1980, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_TURTLE_FLIP && out.raw_semantic_rc[0] == 1500 && out.raw_semantic_rc[1] < 1500);

    /* 7. Post-impact base-ledge ToF drop (1080 mm -> 340 mm) must NOT rebase ground_m or spike climb */
    mission_reset(&mc, &cfg);
    mc.state = MISSION_IMPACT_RECOVER;
    mc.state_entered_ms = 2000;
    mc.last_step_ms = 1980;
    m = make_msp(1980, 0.0f, 0.0f, 0.0f, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    assert(!vertical_estimator_update(&mc.vertical, &m, 1980, 1.08f, 1980, 1));
    mc.vertical_initialized = 1;
    mc.height_m = 1.08f;
    for (uint64_t t = 2000; t <= 2300; t += 20) {
        m = make_msp(t, 2.0f, 3.0f, 0.0f, 3.5f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 340, 150);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(fabsf(mc.vertical.ground_m) < 0.01f && fabsf(mc.height_m - 1.08f) < 0.05f);

    /* 8. Low-battery tilt envelope (3.30 V): vertical climb thrust headroom preserved;
     *    mid-flight CrashFlip recovery must clear old target/corridor and engage floor search! */
    mission_reset(&mc, &cfg);
    mc.est.pad_launched = 1;
    mc.impact_count = 1;
    mc.est.target_init = 1;
    mc.est.base_anchored = 1;
    mc.state = MISSION_GROUND_RECOVER;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    for (uint64_t t = 1020; t <= 1940; t += 20) {
        m = make_msp(t, 178.0f, 0.0f, 95.0f, 3.8f, 0, 1, 0, 1, 0.0f, 0.0f, 1);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(out.state == MISSION_TURTLE_PREP);
    m = make_msp(1960, 178.0f, 0.0f, 95.0f, 3.8f, 1, 1, 1, 1, 0.0f, 0.0f, 1);
    assert(mission_step(&mc, 1960, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    m = make_msp(2020, 40.0f, 0.0f, 95.0f, 3.8f, 1, 1, 1, 1, 0.0f, 0.0f, 1);
    assert(mission_step(&mc, 2020, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_TURTLE_SETTLE);
    for (uint64_t t = 2040; t <= 2940; t += 20) {
        m = make_msp(t, 1.0f, 1.0f, 95.0f, 3.8f, 0, 1, 0, 1, 0.0f, 0.0f, 1);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(out.state == MISSION_TAKEOFF && mc.midflight_relaunch == 1 &&
           mc.est.base_anchored == 0 && mc.est.pad_launched == 0);

    /* 9. Ground-robot armor elevation gate: airborne at Z=0.90m, an unanchored
     *    detection aiming down onto floor Z~0.25m (v=-1.0) at 3.5m must be rejected,
     *    while the elevated Z=1.06m Base (v=-0.2) at 3.5m locks immediately. */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 0.90f);
    mc.est.pad_launched = 1;
    mc.state = MISSION_SEARCH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.height_m = 0.90f;
    vis.present = 1; vis.stable = 1; vis.new_frame = 1; vis.lamp_pair = 1;
    vis.range_m = 3.5f;
    vis.uv[0] = 0.0f; vis.uv[1] = -1.0f; /* -> ray_Z ~ sin(+14 - 25.6) < -0.20 -> z_meas_raw < 0.25 m */
    for (uint64_t t = 1020; t <= 1120; t += 20) {
        m = make_msp(t, 0.0f, 0.0f, 0.0f, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 900, 150);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(mc.est.target_init == 0 && out.state == MISSION_SEARCH);

    vis.uv[1] = -0.20f; /* +14 + 4.8 -> Base Z ~ 1.06+ m -> accepted! */
    m = make_msp(1140, 0.0f, 0.0f, 0.0f, 3.8f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1140, 900, 150);
    assert(mission_step(&mc, 1140, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(mc.est.target_init == 1 && mc.est.target_locked == 1 && out.state == MISSION_APPROACH);
}

static void test_real_flight_20261207_regressions(void)
{
    MissionController mc;
    MissionConfig cfg;
    MissionOutput out;
    MissionVisionInput vis = {0};
    mission_config_default(&cfg);

    /* 1. Floor crash (h=0.05 m, 17.7 g) during APPROACH must NEVER register as Base hit */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 0.05f);
    mc.state = MISSION_APPROACH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.est.target_init = 1;
    mc.est.target_locked = 1;
    mc.est.target_pos_m[0] = 0.8f;
    mc.est.target_pos_m[2] = 1.05f;
    MspClient m = make_msp(1200, -2.5f, 1.6f, 0.0f, 3.33f, 1, 1, 0, 1, 17.74f, 10.99f, 1);
    Mtf02Sample s = make_mtf(1200, 50, 80);
    assert(mission_step(&mc, 1200, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(mc.impact_count == 0 && mc.est.base_anchored == 0);

    /* 2. Mid-air roll oscillation at z=1.15 m (fwd_g=0, imp_g=3.4 g, gx=-4.7 rad/s) must NOT trigger impact */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 1.04f);
    mc.state = MISSION_APPROACH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.est.target_init = 1;
    mc.est.target_locked = 1;
    mc.est.target_pos_m[0] = 1.15f;
    mc.est.target_pos_m[2] = 1.05f;
    vis.present = 1; vis.stable = 1; vis.new_frame = 1; vis.lamp_pair = 1;
    vis.range_m = 1.15f; vis.uv[0] = -0.05f; vis.uv[1] = 0.35f;
    m = make_msp(1200, -3.2f, 28.0f, 0.0f, 3.14f, 1, 1, 0, 1, 3.36f, 0.0f, 1);
    m.rates_rad_s[0] = -4.67f;
    s = make_mtf(1200, 1180, 67);
    assert(mission_step(&mc, 1200, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_APPROACH && mc.impact_count == 0);

    /* 3. Sustained real descent to ground (<0.16 m) during TERMINAL_RAM must override base-occlusion gate */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 0.75f);
    mc.state = MISSION_TERMINAL_RAM;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.ram_entry_dist_m = 0.90f;
    mc.est.target_init = 1;
    mc.est.base_anchored = 1;
    mc.est.target_pos_m[0] = 0.50f;
    mc.est.target_pos_m[2] = 1.05f;
    mc.thrust_n = 2.10f;
    vis.present = 0; vis.stable = 0; vis.new_frame = 0;
    for (uint64_t t = 1020; t <= 1400; t += 20) {
        int mm = (t < 1160) ? (int)(650 - (t - 1000) * 3) : 60;
        m = make_msp(t, 0.0f, 12.0f, 0.0f, 3.16f, 1, 1, 0, 1, 0.2f, 0.0f, 1);
        s = make_mtf(t, mm, 65);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(mc.height_m < 0.16f);

    /* 4. MISSION_ROUTE_FLOOR_SEARCH must never enter pad step-off or corridor sprint even after a cliff */
    mission_reset(&mc, &cfg);
    mc.cfg.route_mode = MISSION_ROUTE_FLOOR_SEARCH;
    strike_estimator_start_session(&mc.est, 0.0f, 0.28f);
    mc.state = MISSION_TAKEOFF;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.launched_via_takeoff = 1;
    m = make_msp(1020, 0.0f, 0.0f, 0.0f, 3.6f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1020, 280, 110);
    assert(mission_step(&mc, 1020, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_TAKEOFF && fabsf(out.action[2]) < 0.05f); /* no blind forward lunge */
    s = make_mtf(1040, 1500, 110); /* +1.22 m cliff */
    mc.state = MISSION_SEARCH;
    mc.state_entered_ms = 1040;
    assert(mission_step(&mc, 1040, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_SEARCH && strcmp(out.reason, "transit_corridor_sprint") != 0 &&
           strcmp(out.reason, "transit_pad_probe") != 0);

    /* 5. Premature close_commit_ram must NOT fire on 100 ms blink at 0.94 m with low closing speed (0.24 m/s) */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 0.90f);
    mc.state = MISSION_APPROACH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.seen_in_approach = 1;
    mc.est.target_init = 1;
    mc.est.target_locked = 1;
    mc.est.target_pos_m[0] = 0.94f;
    mc.est.target_pos_m[2] = 1.05f;
    mc.est.last_vis_ms = 1000;
    mc.est.last_vis_range_m = 0.94f;
    mc.est.vel_fwd_m_s = 0.24f;
    mc.est.vel_x_m_s = 0.24f;
    vis.present = 0; vis.stable = 0; vis.new_frame = 1;
    m = make_msp(1105, 0.0f, 2.0f, 0.0f, 3.20f, 1, 1, 0, 1, 0.2f, 0.0f, 1);
    s = make_mtf(1105, 900, 70);
    assert(mission_step(&mc, 1105, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_APPROACH);

    /* 6. 8 Hz roll-rate optical-flow residual must be damped by LPF + rotational deweighting */
    StrikeEstimator est;
    strike_estimator_reset(&est);
    strike_estimator_start_session(&est, 0.0f, 1.0f);
    float max_vl = 0.0f;
    for (uint64_t t = 1020; t <= 2000; t += 20) {
        float phase = 2.0f * 3.14159265f * 8.0f * (t - 1000) * 0.001f;
        float gx = 4.0f * sinf(phase);
        m = make_msp(t, 3.0f * sinf(phase - 1.57f), 0.0f, 0.0f, 3.3f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        m.rates_rad_s[0] = gx;
        s = make_mtf(t, 1000, 70);
        /* 20% scale overestimate on pure roll rotation: flow_y = -1.2 * gx */
        s.flow_rate_y_rad_s = -1.20f * gx;
        strike_estimator_step(&est, t, 0.02f, &m, &s, 8, 0.0f, 0, 0, 0, 1, vis.uv, 30.0f);
        if (fabsf(est.vel_left_m_s) > max_vl) max_vl = fabsf(est.vel_left_m_s);
    }
    assert(max_vl < 0.35f);

    /* 7. search_yaw_360 must NOT snap yaw backwards on single-frame lp=2 clutter with stale attack_yaw */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 1.0f);
    mc.state = MISSION_SEARCH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.yaw_target_deg = 120.0f;
    mc.est.attack_yaw_cw_deg = 10.0f; /* stale from earlier approach */
    mc.est.lock_score = 0.0f;
    vis.present = 1; vis.stable = 0; vis.new_frame = 1; vis.lamp_pair = 2;
    vis.range_m = 4.0f; vis.uv[0] = 0.50f; vis.uv[1] = -0.60f;
    m = make_msp(1020, 0.0f, 0.0f, 118.0f, 3.7f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1020, 1000, 120);
    assert(mission_step(&mc, 1020, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_SEARCH && strcmp(out.reason, "search_yaw_360") == 0);
    assert(out.action[3] < 0.0f); /* keeps turning CW (negative body-Z), never snaps CCW to 10 deg */

    /* 8. anchored_standoff_reacquire must drop base_anchored and switch to 360 search after 2.0 s blind */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 1.05f);
    mc.state = MISSION_SEARCH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.est.target_init = 1;
    mc.est.base_anchored = 1;
    mc.est.target_pos_m[0] = 1.0f;
    mc.est.target_pos_m[2] = 1.05f;
    vis.present = 0; vis.stable = 0; vis.new_frame = 0;
    m = make_msp(3100, 0.0f, 0.0f, 15.0f, 3.7f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(3100, 1050, 120);
    assert(mission_step(&mc, 3100, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(mc.est.base_anchored == 0 && strcmp(out.reason, "search_yaw_360") == 0);

    /* 9. Fast pass over RMUC Base pyramid (tof=0.15 m for 260 ms at vf=1.8 m/s) must NOT snap h_est down */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 1.08f);
    mc.state = MISSION_TERMINAL_RAM;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.ram_entry_dist_m = 0.70f;
    mc.est.target_init = 1;
    mc.est.base_anchored = 1;
    mc.est.target_pos_m[0] = 0.50f;
    mc.est.target_pos_m[2] = 1.05f;
    mc.est.vel_fwd_m_s = 1.80f;
    mc.est.vel_x_m_s = 1.80f;
    mc.thrust_n = FLIGHT_MASS_KG * 9.81f;
    vis.present = 0; vis.stable = 0; vis.new_frame = 0;
    for (uint64_t t = 1020; t <= 1280; t += 20) {
        m = make_msp(t, 0.0f, 10.0f, 0.0f, 3.7f, 1, 1, 0, 1, 0.1f, 0.0f, 1);
        s = make_mtf(t, 150, 90);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(mc.height_m > 0.85f);

    /* 10. IMPACT_RECOVER must immediately pitch nose-up (action[2] < -0.15) to prevent Base-roof vaulting */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 1.10f);
    mc.state = MISSION_IMPACT_RECOVER;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.est.target_init = 1;
    mc.est.base_anchored = 1;
    mc.est.target_pos_m[0] = 0.12f;
    mc.est.target_pos_m[2] = 1.05f;
    vis.present = 0; vis.stable = 0; vis.new_frame = 0;
    m = make_msp(1020, 0.0f, 12.0f, 0.0f, 3.4f, 1, 1, 0, 1, 0.2f, 0.0f, 1);
    s = make_mtf(1020, 220, 80);
    assert(mission_step(&mc, 1020, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_IMPACT_RECOVER && out.action[2] < -0.20f);

    /* 11. MISSION_MISS_BRAKE over Base roof (tof=0.25 m) must NOT snap h_est down */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 1.10f);
    mc.state = MISSION_MISS_BRAKE;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.est.target_init = 1;
    mc.est.base_anchored = 1;
    mc.est.target_pos_m[0] = 0.20f;
    mc.est.target_pos_m[2] = 1.05f;
    mc.thrust_n = FLIGHT_MASS_KG * 9.81f;
    for (uint64_t t = 1020; t <= 1200; t += 20) {
        m = make_msp(t, 0.0f, -5.0f, 0.0f, 3.3f, 1, 1, 0, 1, 0.1f, 0.0f, 1);
        s = make_mtf(t, 250, 80);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(mc.height_m > 0.85f);

    /* 12. 3D Euler kinematic decoupling during yaw-360 spin: with roll=-8 deg, pitch=0,
     *     wz=-2.0 rad/s (CW), pitch rate command must include positive feedforward
     *     (+sin(r)*wz > 0) to cancel nose-up gyroscopic precession! */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 0.90f);
    mc.state = MISSION_SEARCH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1500;
    mc.search_altitude_m = 0.90f;
    vis.present = 0; vis.stable = 0; vis.new_frame = 0;
    m = make_msp(1520, -8.0f, 0.0f, 10.0f, 3.6f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    m.rates_rad_s[2] = -2.0f;
    s = make_mtf(1520, 900, 90);
    assert(mission_step(&mc, 1520, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_SEARCH && out.action[2] > 0.02f);

    /* 13. Climb-before-charge & FOV-safe pitch cap: while 0.65 m below target (z=0.40 m,
     *     target z=1.05 m, r=3.5 m), MISSION_APPROACH must cap nose-down pitch <= 16 deg
     *     instead of pitching +29 deg and blinding the 14-deg camera! */
    mission_reset(&mc, &cfg);
    strike_estimator_start_session(&mc.est, 0.0f, 0.40f);
    mc.state = MISSION_APPROACH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.est.target_init = 1;
    mc.est.target_locked = 1;
    mc.est.target_pos_m[0] = 3.50f;
    mc.est.target_pos_m[1] = 0.0f;
    mc.est.target_pos_m[2] = 1.05f;
    vis.present = 1; vis.stable = 1; vis.new_frame = 1; vis.lamp_pair = 1;
    vis.uv[0] = 0.0f; vis.uv[1] = -0.10f; vis.range_m = 3.50f;
    /* At pitch=+16 deg already, controller must NOT push further nose-down (action[2] <= 0.05) */
    m = make_msp(1020, 0.0f, 16.0f, 0.0f, 3.5f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1020, 400, 90);
    assert(mission_step(&mc, 1020, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(out.state == MISSION_APPROACH && out.action[2] <= 0.05f);

    /* 14. Floor-mode visual elevation gate bypass: in MISSION_ROUTE_FLOOR_SEARCH, a valid
     *     target whose estimated z_meas_raw dips below 0.54 m (e.g. pitched-down approach at
     *     d=3.5 m, v=-0.30) must still update last_vis_ms and never trigger approach_lost_reacquire. */
    MissionConfig fcfg = cfg;
    fcfg.route_mode = MISSION_ROUTE_FLOOR_SEARCH;
    mission_reset(&mc, &fcfg);
    strike_estimator_start_session(&mc.est, 0.0f, 0.80f);
    mc.state = MISSION_APPROACH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.est.target_init = 1;
    mc.est.target_locked = 1;
    mc.est.target_pos_m[0] = 3.50f;
    mc.est.target_pos_m[2] = 0.60f;
    mc.est.last_vis_ms = 1000;
    vis.present = 1; vis.stable = 1; vis.new_frame = 1; vis.lamp_pair = 1;
    vis.uv[0] = -0.02f; vis.uv[1] = -0.30f; vis.range_m = 3.50f;
    for (uint64_t t = 1020; t <= 2000; t += 20) {
        m = make_msp(t, 0.0f, 14.0f, 0.0f, 3.2f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 820, 90);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(out.state == MISSION_APPROACH && mc.est.last_vis_ms == 2000);

    /* 15a. Obstacle flyover isolation: flying over a 0.62 m obstacle (tof 950->330->950 mm)
     *      during approach must keep arena_z_m continuous and return terrain_offset_m to ~0. */
    mission_reset(&mc, &fcfg);
    strike_estimator_start_session(&mc.est, 0.0f, 0.95f);
    mc.state = MISSION_APPROACH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.est.target_init = 1;
    mc.est.target_locked = 1;
    mc.est.target_pos_m[0] = 2.00f;
    mc.est.target_pos_m[2] = 0.90f;
    mc.est.last_vis_ms = 1000;
    mc.thrust_n = FLIGHT_MASS_KG * 9.81f;
    for (uint64_t t = 1020; t <= 1120; t += 20) {
        m = make_msp(t, 0.0f, 6.0f, 0.0f, 3.2f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 950, 90);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    for (uint64_t t = 1140; t <= 1220; t += 20) {
        m = make_msp(t, 0.0f, 6.0f, 0.0f, 3.2f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 330, 90);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(mc.height_m > 0.75f && mc.height_m < 1.15f && mc.est.terrain_offset_m > 0.45f);
    for (uint64_t t = 1240; t <= 1320; t += 20) {
        m = make_msp(t, 0.0f, 6.0f, 0.0f, 3.2f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 950, 90);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    assert(mc.height_m > 0.75f && mc.height_m < 1.15f && mc.est.terrain_offset_m < 0.05f);

    /* 15b. Raised takeoff step-off: drifting off a 0.44 m bench (tof 260->700 mm with offset=0)
     *      must re-anchor arena_z_m to the real floor (~0.70 m) instead of trapping -0.44 m! */
    mission_reset(&mc, &fcfg);
    strike_estimator_start_session(&mc.est, 0.0f, 0.26f);
    mc.state = MISSION_TAKEOFF;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.thrust_n = FLIGHT_MASS_KG * 9.81f;
    for (uint64_t t = 1020; t <= 1080; t += 20) {
        m = make_msp(t, 0.0f, 0.0f, 0.0f, 3.5f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
        s = make_mtf(t, 260, 90);
        assert(mission_step(&mc, t, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    }
    m = make_msp(1100, 0.0f, 0.0f, 0.0f, 3.5f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1100, 700, 90);
    assert(mission_step(&mc, 1100, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(mc.height_m > 0.62f && mc.est.terrain_offset_m == 0.0f);

    /* 16. Turtle flip pulse must exceed the ~140 ms DShot reversal dead-time and drive >=70% stick */
    assert(cfg.turtle_pulse_ms >= 600 && cfg.turtle_stick_deflection >= 0.70f);

    /* 17. Distance-weighted aim altitude: at far range (3.8 m), noisy low vis_z (0.65 m)
     *     must NOT pull height_target_m down; at close/terminal range (0.48 m), converged
     *     target_pos_m[2] (0.86 m) must be retained without snapping back to cfg_z (1.05 m). */
    mission_reset(&mc, &fcfg);
    strike_estimator_start_session(&mc.est, 0.0f, 1.00f);
    mc.state = MISSION_APPROACH;
    mc.state_entered_ms = 1000;
    mc.last_step_ms = 1000;
    mc.est.target_init = 1;
    mc.est.target_locked = 1;
    mc.est.lock_score = 4.0f;
    mc.est.last_vis_ms = 1000;
    mc.est.target_pos_m[0] = 3.80f;
    mc.est.target_pos_m[2] = 0.65f;
    mc.est.last_vis_range_m = 3.80f;
    vis.present = 0; vis.stable = 0; vis.new_frame = 0;
    m = make_msp(1020, 0.0f, 18.0f, 0.0f, 3.3f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1020, 1000, 90);
    assert(mission_step(&mc, 1020, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(mc.height_target_m >= 0.98f);
    mc.est.target_pos_m[0] = 0.48f;
    mc.est.target_pos_m[2] = 0.86f;
    mc.est.last_vis_range_m = 0.48f;
    m = make_msp(1040, 0.0f, 6.0f, 0.0f, 3.3f, 1, 1, 0, 1, 0.0f, 0.0f, 1);
    s = make_mtf(1040, 860, 90);
    assert(mission_step(&mc, 1040, &m, &s, 8, 0.0f, &vis, NULL, 0, &out) == 0);
    assert(mc.height_target_m < 0.95f);
}

int main(void)
{
    test_mandatory_0x2f31_gate();
    test_takeoff_early_intercept_vibration_and_impact();
    test_auto_turtle_ahrs_settle_camera_fault_and_tof_dropout_land();
    test_online_drag_and_terminal_fade();
    test_audit_p0_regressions();
    test_real_flight_20261207_regressions();
    puts("Mission control hardened PASS: 0x2F31 gate, directional -X impact + vibration rejection, 850ms AHRS turtle, camera-fault & ToF-dropout landing, online drag, terminal fade, P0 audit & real-flight regressions");
    return 0;
}
