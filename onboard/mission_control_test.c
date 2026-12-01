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

int main(void)
{
    test_mandatory_0x2f31_gate();
    test_takeoff_early_intercept_vibration_and_impact();
    test_auto_turtle_ahrs_settle_camera_fault_and_tof_dropout_land();
    test_online_drag_and_terminal_fade();
    puts("Mission control hardened PASS: 0x2F31 gate, directional -X impact + vibration rejection, 850ms AHRS turtle, camera-fault & ToF-dropout landing, online drag & terminal fade");
    return 0;
}
