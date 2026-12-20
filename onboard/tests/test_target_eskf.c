#include "../target_eskf.h"
#include "../hardware_config.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static void build_synthetic_measurement(float p_rel_x, float p_rel_y, float p_rel_z,
                                        uint8_t kind, TargetMeasurement *m)
{
    memset(m, 0, sizeof(*m));
    const float hw = CAMERA_TARGET_WIDTH_M * 0.5f;
    const float hl = CAMERA_LAMP_LENGTH_M * 0.5f;
    /* Drone at level yaw=0, armor facing -X:
     * camera right (+x_c) = body -Y; camera down (+y_c) = sin*X - cos*Z; camera fwd (+z_c) = cos*X + sin*Z */
    float q[4][3];
    int n_pts = (kind == VISION_LAMP_PAIR) ? 4 : 2;
    if (kind == VISION_LAMP_PAIR) {
        /* [0]=L-top(+Y,+Z), [1]=L-bot(+Y,-Z), [2]=R-top(-Y,+Z), [3]=R-bot(-Y,-Z) */
        q[0][0] = 0; q[0][1] = +hw; q[0][2] = +hl;
        q[1][0] = 0; q[1][1] = +hw; q[1][2] = -hl;
        q[2][0] = 0; q[2][1] = -hw; q[2][2] = +hl;
        q[3][0] = 0; q[3][1] = -hw; q[3][2] = -hl;
    } else {
        q[0][0] = 0; q[0][1] = +hw; q[0][2] = 0;
        q[1][0] = 0; q[1][1] = -hw; q[1][2] = 0;
    }
    for (int k = 0; k < n_pts; ++k) {
        float bx = p_rel_x + q[k][0] - CAMERA_OFFSET_X_M;
        float by = p_rel_y + q[k][1];
        float bz = p_rel_z + q[k][2] - CAMERA_OFFSET_Z_M;
        float xc = -by;
        float yc = CAMERA_TILT_SIN * bx - CAMERA_TILT_COS * bz;
        float zc = CAMERA_TILT_COS * bx + CAMERA_TILT_SIN * bz;
        assert(zc > 0.1f);
        m->pts_norm[k][0] = xc / zc;
        m->pts_norm[k][1] = yc / zc;
    }
    {
        float bx = p_rel_x - CAMERA_OFFSET_X_M;
        float by = p_rel_y;
        float bz = p_rel_z - CAMERA_OFFSET_Z_M;
        float xc = -by;
        float yc = CAMERA_TILT_SIN * bx - CAMERA_TILT_COS * bz;
        float zc = CAMERA_TILT_COS * bx + CAMERA_TILT_SIN * bz;
        m->center_norm[0] = xc / zc;
        m->center_norm[1] = yc / zc;
    }
    m->valid = 1;
    m->kind = kind;
    m->range_m = sqrtf(p_rel_x * p_rel_x + p_rel_y * p_rel_y + p_rel_z * p_rel_z);
    m->sigma_px = (kind == VISION_LAMP_PAIR) ? 1.8f : 3.5f;
    m->score = 100.0f;
}

static void test_preflight_gyro_bias(void)
{
    TargetEskf e;
    target_eskf_init(&e, 10.0f, 0.033f, 1.06f);
    float gyro[3] = {0.012f, -0.008f, 0.025f};
    int done = 0;
    for (int i = 0; i < 70; ++i) {
        done = target_eskf_preflight_sample(&e, gyro, 10.0f, 4.10f, 0.0142857f);
    }
    assert(done == 1 && e.calib_done == 1);
    assert(fabsf(e.gyro_bias[0] - 0.012f) < 1e-4f);
    assert(fabsf(e.gyro_bias[1] + 0.008f) < 1e-4f);
    assert(fabsf(e.gyro_bias[2] - 0.025f) < 1e-4f);
    puts("test_preflight_gyro_bias PASS");
}

static void test_terrain_step_immunity_and_pixel_height_lock(void)
{
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 0.033f, 1.06f);
    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.mission_supported = 1;
    msp.mission_accel_g[2] = 1.0f;
    Mtf02Sample mtf = {0};

    float true_z = 1.00f;
    float target_z = 1.06f;
    float true_x = 0.0f;
    float target_x = 2.0f;

    /* Hover at z=1.00m on flat floor, then fly over +0.50m Base plinth (ToF drops 1.00 -> 0.50m). */
    for (int k = 0; k < 120; ++k) {
        uint64_t now_ms = (uint64_t)(k * 14);
        msp.last_mission_ms = now_ms;
        float terrain_h = (k >= 50) ? 0.50f : 0.0f;
        /* Simulate gradual vertical sag during plinth overflight to verify visual p_rel_z tracking */
        if (k >= 60) true_z = 1.00f - 0.25f * ((float)(k - 60) / 60.0f);
        mtf.range_valid = 1;
        mtf.range_quality = 255;
        mtf.distance_mm = (int32_t)lroundf((true_z - terrain_h) * 1000.0f);
        mtf.range_received_ms = now_ms;
        target_eskf_push_thrust(&e, HARDWARE_MASS_KG * 9.81f, 0.0142857f);
        target_eskf_predict_and_fuse_sensors(&e, now_ms, 0.0142857f, &msp, &mtf, 0, 0.0f, 1, 1);

        TargetMeasurement vm;
        build_synthetic_measurement(target_x - true_x, 0.05f, target_z - true_z, VISION_LAMP_PAIR, &vm);
        /* Deliberately inject huge 2x range error into coarse range_m to verify pixel reprojection ignores it */
        vm.range_m *= 2.0f;
        assert(target_eskf_update_vision(&e, now_ms, &msp, &vm) == 1);
    }

    assert(e.terrain_step_count >= 1);
    /* Relative height p_rel_z must lock to true (target_z - true_z) within < 1.5 cm despite plinth ToF step! */
    float true_rel_z = target_z - true_z;
    assert(fabsf(e.x[2] - true_rel_z) < 0.015f);
    assert(fabsf(e.x[0] - (target_x - true_x)) < 0.03f);
    assert(fabsf(e.x[1] - 0.05f) < 0.015f);
    printf("test_terrain_step_immunity_and_pixel_height_lock PASS (err_x=%.3f err_y=%.3f err_z=%.3f)\n",
           e.x[0] - (target_x - true_x), e.x[1] - 0.05f, e.x[2] - true_rel_z);
}

static void test_distractor_rejection_and_online_k_hat(void)
{
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 1.00f, 1.06f);
    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.mission_supported = 1;
    Mtf02Sample mtf = {0};
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 1000;

    /* Simulate 12% weaker propulsion (true k = 0.88): commanded 1.226 N gives 1.00 g hover */
    float cmd_thrust = (HARDWARE_MASS_KG * 9.81f) / 0.88f;
    for (int k = 0; k < 200; ++k) {
        uint64_t now_ms = (uint64_t)(k * 14);
        msp.last_mission_ms = now_ms;
        msp.mission_accel_g[2] = 1.00f;
        msp.mission_impact_peak_g = 0.15f;
        mtf.range_received_ms = now_ms;
        target_eskf_push_thrust(&e, cmd_thrust, 0.0142857f);
        target_eskf_predict_and_fuse_sensors(&e, now_ms, 0.0142857f, &msp, &mtf, 0, 0.0f, 1, 1);
    }
    assert(fabsf(e.x[8] - 0.88f) < 0.035f);

    /* Ground robot armor distractor at Z = 0.36 m (p_rel_z = -0.64 m at range 4.0 m) MUST be rejected! */
    TargetMeasurement distractor;
    build_synthetic_measurement(4.0f, 0.2f, -0.64f, VISION_LAMP_PAIR, &distractor);
    assert(target_eskf_update_vision(&e, 3000, &msp, &distractor) == 0);
    assert(e.vis_rejects >= 1);

    /* Real base armor at Z = 1.06 m (p_rel_z = +0.06 m at range 4.0 m) MUST be accepted! */
    TargetMeasurement real_base;
    build_synthetic_measurement(4.0f, 0.0f, 0.06f, VISION_LAMP_PAIR, &real_base);
    assert(target_eskf_update_vision(&e, 3014, &msp, &real_base) == 1);

    /* Impact re-anchor MUST preserve k_hat, b_a, and ego_pos, reset forward phantom velocity,
     * and inflate velocity covariance so post-impact flow/vision snaps immediately! */
    e.x[3] = 2.10f;
    e.x[4] = 0.40f;
    e.x[6] = -0.35f;
    e.x[7] = 0.22f;
    float k_before = e.x[8];
    float ba0_before = e.x[6];
    float ba1_before = e.x[7];
    float ego_x_before = e.ego_pos[0];
    target_eskf_on_impact(&e, 0.0f);
    assert(fabsf(e.x[8] - k_before) < 1e-6f);
    assert(fabsf(e.x[6] - ba0_before) < 1e-6f);
    assert(fabsf(e.x[7] - ba1_before) < 1e-6f);
    assert(fabsf(e.ego_pos[0] - ego_x_before) < 1e-6f);
    assert(e.x[3] < 0.0f && e.x[3] > -0.70f); /* forward phantom velocity reversed to conservative bounce */
    assert(e.P[3][3] >= 0.28f && e.P[4][4] >= 0.28f);
    assert(e.vis_streak == 0);
    assert(e.target_anchored == 1);
    printf("test_distractor_rejection_and_online_k_hat PASS (k_hat=%.3f)\n", e.x[8]);
}

static void test_timing_budget(void)
{
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 1.0f, 1.06f);
    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1; msp.mission_supported = 1;
    msp.mission_accel_g[2] = 1.0f;
    Mtf02Sample mtf = {.range_valid = 1, .range_quality = 255, .distance_mm = 1000,
                       .valid = 1, .flow_quality = 110};
    TargetMeasurement vm;
    build_synthetic_measurement(2.2f, 0.1f, 0.06f, VISION_LAMP_PAIR, &vm);

    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int i = 0; i < 1000; ++i) {
        uint64_t ms = (uint64_t)(i * 14);
        msp.last_mission_ms = ms;
        mtf.range_received_ms = ms;
        mtf.received_ms = ms;
        target_eskf_push_thrust(&e, 1.1f, 0.0142857f);
        target_eskf_predict_and_fuse_sensors(&e, ms, 0.0142857f, &msp, &mtf, 0, 0.0f, 1, 1);
        target_eskf_update_vision(&e, ms, &msp, &vm);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double per_step_ms = ((double)(t1.tv_sec - t0.tv_sec) * 1000.0 +
                          (double)(t1.tv_nsec - t0.tv_nsec) * 1e-6) / 1000.0;
    printf("test_timing_budget PASS (%.4f ms/step on host)\n", per_step_ms);
    assert(per_step_ms < 0.3);
}

static void test_flow_gyro_window_integration(void)
{
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 0.033f, 1.06f);
    e.z_arena_m = 0.80f;
    e.h_agl_m = 0.80f;
    e.tof_valid = 1;
    e.tof_initialized = 1;
    e.last_tof_ms = 500;

    /* Populate gyro_history with a linear ramp over t=400..500 ms:
     * wy(t) = 2.0 * (t - 450) / 50  (so mean over [449, 469] is ~0.36 rad/s,
     * whereas single-point endpoint at 469 ms would be +0.76 rad/s!). */
    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.gyro_history_count = 11;
    for (unsigned i = 0; i < 11; ++i) {
        double tm = 400.0 + 10.0 * (double)i;
        msp.gyro_history[i].time_ms = tm;
        msp.gyro_history[i].rates[0] = 0.0f;
        msp.gyro_history[i].rates[1] = (float)(2.0 * (tm - 450.0) / 50.0);
        msp.gyro_history[i].rates[2] = 0.0f;
    }
    msp.rates_rad_s[1] = 2.0f;

    /* Pure rotation (zero true translational velocity): raw flow_y equals window-mean wy = +0.36 rad/s */
    Mtf02Sample mtf = {0};
    mtf.range_valid = 1;
    mtf.range_quality = 255;
    mtf.distance_mm = 800;
    mtf.range_received_ms = 500;
    mtf.valid = 1;
    mtf.flow_quality = 150;
    mtf.received_ms = 500;
    mtf.received_us = 500000ULL;
    mtf.flow_delta_ms = 20;
    mtf.flow_delta_us = 20000ULL;
    mtf.has_flow_delay = 1;
    mtf.flow_delay_ms = 31.0f; /* window = [449, 469] ms, midpoint = 459 ms -> mean wy = +0.36 */
    mtf.flow_rate_x_rad_s = 0.0f;
    mtf.flow_rate_y_rad_s = 0.36f;

    target_eskf_push_thrust(&e, HARDWARE_MASS_KG * 9.81f, 0.0142857f);
    target_eskf_predict_and_fuse_sensors(&e, 500, 0.0142857f, &msp, &mtf, 0, 0.0f, 1, 1);
    /* With exact window integration, measured v_fwd is 0.00 m/s (vs +0.32 m/s bug with endpoint lookup!) */
    assert(fabsf(e.x[3]) < 0.05f);
    puts("test_flow_gyro_window_integration PASS");
}

static void test_khat_vibration_and_saturation_immunity(void)
{
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 0.80f, 1.06f);
    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.mission_supported = 1;
    Mtf02Sample mtf = {0};
    mtf.range_valid = 1;
    mtf.range_quality = 255;
    mtf.distance_mm = 800;

    /* Upper-tail saturated thrust (1.60 N > 1.35*mg) + 3.5 g prop vibration MUST NOT
     * drag k_hat down into a vertical pogo cycle! */
    for (int k = 0; k < 100; ++k) {
        uint64_t ms = (uint64_t)(k * 14);
        msp.last_mission_ms = ms;
        msp.mission_accel_g[2] = 0.95f;
        msp.mission_impact_peak_g = 3.5f;
        mtf.range_received_ms = ms;
        target_eskf_push_thrust(&e, 1.60f, 0.0142857f);
        target_eskf_predict_and_fuse_sensors(&e, ms, 0.0142857f, &msp, &mtf, 0, 0.0f, 1, 1);
    }
    assert(fabsf(e.x[8] - 1.0f) < 0.02f);
    assert(e.k_hat_updates == 0);

    /* Horizontal trim ba must accommodate up to +-2.8 m/s^2 (12+ deg AHRS drift) */
    e.x[7] = -2.35f;
    target_eskf_predict_and_fuse_sensors(&e, 1500, 0.0142857f, &msp, &mtf, 0, 0.0f, 1, 1);
    assert(e.x[7] < -2.20f);
    puts("test_khat_vibration_and_saturation_immunity PASS");
}

static void test_cam_magic_and_weak_mtf_green_resilience(void)
{
    /* 1. Calibrated camera intrinsics MUST survive target_eskf_init() on re-arming */
    TargetEskf e;
    memset(&e, 0, sizeof(e));
    target_eskf_set_camera(&e, 849.32f, 565.76f, 0.135f, 0.056f);
    target_eskf_init(&e, 15.0f, 0.033f, 1.06f);
    assert(fabsf(e.cam_fx - 849.32f) < 1e-2f);
    assert(fabsf(e.cam_fy - 565.76f) < 1e-2f);

    /* 2. Complete MTF02P dropout (BOTH ToF=OFF and Flow=OFF):
     *    - h_agl_m MUST NOT stay frozen at 0.033 m during airborne flight.
     *    - 0x2F31 horizontal rotor-drag cue MUST bound velocity without optical flow.
     *    - Base green beacon MUST track world ray & rates and reject distant ground robots.
     *    - 4-point armor PnP MUST anchor z_arena_m accurately with zero ToF. */
    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.mission_supported = 1;
    msp.yaw_deg = 15.0f;

    /* Preflight static accel bias calibration (0.04 g X mount bias) */
    for (int k = 0; k < 25; ++k) {
        uint64_t ms = (uint64_t)(k * 14);
        msp.last_mission_ms = ms;
        msp.mission_accel_g[0] = 0.04f;
        msp.mission_accel_g[1] = -0.02f;
        msp.mission_accel_g[2] = 1.00f;
        target_eskf_predict_and_fuse_sensors(&e, ms, 0.0142857f, &msp, NULL, 0, 0.0f, 0, 0);
    }
    assert(fabsf(e.acc_bias_g[0] - 0.04f) < 0.005f);
    assert(fabsf(e.acc_bias_g[1] + 0.02f) < 0.005f);

    /* Airborne climb & cruise at v_fwd = +1.5 m/s with ZERO MTF02P (mtf == NULL) */
    const float c_drag = 0.76f;
    const float v_true_fwd = 1.50f;
    e.z_arena_m = 0.90f;
    for (int k = 25; k < 140; ++k) {
        uint64_t ms = (uint64_t)(k * 14);
        msp.last_mission_ms = ms;
        /* Steady forward flight at +1.5 m/s: tilt pitch balances drag, body accel = -c_drag*v + bias */
        msp.pitch_deg = atan2f(c_drag * v_true_fwd, 9.81f) * 57.29578f;
        msp.mission_accel_g[0] = (-c_drag * v_true_fwd) / 9.81f + 0.04f;
        msp.mission_accel_g[1] = -0.02f;
        msp.mission_accel_g[2] = 1.00f / cosf(msp.pitch_deg * 0.0174533f);
        target_eskf_push_thrust(&e, HARDWARE_MASS_KG * 9.81f / cosf(msp.pitch_deg * 0.0174533f), 0.0142857f);
        target_eskf_predict_and_fuse_sensors(&e, ms, 0.0142857f, &msp, NULL, 0, 0.0f, 1, 1);
    }
    assert(e.h_agl_m > 0.50f);
    assert(e.x[3] > 1.05f && e.x[3] < 1.95f);

    /* Feed Base green beacon (at 4.0 m ahead, +0.30 m above drone = Z=1.20 m) + ground robot distractor */
    msp.pitch_deg = 0.0f;
    TargetMeasurement g_only = {0};
    g_only.green_valid = 1;
    /* Forward +X = 4.0 m, dZ = +0.30 m in body frame -> camera coords */
    {
        float bx = 4.0f - CAMERA_OFFSET_X_M, by = 0.0f, bz = 0.30f - CAMERA_OFFSET_Z_M;
        float xc = -by;
        float yc = CAMERA_TILT_SIN * bx - CAMERA_TILT_COS * bz;
        float zc = CAMERA_TILT_COS * bx + CAMERA_TILT_SIN * bz;
        g_only.green_norm[0] = xc / zc;
        g_only.green_norm[1] = yc / zc;
        g_only.green_area_px = 64.0f;
    }
    for (int k = 0; k < 4; ++k) {
        target_eskf_update_vision(&e, 2100 + (uint64_t)(k * 14), &msp, &g_only);
    }
    assert(e.green_locked == 1 && e.green_streak >= 4);
    assert(e.green_ray_w[2] > 0.05f && e.green_ray_w[2] < 0.12f);

    /* Ground robot distractor 2.0 m to the left & below (Z = 0.35 m) MUST be rejected with ZERO ToF! */
    TargetMeasurement distractor;
    build_synthetic_measurement(4.0f, 2.0f, -0.55f, VISION_LAMP_PAIR, &distractor);
    distractor.green_valid = 1;
    distractor.green_norm[0] = g_only.green_norm[0];
    distractor.green_norm[1] = g_only.green_norm[1];
    assert(target_eskf_update_vision(&e, 2180, &msp, &distractor) == 0);
    assert(e.vis_rejects >= 1);

    /* Real Base armor near green beacon (p_rel_z = +0.16 m -> drone at Z=0.90 m) MUST lock & anchor z_arena_m! */
    TargetMeasurement base_armor;
    build_synthetic_measurement(3.0f, 0.05f, 0.16f, VISION_LAMP_PAIR, &base_armor);
    base_armor.green_valid = 1;
    base_armor.green_norm[0] = g_only.green_norm[0];
    base_armor.green_norm[1] = g_only.green_norm[1];
    e.z_arena_m = 1.40f; /* Deliberately corrupt open-loop z_arena_m by +50 cm */
    for (int k = 0; k < 12; ++k) {
        uint64_t ms = 2200 + (uint64_t)(k * 14);
        msp.last_mission_ms = ms;
        msp.mission_accel_g[0] = 0.04f;
        msp.mission_accel_g[1] = -0.02f;
        msp.mission_accel_g[2] = 1.00f;
        target_eskf_push_thrust(&e, HARDWARE_MASS_KG * 9.81f, 0.0142857f);
        target_eskf_predict_and_fuse_sensors(&e, ms, 0.0142857f, &msp, NULL, 0, 0.0f, 1, 1);
        assert(target_eskf_update_vision(&e, ms, &msp, &base_armor) == 1);
    }
    /* 4-pt PnP MUST pull z_arena_m back to 1.06 - 0.16 = 0.90 m with zero ToF! */
    assert(fabsf(e.z_arena_m - 0.90f) < 0.05f);
    printf("test_cam_magic_and_weak_mtf_green_resilience PASS (v_fwd=%.2f z_pnp=%.3f)\n",
           e.x[3], e.z_arena_m);
}

static void test_post_impact_flow_blank_and_sloped_skirt_descent(void)
{
    /* 1. 95 ms post-impact + >3.5 rad/s flow blanking MUST reject lagged impact spikes
     *    without dropping flow_valid, then resume clean fusion once calm. */
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 1.00f, 1.06f);
    e.last_ms = 1000;
    e.z_arena_m = 1.00f;
    e.h_agl_m = 0.80f;
    e.terrain_z_m = 0.20f;
    e.tof_valid = 1;
    e.tof_initialized = 1;
    e.last_tof_ms = 1000;
    e.flow_valid = 1;
    e.flow_vel_valid = 1;
    e.last_flow_ms = 980;
    e.last_flow_integ_ms = 980;
    e.x[3] = 2.00f;
    e.x[4] = 0.0f;

    target_eskf_on_impact(&e, 0.0f);
    assert(e.last_impact_ms == 1000);
    assert(e.x[3] < 0.0f && e.x[3] > -0.60f);

    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.mission_supported = 1;
    msp.mission_accel_g[2] = 1.0f;
    Mtf02Sample mtf = {0};
    mtf.range_valid = 1;
    mtf.range_quality = 255;
    mtf.distance_mm = 800;
    mtf.valid = 1;
    mtf.flow_quality = 140;
    mtf.flow_delta_ms = 20;
    mtf.flow_delta_us = 20000ULL;

    /* At +30 ms post-impact, inject huge lagged spike (-3.2 m/s) -> MUST be blanked! */
    msp.last_mission_ms = 1030;
    mtf.range_received_ms = 1030;
    mtf.received_ms = 1030;
    mtf.received_us = 1030000ULL;
    mtf.flow_rate_y_rad_s = 4.0f; /* -(4.0 - 0) * 0.80 = -3.20 m/s */
    target_eskf_push_thrust(&e, HARDWARE_MASS_KG * 9.81f, 0.0142857f);
    target_eskf_predict_and_fuse_sensors(&e, 1030, 0.0142857f, &msp, &mtf, 0, 0.0f, 1, 1);
    assert(e.flow_valid == 1);
    assert(e.x[3] > -0.80f);

    /* At +120 ms (still inside 150 ms impact blank) -> MUST still be blanked! */
    msp.last_mission_ms = 1120;
    msp.rates_rad_s[1] = 0.5f;
    mtf.range_received_ms = 1120;
    mtf.received_ms = 1120;
    mtf.received_us = 1120000ULL;
    mtf.flow_rate_y_rad_s = 9.0f;
    target_eskf_push_thrust(&e, HARDWARE_MASS_KG * 9.81f, 0.0142857f);
    target_eskf_predict_and_fuse_sensors(&e, 1120, 0.0142857f, &msp, &mtf, 0, 0.0f, 1, 1);
    assert(e.flow_valid == 1);
    assert(e.x[3] > -0.85f);

    /* At +180 ms (>150 ms) with violent angular jerk in gyro_history (w_span = 3.2 > 2.2) -> MUST be blanked! */
    msp.last_mission_ms = 1180;
    msp.rates_rad_s[1] = -2.2f;
    msp.gyro_history_count = 3;
    msp.gyro_history[0] = (MspGyroSample){.time_ms = 1120.0, .rates = {0.0f, +0.8f, 0.0f}};
    msp.gyro_history[1] = (MspGyroSample){.time_ms = 1140.0, .rates = {0.0f, -0.8f, 0.0f}};
    msp.gyro_history[2] = (MspGyroSample){.time_ms = 1160.0, .rates = {0.0f, -2.4f, 0.0f}};
    mtf.range_received_ms = 1180;
    mtf.received_ms = 1180;
    mtf.received_us = 1180000ULL;
    mtf.flow_rate_y_rad_s = -4.0f; /* would inject huge positive spike if unfused */
    target_eskf_push_thrust(&e, HARDWARE_MASS_KG * 9.81f, 0.0142857f);
    target_eskf_predict_and_fuse_sensors(&e, 1180, 0.0142857f, &msp, &mtf, 0, 0.0f, 1, 1);
    assert(e.flow_valid == 1);
    assert(e.x[3] < 0.0f && e.x[3] > -0.85f);

    /* At +210 ms with calm rates -> normal flow (-1.20 m/s) fuses cleanly! */
    msp.rates_rad_s[1] = 0.0f;
    msp.gyro_history_count = 0;
    for (int k = 0; k < 6; ++k) {
        uint64_t ms = 1210 + (uint64_t)(k * 20);
        msp.last_mission_ms = ms;
        mtf.range_received_ms = ms;
        mtf.received_ms = ms;
        mtf.received_us = ms * 1000ULL;
        mtf.flow_rate_y_rad_s = 1.50f; /* -(1.50) * 0.80 = -1.20 m/s */
        target_eskf_push_thrust(&e, HARDWARE_MASS_KG * 9.81f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e, ms, 0.020f, &msp, &mtf, 0, 0.0f, 1, 1);
    }
    assert(e.x[3] < -0.95f && e.x[3] > -1.35f);

    /* 2. Sloped Base-skirt ramp descent (-0.05 m/tick over 10 ticks = -0.50 m total)
     *    and ascent (+0.05 m/tick): terrain_z_m MUST absorb the slope so z_arena_m stays
     *    locked to true 1.00 m instead of hallucinating a +0.50 m climb! */
    TargetEskf e2;
    target_eskf_init(&e2, 0.0f, 1.00f, 1.06f);
    e2.z_arena_m = 1.00f;
    e2.terrain_z_m = 0.50f;
    e2.h_agl_m = 0.50f;
    e2.prev_raw_tof_m = 0.50f;
    e2.has_prev_raw_tof = 1;
    e2.tof_initialized = 1;
    e2.tof_valid = 1;
    e2.last_tof_ms = 2000;
    e2.vz_m_s = 0.0f;
    e2.target_locked = 1;

    Mtf02Sample mtf_ramp = {0};
    mtf_ramp.range_valid = 1;
    mtf_ramp.range_quality = 255;
    for (int k = 1; k <= 10; ++k) {
        uint64_t ms = 2000 + (uint64_t)(k * 20);
        msp.last_mission_ms = ms;
        float terrain_h = 0.50f - 0.05f * (float)k; /* 0.45 -> 0.00 m */
        mtf_ramp.distance_mm = (int32_t)lroundf((1.00f - terrain_h) * 1000.0f);
        mtf_ramp.range_received_ms = ms;
        target_eskf_push_thrust(&e2, HARDWARE_MASS_KG * 9.81f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e2, ms, 0.020f, &msp, &mtf_ramp, 0, 0.0f, 1, 1);
    }
    assert(e2.terrain_z_m < 0.08f);
    assert(fabsf(e2.z_arena_m - 1.00f) < 0.08f);

    for (int k = 1; k <= 10; ++k) {
        uint64_t ms = 2200 + (uint64_t)(k * 20);
        msp.last_mission_ms = ms;
        float terrain_h = 0.05f * (float)k; /* 0.05 -> 0.50 m */
        mtf_ramp.distance_mm = (int32_t)lroundf((1.00f - terrain_h) * 1000.0f);
        mtf_ramp.range_received_ms = ms;
        target_eskf_push_thrust(&e2, HARDWARE_MASS_KG * 9.81f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e2, ms, 0.020f, &msp, &mtf_ramp, 0, 0.0f, 1, 1);
    }
    assert(e2.terrain_z_m > 0.42f);
    assert(fabsf(e2.z_arena_m - 1.00f) < 0.08f);

    /* 3. Fine 14 mm/tick Base-skirt slope while target_anchored & moving horizontally at 0.8 m/s:
     *    MUST absorb cleanly instead of hallucinating +0.50 m climb! */
    e2.target_anchored = 1;
    e2.terrain_z_m = 0.56f;
    e2.z_arena_m = 1.00f;
    e2.h_agl_m = 0.44f;
    e2.prev_raw_tof_m = 0.44f;
    e2.vz_m_s = 0.0f;
    e2.x[0] = 0.35f;
    e2.x[1] = 0.0f;
    for (int k = 1; k <= 40; ++k) {
        uint64_t ms = 2600 + (uint64_t)(k * 20);
        msp.last_mission_ms = ms;
        e2.x[3] = -0.80f; /* retreating horizontally at 0.80 m/s */
        float terrain_h = 0.56f - 0.014f * (float)k; /* 0.546 -> 0.000 m */
        mtf_ramp.distance_mm = (int32_t)lroundf((1.00f - terrain_h) * 1000.0f);
        mtf_ramp.range_received_ms = ms;
        target_eskf_push_thrust(&e2, HARDWARE_MASS_KG * 9.81f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e2, ms, 0.020f, &msp, &mtf_ramp, 0, 0.0f, 1, 1);
    }
    assert(e2.terrain_z_m < 0.06f);
    assert(fabsf(e2.z_arena_m - 1.00f) < 0.08f);

    /* 4. Vertical upward bounce right after impact (<220 ms, v_h = 0.10 m/s, vz = +1.10 m/s):
     *    MUST NOT be masked as terrain slope; z_arena_m MUST track the real upward climb! */
    e2.last_impact_ms = 3580;
    e2.terrain_z_m = 0.50f;
    e2.z_arena_m = 1.00f;
    e2.h_agl_m = 0.50f;
    e2.prev_raw_tof_m = 0.50f;
    e2.vz_m_s = 0.0f;
    e2.x[0] = 0.14f;
    for (int k = 1; k <= 10; ++k) {
        uint64_t ms = 3600 + (uint64_t)(k * 20); /* 3620..3800 = +40..+220 ms post-impact */
        msp.last_mission_ms = ms;
        e2.x[3] = -0.10f; /* nearly stationary horizontally */
        float true_z_up = 1.00f + 0.022f * (float)k; /* climbing +1.10 m/s -> +0.22 m */
        mtf_ramp.distance_mm = (int32_t)lroundf((true_z_up - 0.50f) * 1000.0f);
        mtf_ramp.range_received_ms = ms;
        target_eskf_push_thrust(&e2, HARDWARE_MASS_KG * 9.81f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e2, ms, 0.020f, &msp, &mtf_ramp, 0, 0.0f, 1, 1);
    }
    assert(e2.z_arena_m > 1.15f && e2.vz_m_s > 0.40f);

    /* 5. Free-flight steep 65-80 deg Base skirt step (>220 ms after impact, +55 mm/tick in 20 ms):
     *    MUST be absorbed into terrain_z_m even at low v_h, never injecting a +0.60 m phantom climb! */
    e2.terrain_z_m = 0.55f;
    e2.z_arena_m = 1.04f;
    e2.h_agl_m = 0.49f;
    e2.prev_raw_tof_m = 0.49f;
    e2.vz_m_s = 0.0f;
    e2.x[0] = 0.30f;
    for (int k = 1; k <= 10; ++k) {
        uint64_t ms = 4200 + (uint64_t)(k * 20); /* >600 ms after impact = free flight */
        msp.last_mission_ms = ms;
        e2.x[3] = -0.35f;
        float terrain_h = 0.55f - 0.055f * (float)k; /* 0.495 -> 0.000 m */
        mtf_ramp.distance_mm = (int32_t)lroundf((1.04f - terrain_h) * 1000.0f);
        mtf_ramp.range_received_ms = ms;
        target_eskf_push_thrust(&e2, HARDWARE_MASS_KG * 9.81f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e2, ms, 0.020f, &msp, &mtf_ramp, 0, 0.0f, 1, 1);
    }
    assert(e2.terrain_z_m < 0.06f);
    assert(fabsf(e2.z_arena_m - 1.04f) < 0.08f);
    printf("test_post_impact_flow_blank_and_sloped_skirt_descent PASS (vf=%.2f terr=%.2f z=%.2f)\n",
           e.x[3], e2.terrain_z_m, e2.z_arena_m);
}

static void test_ahrs_bias_learning_and_close_yaw_relaxation(void)
{
    /* Reproduce real Flight 2 deadlock:
     *  1. Drone hovers physically stationary (flow=0, f_body=[0,0,1g]) with -3.0 deg Betaflight
     *     AHRS roll bias (+0.513 m/s^2 phantom left tilt accel) while 0x2F31 is active.
     *     ESKF b_a_y (x[7]) MUST converge to ~-0.51 m/s^2 (NOT pulled back to -0.14 by f_w=0!).
     *  2. With armor_yaw_rad initially frozen 20 deg off the sightline at r=0.85 m while
     *     calmly hovering with centered armor, armor_yaw_rad MUST relax so lat_left -> 0! */
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 1.05f, 1.06f);
    e.calib_done = 1;
    e.z_arena_m = 1.05f;
    e.h_agl_m = 1.05f;
    e.tof_initialized = 1;
    e.tof_valid = 1;

    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.mission_supported = 1;
    msp.roll_deg = -3.0f; /* -3 deg AHRS roll offset -> a_tilt_y = +g*sin(3 deg) = +0.513 m/s^2 */
    msp.pitch_deg = 2.0f; /* +2 deg AHRS pitch offset -> a_tilt_x = +g*sin(2 deg) = +0.342 m/s^2 */
    msp.mission_accel_g[0] = 0.0f; /* Physically level hover -> body horizontal specific force = 0 */
    msp.mission_accel_g[1] = 0.0f;
    msp.mission_accel_g[2] = 1.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1;
    mtf.range_quality = 255;
    mtf.distance_mm = 1050;
    mtf.valid = 1;
    mtf.flow_quality = 115;
    mtf.flow_delta_ms = 20;
    mtf.flow_delta_us = 20000ULL;

    for (int k = 1; k <= 180; ++k) { /* ~2.5 s at 70 Hz */
        uint64_t ms = (uint64_t)(k * 14);
        msp.last_mission_ms = ms;
        mtf.range_received_ms = ms;
        mtf.received_ms = ms;
        mtf.received_us = ms * 1000ULL;
        target_eskf_push_thrust(&e, HARDWARE_MASS_KG * 9.81f, 0.0142857f);
        target_eskf_predict_and_fuse_sensors(&e, ms, 0.0142857f, &msp, &mtf, 0, 0.0f, 1, 1);
    }
    assert(fabsf(e.x[6] + 0.342f) < 0.08f);
    assert(fabsf(e.x[7] + 0.513f) < 0.08f);

    /* Part 2: Close-range centered hover at r=0.85 m with armor_yaw_rad stale by 20 deg */
    TargetEskf e2;
    target_eskf_init(&e2, 0.0f, 1.05f, 1.06f);
    e2.calib_done = 1;
    e2.z_arena_m = 1.05f;
    e2.h_agl_m = 1.05f;
    e2.tof_initialized = 1;
    e2.tof_valid = 1;
    e2.target_locked = 1;
    e2.vis_updates = 30;
    e2.last_vis_ms = 1000;
    e2.x[0] = 0.85f;
    e2.x[1] = 0.0f;
    e2.x[2] = 0.01f;
    e2.armor_yaw_rad = 3.14159265f - 0.35f; /* 20 deg off true straight-ahead normal (pi) */

    MspClient msp2 = {0};
    msp2.attitude_valid = 1;
    msp2.imu_valid = 1;
    TargetMeasurement meas;
    build_synthetic_measurement(0.85f, 0.0f, 0.01f, VISION_LAMP_PAIR, &meas);
    for (int k = 1; k <= 120; ++k) { /* ~1.7 s at 70 Hz with normal predict + vision */
        uint64_t ms = 1000 + (uint64_t)(k * 14);
        target_eskf_push_thrust(&e2, HARDWARE_MASS_KG * 9.81f, 0.0142857f);
        target_eskf_predict_and_fuse_sensors(&e2, ms, 0.0142857f, &msp2, NULL, 0, 0.0f, 1, 1);
        assert(target_eskf_update_vision(&e2, ms, &msp2, &meas) == 1);
    }
    float rf, ll, rz;
    target_eskf_rel_in_attack_frame(&e2, &rf, &ll, &rz, NULL, NULL, NULL);
    assert(fabsf(ll) < 0.055f);
    printf("test_ahrs_bias_learning_and_close_yaw_relaxation PASS (ba=[%.2f,%.2f] lat=%.3f)\n",
           e.x[6], e.x[7], ll);
}

static float wrap_rad_test(float a)
{
    while (a > 3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}

static void build_rotated_armor_measurement(float p_rel_x, float p_rel_y, float p_rel_z,
                                            float drone_yaw_ccw_rad, float armor_yaw_rad,
                                            float bloom_scale_y, TargetMeasurement *m)
{
    memset(m, 0, sizeof(*m));
    const float hw = CAMERA_TARGET_WIDTH_M * 0.5f;
    const float hl = CAMERA_LAMP_LENGTH_M * 0.5f * bloom_scale_y;
    const float sx[4] = {-1.0f, -1.0f, +1.0f, +1.0f};
    const float sz[4] = {+1.0f, -1.0f, +1.0f, -1.0f};
    float ra0 = -sinf(armor_yaw_rad), ra1 = cosf(armor_yaw_rad);
    float cy = cosf(drone_yaw_ccw_rad), sy = sinf(drone_yaw_ccw_rad);
    for (int k = 0; k < 4; ++k) {
        float wx = p_rel_x + sx[k] * hw * ra0;
        float wy = p_rel_y + sx[k] * hw * ra1;
        float wz = p_rel_z + sz[k] * hl;
        /* World FLU -> Body FLU (pure yaw rotation R_wb^T) */
        float bx = cy * wx + sy * wy - CAMERA_OFFSET_X_M;
        float by = -sy * wx + cy * wy;
        float bz = wz - CAMERA_OFFSET_Z_M;
        float xc = -by;
        float yc = CAMERA_TILT_SIN * bx - CAMERA_TILT_COS * bz;
        float zc = CAMERA_TILT_COS * bx + CAMERA_TILT_SIN * bz;
        assert(zc > 0.1f);
        m->pts_norm[k][0] = xc / zc;
        m->pts_norm[k][1] = yc / zc;
    }
    {
        float bx = cy * p_rel_x + sy * p_rel_y - CAMERA_OFFSET_X_M;
        float by = -sy * p_rel_x + cy * p_rel_y;
        float bz = p_rel_z - CAMERA_OFFSET_Z_M;
        float xc = -by;
        float yc = CAMERA_TILT_SIN * bx - CAMERA_TILT_COS * bz;
        float zc = CAMERA_TILT_COS * bx + CAMERA_TILT_SIN * bz;
        m->center_norm[0] = xc / zc;
        m->center_norm[1] = yc / zc;
    }
    m->valid = 1;
    m->kind = VISION_LAMP_PAIR;
    m->range_m = sqrtf(p_rel_x * p_rel_x + p_rel_y * p_rel_y + p_rel_z * p_rel_z);
    m->sigma_px = 1.6f;
    m->score = 100.0f;
}

static void test_10state_armor_yaw_multi_hit_drift_and_bloom_immunity(void)
{
    /* 1. Bloom immunity while head-on (+4% vertical LED glow bloom at r=0.90 m):
     *    armor_yaw_rad MUST stay within 2.5 deg of true pi (ZERO +-15 deg bifurcation!). */
    TargetEskf e_bloom;
    target_eskf_init(&e_bloom, 0.0f, 1.05f, 1.06f);
    e_bloom.calib_done = 1;
    e_bloom.z_arena_m = 1.05f;
    e_bloom.h_agl_m = 1.05f;
    e_bloom.tof_initialized = 1;
    e_bloom.tof_valid = 1;
    e_bloom.target_locked = 1;
    e_bloom.target_anchored = 1;
    e_bloom.vis_updates = 20;
    e_bloom.last_vis_ms = 1000;
    e_bloom.x[0] = 0.90f; e_bloom.x[1] = 0.0f; e_bloom.x[2] = 0.01f;
    e_bloom.armor_yaw_rad = 3.14159265f;
    e_bloom.x[9] = 3.14159265f;
    e_bloom.P[9][9] = 0.20f;

    MspClient msp = {0};
    msp.attitude_valid = 1; msp.imu_valid = 1;
    TargetMeasurement m_bloom;
    build_rotated_armor_measurement(0.90f, 0.0f, 0.01f, 0.0f, 3.14159265f, 1.04f, &m_bloom);
    for (int k = 1; k <= 120; ++k) {
        assert(target_eskf_update_vision(&e_bloom, 1000 + (uint64_t)(k * 14), &msp, &m_bloom) == 1);
    }
    float bloom_err_deg = fabsf(wrap_rad_test(e_bloom.armor_yaw_rad - 3.14159265f)) * 57.29578f;
    assert(bloom_err_deg < 2.5f);

    /* 2. Reproduce real 12-hit flight: Betaflight yaw drifts -3.5 deg per impact x 12 hits = -42 deg
     *    total (so apparent armor normal in Launch-Local FLU rotates +42 deg!).
     *    After each impact, drone backs out to r=0.85 m along old heading and sees the rotated board;
     *    10-state ESKF MUST track the true armor normal within < 5 deg AND keep range error < 4 cm! */
    TargetEskf e_drift;
    target_eskf_init(&e_drift, 0.0f, 1.05f, 1.06f);
    e_drift.calib_done = 1;
    e_drift.z_arena_m = 1.05f;
    e_drift.h_agl_m = 1.05f;
    e_drift.tof_initialized = 1;
    e_drift.tof_valid = 1;
    e_drift.target_locked = 1;
    e_drift.vis_updates = 20;
    e_drift.x[0] = 0.85f; e_drift.x[1] = 0.0f; e_drift.x[2] = 0.01f;
    e_drift.armor_yaw_rad = 3.14159265f;
    e_drift.x[9] = 3.14159265f;
    e_drift.last_vis_ms = 1000;

    uint64_t ms = 1000;
    float true_armor_yaw = 3.14159265f;
    for (int hit = 1; hit <= 12; ++hit) {
        e_drift.last_ms = ms;
        target_eskf_on_impact(&e_drift, 0.0f);
        /* Every impact shifts apparent armor normal by +3.5 deg (Betaflight -3.5 deg yaw drift) */
        true_armor_yaw = wrap_rad_test(true_armor_yaw + 3.5f * 0.01745329f);
        /* Drone retreats to 0.85 m directly along its PREVIOUSLY estimated normal (so it views the
         * drifted board at an obliquity equal to the new step drift, then converges!) */
        float obs_yaw = e_drift.armor_yaw_rad;
        float px = -0.85f * cosf(obs_yaw);
        float py = -0.85f * sinf(obs_yaw);
        float drone_ccw = wrap_rad_test(obs_yaw + 3.14159265f);
        msp.yaw_deg = -drone_ccw * 57.29578f;
        e_drift.x[0] = px; e_drift.x[1] = py; /* simulated retreat to 0.85 m */
        TargetMeasurement m_hit;
        build_rotated_armor_measurement(px, py, 0.01f, drone_ccw, true_armor_yaw, 1.0f, &m_hit);
        for (int f = 0; f < 65; ++f) { /* ~0.9 s standoff view */
            ms += 14;
            assert(target_eskf_update_vision(&e_drift, ms, &msp, &m_hit) == 1);
        }
    }
    float drift_err_deg = fabsf(wrap_rad_test(e_drift.armor_yaw_rad - true_armor_yaw)) * 57.29578f;
    float r_est_final = hypotf(e_drift.x[0], e_drift.x[1]);
    assert(drift_err_deg < 5.0f);
    assert(fabsf(r_est_final - 0.85f) < 0.04f);

    /* 3. Saddle-point escape: anchored drone sits at theta_est=0 (w_hx_yaw=0), while target is
     *    actually rotated +30 deg! Hy[9] (L-vs-R lamp height) MUST break symmetry with the right
     *    sign, ramp in Hx[9], and lock within < 5 deg of +30 deg! */
    TargetEskf e_sad;
    target_eskf_init(&e_sad, 0.0f, 1.05f, 1.06f);
    e_sad.calib_done = 1;
    e_sad.z_arena_m = 1.05f; e_sad.h_agl_m = 1.05f;
    e_sad.tof_initialized = 1; e_sad.tof_valid = 1;
    e_sad.target_locked = 1; e_sad.target_anchored = 1;
    e_sad.vis_updates = 20; e_sad.last_vis_ms = 1000;
    e_sad.x[0] = 0.85f; e_sad.x[1] = 0.0f; e_sad.x[2] = 0.01f;
    e_sad.armor_yaw_rad = 3.14159265f; e_sad.x[9] = 3.14159265f;
    e_sad.P[9][9] = 0.20f;
    msp.yaw_deg = 0.0f;
    float true_sad = wrap_rad_test(3.14159265f + 30.0f * 0.01745329f);
    TargetMeasurement m_sad;
    build_rotated_armor_measurement(0.85f, 0.0f, 0.01f, 0.0f, true_sad, 1.0f, &m_sad);
    for (int f = 1; f <= 150; ++f) {
        assert(target_eskf_update_vision(&e_sad, 1000 + (uint64_t)(f * 14), &msp, &m_sad) == 1);
    }
    float sad_err_deg = fabsf(wrap_rad_test(e_sad.armor_yaw_rad - true_sad)) * 57.29578f;
    assert(sad_err_deg < 5.0f);
    printf("test_10state_armor_yaw_multi_hit_drift_and_bloom_immunity PASS "
           "(bloom_err=%.2fd 12hit_err=%.2fd r=%.3fm saddle_err=%.2fd)\n",
           bloom_err_deg, drift_err_deg, r_est_final, sad_err_deg);
}

static void test_orthogonal_4pt_roll_tilt_and_altitude_anchor(void)
{
    /* 1. Real-flight Hit #4 / Hit #11 regression:
     *    With large post-impact/stale covariance P=diag(0.35,0.35,0.25) and a 6 px left-lamp
     *    horizontal roll-lag/rolling-shutter tilt (top +3 px, bot -3 px), sequential k=0..3
     *    previously teleported x from 0.85 m to 1.59 m (or -0.15 m!) and rejected the right lamp.
     *    Orthogonalized (u_c, v_c, d_u, d_v) with inverse-span linearization MUST stay < 2 cm! */
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 1.05f, 1.05f);
    e.calib_done = 1;
    e.z_arena_m = 0.78f; e.h_agl_m = 0.78f;
    e.tof_initialized = 1; e.tof_valid = 1;
    e.target_locked = 1; e.target_anchored = 1;
    e.vis_updates = 25; e.last_vis_ms = 2000;
    e.x[0] = 0.80f; e.x[1] = 0.0f; e.x[2] = 0.27f;
    e.armor_yaw_rad = 3.14159265f; e.x[9] = 3.14159265f;
    e.P[0][0] = 0.35f; e.P[1][1] = 0.35f; e.P[2][2] = 0.25f;

    MspClient msp;
    memset(&msp, 0, sizeof(msp));
    msp.attitude_valid = 1;
    msp.pitch_deg = 14.0f;
    msp.rates_rad_s[0] = -1.1f;

    TargetMeasurement m;
    /* Build 4-pt measurement at true p_rel=[0.80, 0.0, 0.27], pitch=+14 deg */
    build_rotated_armor_measurement(0.80f, 0.0f, 0.27f, 0.0f, 3.14159265f, 1.0f, &m);
    /* Inject pitch=+14 deg camera-frame projection manually via existing helper?
     * Even cleaner: test at pitch=0 with p_rel=[0.80, 0.0, 0.27] AND inject +-3 px L-lamp tilt! */
    msp.pitch_deg = 0.0f;
    m.pts_norm[0][0] += 3.0f / CAMERA_FX;
    m.pts_norm[1][0] -= 3.0f / CAMERA_FX;
    assert(target_eskf_update_vision(&e, 2014, &msp, &m) == 1);
    float err_roll = sqrtf((e.x[0] - 0.80f) * (e.x[0] - 0.80f) +
                           e.x[1] * e.x[1] +
                           (e.x[2] - 0.27f) * (e.x[2] - 0.27f));
    assert(err_roll < 0.02f);

    /* 2. Exact inverse-span 1-step convergence from +45% far and -40% close initial range */
    TargetEskf e_far = e;
    e_far.x[0] = 0.80f * 1.45f; e_far.x[1] = 0.0f; e_far.x[2] = 0.27f * 1.45f;
    e_far.P[0][0] = 0.35f; e_far.P[1][1] = 0.35f; e_far.P[2][2] = 0.25f;
    TargetMeasurement m_clean;
    build_rotated_armor_measurement(0.80f, 0.0f, 0.27f, 0.0f, 3.14159265f, 1.0f, &m_clean);
    assert(target_eskf_update_vision(&e_far, 2028, &msp, &m_clean) == 1);
    assert(fabsf(e_far.x[0] - 0.80f) < 0.03f);

    TargetEskf e_near = e;
    e_near.x[0] = 0.80f * 0.60f; e_near.x[1] = 0.0f; e_near.x[2] = 0.27f * 0.60f;
    e_near.P[0][0] = 0.35f; e_near.P[1][1] = 0.35f; e_near.P[2][2] = 0.25f;
    assert(target_eskf_update_vision(&e_near, 2028, &msp, &m_clean) == 1);
    assert(fabsf(e_near.x[0] - 0.80f) < 0.03f);

    /* 3. Blind-vision x[2] altitude anchor & open-floor terrain_z_m immunity:
     *    When ToF rises to 1.45 m with NO vision for 2 s, x[2] MUST track (1.05 - 1.45) = -0.40 m
     *    (never staying at 0.00 and causing a runaway climb!), and terrain_z_m MUST stay 0.0! */
    TargetEskf e_alt;
    target_eskf_init(&e_alt, 0.0f, 1.05f, 1.05f);
    e_alt.calib_done = 1;
    e_alt.z_arena_m = 1.45f; e_alt.h_agl_m = 1.45f;
    e_alt.tof_initialized = 1; e_alt.tof_valid = 1;
    e_alt.prev_raw_tof_m = 1.45f; e_alt.has_prev_raw_tof = 1;
    e_alt.target_locked = 1; e_alt.target_anchored = 1;
    e_alt.last_vis_ms = 1000;
    e_alt.x[0] = 0.90f; e_alt.x[1] = 0.0f; e_alt.x[2] = 0.02f; /* drifted open-loop! */
    e_alt.armor_yaw_rad = 3.14159265f; e_alt.x[9] = 3.14159265f;
    Mtf02Sample mtf;
    memset(&mtf, 0, sizeof(mtf));
    mtf.range_valid = 1; mtf.range_quality = 100; mtf.distance_mm = 1450;
    for (int i = 1; i <= 100; ++i) {
        uint64_t t = 2000 + (uint64_t)(i * 20);
        mtf.range_received_ms = t;
        target_eskf_predict_and_fuse_sensors(&e_alt, t, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
    }
    assert(e_alt.terrain_z_m < 0.01f);
    assert(fabsf(e_alt.x[2] - (1.05f - 1.45f)) < 0.04f);

    printf("test_orthogonal_4pt_roll_tilt_and_altitude_anchor PASS "
           "(roll_err=%.1fmm far_x=%.3f near_x=%.3f blind_rz=%.3f)\n",
           err_roll * 1000.0f, e_far.x[0], e_near.x[0], e_alt.x[2]);
}

static void test_post_impact_descent_no_terrain_ratchet_and_low_agl_recovery(void)
{
    /* 1. Reproduce real Hit-4 runaway terrain ratchet (drone-flight.jsonl t=64.42..65.81s):
     *    414 ms after impact, dynamics over-predict thrust (T=1.20 N -> positive predicted vz),
     *    while the real drone is descending at -0.90 m/s (ToF drops 18 mm/20ms from 0.85 -> 0.31 m).
     *    terrain_z_m MUST NOT ratchet upward; z_arena_m and vz_m_s MUST track the real descent! */
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 0.033f, 1.05f);
    e.calib_done = 1;
    e.z_arena_m = 0.86f;
    e.h_agl_m = 0.85f;
    e.terrain_z_m = 0.01f;
    e.prev_raw_tof_m = 0.85f;
    e.has_prev_raw_tof = 1;
    e.tof_initialized = 1;
    e.tof_valid = 1;
    e.last_tof_ms = 64815;
    e.last_ms = 64815;
    e.last_impact_ms = 64421;
    e.target_locked = 1;
    e.target_anchored = 1;
    e.x[0] = 0.30f; e.x[1] = 0.0f; e.x[2] = 0.19f;
    e.x[3] = -0.60f; e.x[4] = 0.40f; e.x[5] = 0.05f;
    e.vz_m_s = 0.05f;
    e.ego_pos[0] = 21.5f;

    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.roll_deg = 4.0f;
    msp.pitch_deg = -10.0f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1;
    mtf.range_quality = 100;

    float true_h = 0.85f;
    for (int k = 1; k <= 30; ++k) {
        uint64_t ms = 64815 + (uint64_t)(k * 20);
        true_h -= 0.018f; /* -0.90 m/s real descent */
        mtf.distance_mm = (int32_t)lroundf((true_h / (cosf(4.0f * 0.0174533f) * cosf(-10.0f * 0.0174533f))) * 1000.0f);
        mtf.range_received_ms = ms;
        /* Over-optimistic model thrust (> mg) that previously drove vz > 0 and triggered the ratchet */
        target_eskf_push_thrust(&e, 1.18f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e, ms, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
    }
    assert(e.terrain_z_m < 0.05f);
    assert(fabsf(e.z_arena_m - true_h) < 0.12f);
    assert(e.vz_m_s < -0.45f);

    /* 2. Low-AGL terrain desync recovery: if airborne off-pad with raw_h=0.04 m and corrupted
     *    terrain_z_m=1.07 m, terrain_z_m MUST decay rapidly instead of deadlocking on the floor! */
    TargetEskf e_low;
    target_eskf_init(&e_low, 0.0f, 0.033f, 1.05f);
    e_low.calib_done = 1;
    e_low.z_arena_m = 1.11f;
    e_low.h_agl_m = 0.04f;
    e_low.terrain_z_m = 1.07f;
    e_low.prev_raw_tof_m = 0.04f;
    e_low.has_prev_raw_tof = 1;
    e_low.tof_initialized = 1;
    e_low.tof_valid = 1;
    e_low.last_tof_ms = 66000;
    e_low.ego_pos[0] = 21.0f;
    msp.roll_deg = 0.0f;
    msp.pitch_deg = 0.0f;
    mtf.distance_mm = 40;
    for (int k = 1; k <= 25; ++k) {
        uint64_t ms = 66000 + (uint64_t)(k * 20);
        mtf.range_received_ms = ms;
        target_eskf_push_thrust(&e_low, HARDWARE_MASS_KG * 9.81f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e_low, ms, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
    }
    assert(e_low.terrain_z_m < 0.02f);
    assert(e_low.z_arena_m < 0.12f);

    /* 3. Elevated launch pad (Pad 2 at 1.672 m) liftoff at raw_h=0.10 m on pad MUST preserve terrain_z_m! */
    TargetEskf e_pad;
    target_eskf_init(&e_pad, 0.0f, 1.672f, 1.06f);
    e_pad.calib_done = 1;
    e_pad.z_arena_m = 1.772f;
    e_pad.h_agl_m = 0.10f;
    e_pad.terrain_z_m = 1.672f;
    e_pad.prev_raw_tof_m = 0.10f;
    e_pad.has_prev_raw_tof = 1;
    e_pad.tof_initialized = 1;
    e_pad.tof_valid = 1;
    e_pad.last_tof_ms = 1000;
    mtf.distance_mm = 100;
    for (int k = 1; k <= 10; ++k) {
        uint64_t ms = 1000 + (uint64_t)(k * 20);
        mtf.range_received_ms = ms;
        target_eskf_push_thrust(&e_pad, HARDWARE_MASS_KG * 9.81f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e_pad, ms, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
    }
    assert(e_pad.terrain_z_m > 1.60f);

    printf("test_post_impact_descent_no_terrain_ratchet_and_low_agl_recovery PASS "
           "(tz=%.3f z=%.3f vz=%.2f low_tz=%.3f pad_tz=%.3f)\n",
           e.terrain_z_m, e.z_arena_m, e.vz_m_s, e_low.terrain_z_m, e_pad.terrain_z_m);
}

static void test_green_continuity_and_tof_step_off_vz_safety(void)
{
    /* 1. Competing green beacon ping-pong immunity (Bug #006):
     *    Lock onto a straight-ahead green beacon, then inject intermittent +14 deg and -20 deg
     *    outlier spikes (mimicking 100..586 px jumps in drone-flight.jsonl t=49..55s).
     *    green_yaw_rad MUST remain locked near 0 and green_yaw_rate_rad_s MUST stay quiet (< 0.15 rad/s)!
     *    Then feed 6 consistent frames at +15 deg -> MUST cleanly switch with zero rate spike! */
    TargetEskf eg;
    target_eskf_init(&eg, 0.0f, 0.033f, 1.05f);
    eg.calib_done = 1;
    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;

    TargetMeasurement mg_main = {0};
    mg_main.green_valid = 1;
    mg_main.green_norm[0] = 0.0f;
    mg_main.green_norm[1] = 0.0f;
    mg_main.green_area_px = 180.0f;

    TargetMeasurement mg_spike = mg_main;
    mg_spike.green_norm[0] = 0.28f; /* ~15.6 deg right jump */

    uint64_t ms = 1000;
    for (int k = 0; k < 5; ++k) {
        ms += 14;
        target_eskf_update_vision(&eg, ms, &msp, &mg_main);
    }
    assert(eg.green_locked == 1);
    assert(fabsf(eg.green_yaw_rad) < 0.03f);

    /* Alternate main + 1..2 frame outlier spikes */
    for (int k = 0; k < 20; ++k) {
        ms += 14;
        const TargetMeasurement *m = (k % 3 == 1) ? &mg_spike : &mg_main;
        target_eskf_update_vision(&eg, ms, &msp, m);
        assert(fabsf(eg.green_yaw_rad) < 0.05f);
        assert(fabsf(eg.green_yaw_rate_rad_s) < 0.15f);
    }

    /* Brief competing cluster (8 frames < 18) must NOT hijack the locked forward beacon (Bug #009),
     * then persisting for 18 consistent frames switches cleanly without a rate spike. */
    for (int k = 0; k < 8; ++k) {
        ms += 14;
        target_eskf_update_vision(&eg, ms, &msp, &mg_spike);
    }
    assert(fabsf(eg.green_yaw_rad) < 0.05f);
    for (int k = 0; k < 10; ++k) {
        ms += 14;
        target_eskf_update_vision(&eg, ms, &msp, &mg_spike);
    }
    assert(eg.green_yaw_rad < -0.18f); /* camera +X is body right = -Y FLU -> negative yaw */
    assert(fabsf(eg.green_yaw_rate_rad_s) < 0.10f);

    /* 2. Hit 9 / Hit 10 ToF plinth step-off while descending (Bug #007):
     *    Drone falls over target stand at roll=20.1 deg (tof 729 -> 294 -> 301 -> 335 mm,
     *    raw_h=0.276 < 0.28 m pulling z_arena_m down), then steps back over open floor while
     *    STILL descending at -2.0 m/s (tof 569 -> 520 -> 479 -> 440 -> 403 -> 364 -> 323 mm).
     *    vz_m_s MUST stay strictly negative (< -0.50 m/s) — NEVER pump to +0.93/+1.83 m/s! */
    TargetEskf ef;
    target_eskf_init(&ef, 0.0f, 0.033f, 1.05f);
    ef.calib_done = 1;
    ef.z_arena_m = 0.70f;
    ef.h_agl_m = 0.70f;
    ef.terrain_z_m = 0.0f;
    ef.prev_raw_tof_m = 0.70f;
    ef.has_prev_raw_tof = 1;
    ef.tof_initialized = 1;
    ef.tof_valid = 1;
    ef.last_tof_ms = 93430;
    ef.last_ms = 93430;
    ef.last_impact_ms = 92945;
    ef.target_locked = 1;
    ef.target_anchored = 1;
    ef.vz_m_s = -1.55f;
    ef.x[5] = -1.55f;
    ef.ego_pos[0] = 18.4f;
    msp.roll_deg = 20.1f;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1;
    mtf.range_quality = 100;
    const int32_t seq_mm[] = {294, 301, 335, 569, 520, 479, 440, 403, 364, 323};
    uint64_t t_ms = 93430;
    float max_vz_after_step = -10.0f;
    for (int i = 0; i < (int)(sizeof(seq_mm) / sizeof(seq_mm[0])); ++i) {
        t_ms += 20;
        if (i >= 3) msp.roll_deg = 10.0f;
        mtf.distance_mm = seq_mm[i];
        mtf.range_received_ms = t_ms;
        target_eskf_push_thrust(&ef, 1.55f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&ef, t_ms, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
        if (i >= 3 && ef.vz_m_s > max_vz_after_step) max_vz_after_step = ef.vz_m_s;
    }
    assert(max_vz_after_step < -0.50f);
    assert(ef.vz_m_s < -0.80f);
    assert(fabsf(ef.z_arena_m - 0.318f) < 0.05f);

    /* 3. Continuous-fusion sign-consistency guard: z_arena_m starts 0.30 m below raw_h
     *    while raw ToF descends at -1.5 m/s -> vz_m_s MUST NOT flip positive! */
    TargetEskf ec = ef;
    msp.roll_deg = 0.0f;
    ec.z_arena_m = 0.25f;
    ec.terrain_z_m = 0.0f;
    ec.prev_raw_tof_m = 0.58f;
    ec.vz_m_s = -1.20f;
    ec.x[5] = -1.20f;
    ec.last_tof_ms = 95000;
    ec.last_ms = 95000;
    for (int k = 1; k <= 6; ++k) {
        uint64_t ms_k = 95000 + (uint64_t)(k * 20);
        mtf.distance_mm = 580 - k * 30; /* -1.5 m/s real descent */
        mtf.range_received_ms = ms_k;
        target_eskf_push_thrust(&ec, HARDWARE_MASS_KG * 9.81f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&ec, ms_k, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
        assert(ec.vz_m_s < -0.80f);
    }
    assert(fabsf(ec.z_arena_m - 0.400f) < 0.06f);

    printf("test_green_continuity_and_tof_step_off_vz_safety PASS "
           "(gyaw=%.3f grate=%.3f max_vz=%.2f end_vz=%.2f z=%.3f cont_vz=%.2f)\n",
           eg.green_yaw_rad, eg.green_yaw_rate_rad_s, max_vz_after_step, ef.vz_m_s, ef.z_arena_m, ec.vz_m_s);
}

static void test_barometer_fusion_arbitration_and_propwash_gating(void)
{
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 0.033f, 1.05f);
    e.calib_done = 1;

    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.baro_valid = 1;

    Mtf02Sample mtf = {0};
    mtf.range_valid = 1;
    mtf.range_quality = 100;
    mtf.distance_mm = 33;

    /* 1. Ground-idle baro zeroing (ignore ground-effect spool-up offset) */
    for (int k = 1; k <= 15; ++k) {
        uint64_t ms = (uint64_t)(k * 50);
        msp.baro_alt_m = -1.02f;
        msp.baro_vario_m_s = 0.0f;
        msp.last_baro_ms = ms;
        mtf.range_received_ms = ms;
        target_eskf_push_thrust(&e, 0.0f, 0.050f);
        target_eskf_predict_and_fuse_sensors(&e, ms, 0.050f, &msp, &mtf, 8, 0.0f, 0, 0);
    }
    assert(e.baro_zero_valid && fabsf(e.baro_zero_m + 1.02f) < 0.01f);
    /* Ground-effect spool-up surge (-1.85 m while motors high on ground) must NOT corrupt zero */
    msp.baro_alt_m = -1.85f;
    msp.last_baro_ms = 800;
    mtf.range_received_ms = 800;
    target_eskf_push_thrust(&e, HARDWARE_MASS_KG * 9.81f * 0.6f, 0.050f);
    target_eskf_predict_and_fuse_sensors(&e, 800, 0.050f, &msp, &mtf, 8, 0.0f, 1, 0);
    assert(fabsf(e.baro_zero_m + 1.02f) < 0.01f);

    /* 2. Airborne steady hover at z = 1.00 m with +1.40 m unfoamed propwash DC offset:
     *    baro_bias_m must converge to +1.40 m and lock baro_z_m within ~10 cm of z_arena_m! */
    float mg = HARDWARE_MASS_KG * 9.81f;
    e.z_arena_m = 1.00f; e.h_agl_m = 1.00f; e.prev_raw_tof_m = 1.00f;
    e.tof_initialized = 1; e.tof_valid = 1;
    e.ego_pos[0] = 5.0f;
    mtf.distance_mm = 1000;
    for (int k = 1; k <= 120; ++k) {
        uint64_t ms = 1000 + (uint64_t)(k * 20);
        mtf.range_received_ms = ms;
        if (k % 2 == 0) {
            /* Raw baro reads zero (-1.02) + true_climb (0.967) + propwash (+1.40) = +1.347 m */
            msp.baro_alt_m = -1.02f + (1.00f - 0.033f) + 1.40f;
            msp.baro_vario_m_s = 0.0f;
            msp.last_baro_ms = ms;
        }
        target_eskf_push_thrust(&e, mg, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e, ms, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
    }
    assert(e.baro_bias_locked == 1);
    assert(fabsf(e.baro_bias_m - 1.40f) < 0.15f);
    assert(fabsf(e.baro_z_m - 1.00f) < 0.10f);

    /* 3. Real descent vs raised plinth arbitration:
     *    3a) Sudden real descent (ToF drops 1.00 -> 0.85 m AND baro drops by -0.15 m):
     *        baro MUST VETO hard_cliff_up so terrain_z_m stays 0 and z_arena_m tracks descent! */
    TargetEskf e_desc = e;
    e_desc.vz_m_s = 0.0f;
    msp.baro_alt_m = -1.02f + (0.85f - 0.033f) + 1.40f;
    msp.baro_vario_m_s = -0.80f;
    msp.last_baro_ms = 3420;
    mtf.distance_mm = 850;
    mtf.range_received_ms = 3420;
    target_eskf_push_thrust(&e_desc, mg, 0.020f);
    target_eskf_predict_and_fuse_sensors(&e_desc, 3420, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
    assert(e_desc.baro_veto_count >= 1);
    assert(e_desc.terrain_z_m < 0.02f);

    /*    3b) Real raised Base plinth (ToF drops 1.00 -> 0.72 m while baro stays flat at 1.00 m):
     *        baro confirms terrain step -> terrain_z_m absorbs +0.28 m! */
    TargetEskf e_plinth = e;
    msp.baro_alt_m = -1.02f + (1.00f - 0.033f) + 1.40f;
    msp.baro_vario_m_s = 0.0f;
    msp.last_baro_ms = 3420;
    mtf.distance_mm = 720;
    mtf.range_received_ms = 3420;
    target_eskf_push_thrust(&e_plinth, mg, 0.020f);
    target_eskf_predict_and_fuse_sensors(&e_plinth, 3420, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
    assert(e_plinth.terrain_z_m > 0.24f && e_plinth.terrain_z_m < 0.32f);
    assert(fabsf(e_plinth.z_arena_m - 1.00f) < 0.06f);

    /* 4. Throttle-punch propwash suction spike rejection (+1.3 m baro spike during punch) */
    TargetEskf e_punch = e;
    for (int k = 1; k <= 5; ++k) {
        uint64_t ms = 3400 + (uint64_t)(k * 20);
        msp.baro_alt_m = -1.02f + (1.00f - 0.033f) + 1.40f + 1.30f; /* +1.3 m suction spike */
        msp.baro_vario_m_s = 3.5f;
        msp.last_baro_ms = ms;
        mtf.distance_mm = 1000;
        mtf.range_received_ms = ms;
        target_eskf_push_thrust(&e_punch, mg * 1.9f, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e_punch, ms, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
    }
    assert(fabsf(e_punch.baro_z_m - 1.00f) < 0.25f);
    assert(fabsf(e_punch.z_arena_m - 1.00f) < 0.08f);

    /* 5. Weak-ToF backup: ToF disappears while drone climbs to 1.45 m -> baro tracks cleanly! */
    TargetEskf e_notof = e;
    e_notof.tof_valid = 0;
    e_notof.last_tof_ms = 1000;
    for (int k = 1; k <= 50; ++k) {
        uint64_t ms = 4000 + (uint64_t)(k * 20);
        msp.baro_alt_m = -1.02f + (1.45f - 0.033f) + 1.40f;
        msp.baro_vario_m_s = 0.0f;
        msp.last_baro_ms = ms;
        target_eskf_push_thrust(&e_notof, mg, 0.020f);
        target_eskf_predict_and_fuse_sensors(&e_notof, ms, 0.020f, &msp, NULL, 8, 0.0f, 1, 1);
    }
    assert(fabsf(e_notof.z_arena_m - 1.45f) < 0.12f);

    printf("test_barometer_fusion_arbitration_and_propwash_gating PASS "
           "(zero=%.2f bias=%.2f veto=%u plinth_tz=%.2f punch_bz=%.2f notof_z=%.2f)\n",
           e.baro_zero_m, e.baro_bias_m, e_desc.baro_veto_count,
           e_plinth.terrain_z_m, e_punch.baro_z_m, e_notof.z_arena_m);
}

static void test_v2_inverted_camera_and_mtf_lever_arm(void)
{
    /* 1. Camera 180-deg inverted mount: target physically right & above optical axis
     *    appears at raw sensor bottom-left (px < cx, py > cy). After camera_build_target_measurement,
     *    center_norm, green_norm, 4 ordered lamp endpoints and policy uv MUST all agree! */
    CameraModel cm;
    memset(&cm, 0, sizeof(cm));
    cm.width = 1152; cm.height = 320;
    cm.fx = 876.383702f; cm.fy = 437.376826f;
    cm.cx = 577.008449f; cm.cy = 159.533304f;

    VisionDetection d;
    memset(&d, 0, sizeof(d));
    d.valid = 1;
    d.lamp_pair = VISION_LAMP_PAIR;
    d.lamp_length_px = 30.0f;
    /* Place two vertical lamp quads around raw (px=420 < cx, py=210 > cy) */
    float lx0 = 380.0f, lx1 = 460.0f, ly_top = 195.0f, ly_bot = 225.0f;
    float q0[8] = {lx0 - 2, ly_top, lx0 - 2, ly_bot, lx0 + 2, ly_bot, lx0 + 2, ly_top};
    float q1[8] = {lx1 - 2, ly_top, lx1 - 2, ly_bot, lx1 + 2, ly_bot, lx1 + 2, ly_top};
    memcpy(d.lamp_quads, q0, sizeof(q0));
    memcpy(d.lamp_quads + 8, q1, sizeof(q1));
    d.lamp_centers[0] = lx0; d.lamp_centers[1] = 210.0f;
    d.lamp_centers[2] = lx1; d.lamp_centers[3] = 210.0f;
    d.green_valid = 1; d.green_cx = 420.0f; d.green_cy = 230.0f; d.green_area = 24;

    TargetMeasurement tm;
    assert(camera_build_target_measurement(&cm, &d, 0.056f, 0.135f, 1000.0, 0.0f, &tm) == 0);
    assert(tm.valid && tm.green_valid);
#if CAMERA_SENSOR_ROLL_DEG == 180
    assert(tm.center_norm[0] > 0.10f && tm.center_norm[1] < -0.05f);
    assert(tm.green_norm[0] > 0.10f && tm.green_norm[1] < -0.10f);
    assert(tm.uv[0] > 0.10f && tm.uv[1] > 0.10f);
#else
    assert(tm.center_norm[0] < -0.10f && tm.center_norm[1] > 0.05f);
    assert(tm.green_norm[0] < -0.10f && tm.green_norm[1] > 0.10f);
    assert(tm.uv[0] < -0.10f && tm.uv[1] < -0.10f);
#endif
    /* Ordered upright 4-pt endpoints: L-top left of R-top, top above bot */
    assert(tm.pts_norm[0][0] < tm.pts_norm[2][0]);
    assert(tm.pts_norm[0][1] < tm.pts_norm[1][1]);
    assert(tm.pts_norm[2][1] < tm.pts_norm[3][1]);

    /* 2. MTF02P longitudinal lever-arm compensation (V2: -5 cm aft of COM):
     *    a) Pitch nose-down +20 deg raises aft sensor by -R_wb[6]*(-0.05) = +1.71 cm;
     *       COM AGL must recover 1.000 m from raw 1082 mm ToF reading.
     *    b) Pure in-place CCW yaw at wz=+2.5 rad/s sweeps aft sensor right at -0.125 m/s;
     *       lever-arm subtraction must cancel phantom lateral flow velocity to ~0 m/s! */
    TargetEskf e;
    target_eskf_init(&e, 0.0f, 1.00f, 1.05f);
    e.calib_done = 1;
    MspClient msp;
    memset(&msp, 0, sizeof(msp));
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.pitch_deg = 20.0f;
    float cos20 = cosf(20.0f * 0.0174532925f);
    float sin20 = sinf(20.0f * 0.0174532925f);
    float h_sensor_true = 1.00f + (-sin20) * MTF02_OFFSET_X_M;
    Mtf02Sample mtf;
    memset(&mtf, 0, sizeof(mtf));
    mtf.range_valid = 1; mtf.range_quality = 255;
    mtf.distance_mm = (int32_t)lroundf((h_sensor_true / cos20) * 1000.0f);
    mtf.range_received_ms = 1000;
    target_eskf_predict_and_fuse_sensors(&e, 1000, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
    assert(fabsf(e.h_agl_m - 1.00f) < 0.003f);

    /* Pure CCW yaw lever-arm cancellation at level hover h=1.00 m */
    msp.pitch_deg = 0.0f;
    msp.rates_rad_s[2] = 2.5f;
    mtf.distance_mm = 1000;
    mtf.valid = 1; mtf.flow_quality = 100;
    mtf.flow_delta_ms = 20; mtf.flow_delta_us = 20000;
    /* In alignment=8 (X'=-Y, Y'=-X), fx_b = -flow_rate_y_rad_s = (wz * MTF02_OFFSET_X_M) / h */
    float expected_v_left_sensor = msp.rates_rad_s[2] * MTF02_OFFSET_X_M;
    mtf.flow_rate_x_rad_s = 0.0f;
    mtf.flow_rate_y_rad_s = -expected_v_left_sensor / 1.00f;
    for (int k = 1; k <= 10; ++k) {
        uint64_t t = 1000 + (uint64_t)(k * 20);
        mtf.range_received_ms = t;
        mtf.received_ms = t;
        mtf.received_us = t * 1000ULL;
        target_eskf_predict_and_fuse_sensors(&e, t, 0.020f, &msp, &mtf, 8, 0.0f, 1, 1);
    }
    assert(e.flow_vel_valid);
    assert(fabsf(e.flow_vel[1]) < 0.01f);

    printf("test_v2_inverted_camera_and_mtf_lever_arm PASS "
           "(roll=%d cx=%.3f uvx=%.3f h_com=%.3f yaw_vy=%.4f)\n",
           CAMERA_SENSOR_ROLL_DEG, tm.center_norm[0], tm.uv[0], e.h_agl_m, e.flow_vel[1]);
}

static void test_noflow_uncalibrated_accel_and_ground_takeoff_safety(void)
{
    /* 1. Reproduce Bug #008 Episodes #4/#5/#7: airborne_start without static preflight
     *    acc_bias_g calibration (acc_calib_done == 0) + dark floor flow_quality == 0 +
     *    0.25 g uncalibrated horizontal accel bias. 3B MUST NOT pump +-3.5 m/s phantom velocity! */
    TargetEskf e_air;
    target_eskf_init(&e_air, 0.0f, 1.05f, 1.05f);
    e_air.calib_done = 1;
    assert(!e_air.acc_calib_done);

    MspClient msp;
    memset(&msp, 0, sizeof(msp));
    msp.attitude_valid = 1; msp.imu_valid = 1; msp.mission_supported = 1;
    msp.mission_accel_g[0] = -0.25f;
    msp.mission_accel_g[1] = 0.25f;
    msp.mission_accel_g[2] = 1.00f;

    Mtf02Sample mtf;
    memset(&mtf, 0, sizeof(mtf));
    mtf.range_valid = 1; mtf.range_quality = 255; mtf.distance_mm = 1050;
    mtf.valid = 1; mtf.flow_quality = 0; /* dark floor dropout */

    const float mg = HARDWARE_MASS_KG * 9.81f;
    for (int k = 1; k <= 50; ++k) {
        uint64_t t = 1000 + (uint64_t)(k * 14);
        msp.last_mission_ms = t;
        mtf.range_received_ms = t;
        mtf.received_ms = t;
        target_eskf_push_thrust(&e_air, mg, 0.014f);
        target_eskf_predict_and_fuse_sensors(&e_air, t, 0.014f, &msp, &mtf, 8, 0.0f, 1, 1);
    }
    assert(fabsf(e_air.vel_body_fwd) < 0.20f);
    assert(fabsf(e_air.vel_body_left) < 0.20f);

    /* 2. Reproduce Bug #008 Episode #11: ground takeoff spool-up (tof=20 mm < 0.18 m),
     *    even if acc_calib_done == 1, tilted 7 deg on floor with 0.30 g contact/spool accel
     *    MUST NOT pump vl to -1.71..-3.96 m/s before liftoff! */
    TargetEskf e_gnd;
    target_eskf_init(&e_gnd, 0.0f, 0.02f, 1.05f);
    e_gnd.calib_done = 1;
    e_gnd.acc_calib_done = 1;
    msp.roll_deg = 7.3f;
    msp.mission_accel_g[0] = -0.10f;
    msp.mission_accel_g[1] = 0.30f;
    mtf.distance_mm = 20;
    for (int k = 1; k <= 30; ++k) {
        uint64_t t = 2000 + (uint64_t)(k * 14);
        msp.last_mission_ms = t;
        mtf.range_received_ms = t;
        mtf.received_ms = t;
        target_eskf_push_thrust(&e_gnd, 1.45f * mg, 0.014f);
        target_eskf_predict_and_fuse_sensors(&e_gnd, t, 0.014f, &msp, &mtf, 8, 0.0f, 1, 1);
    }
    assert(fabsf(e_gnd.vel_body_fwd) < 0.20f);
    assert(fabsf(e_gnd.vel_body_left) < 0.30f);

    /* 3. Reproduce Bug #009 (v2_flight_2a Ep #1/#3): sustained forward pitch (+18 deg) at
     *    yaw +22 deg with dark-floor flow_quality == 0 MUST NOT pump forward thrust into
     *    phantom world accel bias b_a (x[6..7]) via P[6..7][3..4] cross-covariance! */
    TargetEskf e_fwd;
    target_eskf_init(&e_fwd, 0.0f, 0.033f, 1.05f);
    e_fwd.calib_done = 1;
    e_fwd.acc_calib_done = 1;
    e_fwd.z_arena_m = 1.00f;
    e_fwd.h_agl_m = 1.00f;
    e_fwd.tof_initialized = 1;
    e_fwd.tof_valid = 1;
    msp.roll_deg = 0.0f;
    msp.pitch_deg = 18.0f;
    msp.yaw_deg = 22.0f;
    msp.mission_accel_g[0] = -0.05f;
    msp.mission_accel_g[1] = 0.0f;
    msp.mission_accel_g[2] = 1.05f;
    mtf.distance_mm = 1050;
    mtf.flow_quality = 0;
    for (int k = 1; k <= 100; ++k) {
        uint64_t t = 3000 + (uint64_t)(k * 14);
        msp.last_mission_ms = t;
        mtf.range_received_ms = t;
        mtf.received_ms = t;
        target_eskf_push_thrust(&e_fwd, mg / cosf(18.0f * 0.01745329f), 0.014f);
        target_eskf_predict_and_fuse_sensors(&e_fwd, t, 0.014f, &msp, &mtf, 8, 0.0f, 1, 1);
    }
    assert(fabsf(e_fwd.x[6]) < 0.02f);
    assert(fabsf(e_fwd.x[7]) < 0.02f);

    printf("test_noflow_uncalibrated_accel_and_ground_takeoff_safety PASS "
           "(air_v=[%.3f,%.3f] gnd_v=[%.3f,%.3f] noflow_ba=[%.4f,%.4f])\n",
           e_air.vel_body_fwd, e_air.vel_body_left,
           e_gnd.vel_body_fwd, e_gnd.vel_body_left,
           e_fwd.x[6], e_fwd.x[7]);
}

static void test_rotating_outpost_tracker_and_height_layout(void)
{
    MspClient msp = {0};
    msp.attitude_valid = 1;
    msp.imu_valid = 1;
    msp.mission_supported = 1;
    msp.mission_accel_g[2] = 1.0f;

    /* 1. CCW (+0.8*pi rad/s) rotating outpost with 3 stepped plates {1.357, 1.456, 1.555} m */
    const float true_ax = 1.268f, true_ay = 0.040f;
    const float ego_z = 1.38f;
    const float plate_z_ccw[3] = {1.357f, 1.456f, 1.555f};
    const float phi0_ccw = 2.40f;

    TargetEskf e;
    target_eskf_init(&e, 0.0f, 0.033f, 1.46f);
    target_eskf_set_outpost_mode(&e, 1);
    e.calib_done = 1;
    e.tof_initialized = 1;
    e.tof_valid = 1;
    e.z_arena_m = ego_z;
    e.h_agl_m = ego_z;

    for (int step = 0; step <= 135; ++step) {
        uint64_t ms = 1000ULL + (uint64_t)(step * 20);
        double t_s = (double)(ms - 28ULL) * 0.001;
        /* Pick the plate most directly facing the drone at (0, 0) (psi_out ~ pi) */
        int vis_k = -1;
        float best_cos = 0.72f;
        float vis_ang = 0.0f;
        for (int k = 0; k < 3; ++k) {
            float ang = phi0_ccw + OUTPOST_OMEGA_MAG_RAD_S * (float)t_s + (float)k * OUTPOST_PLATE_STEP_RAD;
            float c = cosf(ang - 3.14159265f);
            if (c > best_cos) { best_cos = c; vis_k = k; vis_ang = ang; }
        }
        if (vis_k >= 0) {
            float px = true_ax + OUTPOST_RADIUS_M * cosf(vis_ang);
            float py = true_ay + OUTPOST_RADIUS_M * sinf(vis_ang);
            float pz = plate_z_ccw[vis_k] - ego_z;
            TargetMeasurement m;
            build_synthetic_measurement(px, py, pz, VISION_LAMP_PAIR, &m);
            /* Exact camera-to-armor slant range (build_synthetic_measurement uses body-to-armor) */
            float dx_c = px - CAMERA_OFFSET_X_M, dy_c = py, dz_c = pz - CAMERA_OFFSET_Z_M;
            m.range_m = sqrtf(dx_c * dx_c + dy_c * dy_c + dz_c * dz_c);
            m.t_exp_ms = (double)(ms - 28ULL);
            /* Attach the Outpost's own top green guide beacon (~23 cm above armor):
             * MUST track green_locked cleanly without rejecting stepped low/mid/high plates! */
            m.green_valid = 1;
            m.green_norm[0] = m.center_norm[0];
            m.green_norm[1] = m.center_norm[1] - 0.16f;
            m.green_area_px = 120.0f;
            int acc = target_eskf_update_vision(&e, ms, &msp, &m);
            assert(acc == 1);
            assert(e.green_locked == 1);
            /* Verify P[0..2] off-diagonal cross-covariances stay zeroed (positive-definite) */
            for (int r = 0; r < 3; ++r) {
                assert(e.P[r][r] > 0.0f);
                for (int c = 3; c < ESKF_DIM; ++c) {
                    assert(e.P[r][c] == 0.0f && e.P[c][r] == 0.0f);
                }
            }
        }
    }
    assert(e.outpost.omega_sign == 1);
    assert(e.outpost.stationary == 0);
    assert(e.outpost.locked == 1);
    assert(e.outpost.layout_complete == 1);
    assert(fabsf(e.outpost.axis_xy[0] - true_ax) < 0.03f);
    assert(fabsf(e.outpost.axis_xy[1] - true_ay) < 0.03f);
    assert(e.outpost.fit_rms_m < 0.025f);
    /* Verify stepped Z heights match the 3 distinct true heights within 1.5 cm */
    int matched_mask = 0;
    for (int k = 0; k < 3; ++k) {
        for (int j = 0; j < 3; ++j) {
            if (fabsf(e.outpost.plate_z[k] - plate_z_ccw[j]) < 0.015f)
                matched_mask |= (1 << j);
        }
    }
    assert(matched_mask == 7);
    int ic_plate = -1;
    float ic_tgo = 0.0f, ic_z = 0.0f;
    assert(target_eskf_outpost_next_intercept(&e, 3700ULL, 0.0f, 0.55f, &ic_plate, &ic_tgo, &ic_z) == 1);
    assert(ic_plate >= 0 && ic_plate <= 2 && ic_tgo >= 0.55f && ic_tgo < 3.2f);
    assert(ic_z >= 1.33f && ic_z <= 1.58f);

    /* Post-impact persistence & fast 4-frame local re-anchor with +6 deg yaw shock & 10 cm ego shift */
    {
        float saved_z[3] = {e.outpost.plate_z[0], e.outpost.plate_z[1], e.outpost.plate_z[2]};
        assert(e.outpost.has_prior_lock == 1 && e.outpost.layout_confirmed == 1);
        e.last_ms = 3720ULL;
        target_eskf_on_impact(&e, 0.0f);
        assert(e.outpost.omega_sign == 1);
        assert(e.outpost.has_prior_lock == 1);
        assert(e.outpost.layout_complete == 1 && e.outpost.layout_confirmed == 1);
        assert(e.outpost.locked == 0 && e.outpost.obs_count == 0);
        /* Simulate post-bounce ego_pos shift (-0.10, +0.04) and +6 deg apparent phase shift */
        e.ego_pos[0] = -0.10f;
        e.ego_pos[1] = 0.04f;
        int re_frames = 0;
        for (int step = 0; step < 60 && !e.outpost.locked; ++step) {
            uint64_t ms = 4350ULL + (uint64_t)(step * 22);
            double t_s = (double)(ms - 28ULL) * 0.001;
            int vis_k = -1;
            float best_cos = 0.72f, vis_ang = 0.0f;
            for (int k = 0; k < 3; ++k) {
                float ang = phi0_ccw + 0.105f + OUTPOST_OMEGA_MAG_RAD_S * (float)t_s + (float)k * OUTPOST_PLATE_STEP_RAD;
                float c = cosf(ang - 3.14159265f);
                if (c > best_cos) { best_cos = c; vis_k = k; vis_ang = ang; }
            }
            if (vis_k >= 0) {
                float px_rel = (true_ax - e.ego_pos[0]) + OUTPOST_RADIUS_M * cosf(vis_ang);
                float py_rel = (true_ay - e.ego_pos[1]) + OUTPOST_RADIUS_M * sinf(vis_ang);
                float pz_rel = plate_z_ccw[vis_k] - ego_z;
                TargetMeasurement m;
                build_synthetic_measurement(px_rel, py_rel, pz_rel, VISION_LAMP_PAIR, &m);
                float dx_c = px_rel - CAMERA_OFFSET_X_M, dy_c = py_rel, dz_c = pz_rel - CAMERA_OFFSET_Z_M;
                m.range_m = sqrtf(dx_c * dx_c + dy_c * dy_c + dz_c * dz_c);
                m.t_exp_ms = (double)(ms - 28ULL);
                assert(target_eskf_update_vision(&e, ms, &msp, &m) == 1);
                ++re_frames;
            }
        }
        assert(e.outpost.locked == 1 && re_frames <= 8);
        assert(fabsf(e.outpost.axis_xy[0] - true_ax) < 0.04f);
        assert(fabsf(e.outpost.axis_xy[1] - true_ay) < 0.04f);
        for (int k = 0; k < 3; ++k)
            assert(fabsf(e.outpost.plate_z[k] - saved_z[k]) < 0.02f);
    }

    /* Outpost highland deck (terrain_z_m = 0.22 m) MUST NOT decay to 0 when target_locked == 0,
     * single-frame short-range ToF glitches must NOT poison z_arena_m / terrain_z_m, and
     * stepping off a deck shifts Outpost plate_z[] identically to keep z_plate - z_arena invariant! */
    {
        TargetEskf edeck = e;
        edeck.target_locked = 0;
        edeck.terrain_z_m = 0.22f;
        edeck.z_arena_m = 1.44f;
        edeck.h_agl_m = 1.22f;
        edeck.prev_raw_tof_m = 1.22f;
        edeck.has_prev_raw_tof = 1;
        edeck.ego_pos[0] = 2.0f;
        Mtf02Sample mtf_d = {0};
        mtf_d.range_valid = 1; mtf_d.range_quality = 255; mtf_d.distance_mm = 1220;
        for (int k = 1; k <= 20; ++k) {
            uint64_t ms = edeck.last_ms + (uint64_t)(k * 20);
            mtf_d.range_received_ms = ms;
            target_eskf_push_thrust(&edeck, HARDWARE_MASS_KG * 9.81f, 0.02f);
            target_eskf_predict_and_fuse_sensors(&edeck, ms, 0.02f, &msp, &mtf_d, 0, 0.0f, 1, 1);
        }
        assert(fabsf(edeck.terrain_z_m - 0.22f) < 0.01f);
        assert(fabsf(edeck.z_arena_m - 1.44f) < 0.03f);

        /* Single-frame short-range ToF glint (1.22 m -> 0.16 m -> 1.22 m) must be ignored */
        uint64_t ms_g1 = edeck.last_ms + 20ULL;
        mtf_d.distance_mm = 160; mtf_d.range_received_ms = ms_g1;
        target_eskf_push_thrust(&edeck, HARDWARE_MASS_KG * 9.81f, 0.02f);
        target_eskf_predict_and_fuse_sensors(&edeck, ms_g1, 0.02f, &msp, &mtf_d, 0, 0.0f, 1, 1);
        assert(fabsf(edeck.terrain_z_m - 0.22f) < 0.01f);
        assert(fabsf(edeck.z_arena_m - 1.44f) < 0.04f);
        assert(edeck.vz_m_s > -0.50f);

        /* Step off untracked 0.22 m deck (terrain_z_m=0 -> raw_h jumps 1.22->1.44): plate_z - z_arena stays invariant */
        edeck.terrain_z_m = 0.0f;
        edeck.z_arena_m = 1.22f;
        edeck.prev_raw_tof_m = 1.22f;
        float rel_p0_before = edeck.outpost.plate_z[0] - edeck.z_arena_m;
        uint64_t ms_st = edeck.last_ms + 20ULL;
        mtf_d.distance_mm = 1440; mtf_d.range_received_ms = ms_st;
        target_eskf_push_thrust(&edeck, HARDWARE_MASS_KG * 9.81f, 0.02f);
        target_eskf_predict_and_fuse_sensors(&edeck, ms_st, 0.02f, &msp, &mtf_d, 0, 0.0f, 1, 1);
        assert(fabsf((edeck.outpost.plate_z[0] - edeck.z_arena_m) - rel_p0_before) < 0.01f);
    }

    /* Reject distant background Base armor (8.5 m) and far off-axis armor */
    {
        unsigned prev_rej = e.vis_rejects;
        TargetMeasurement m_far;
        build_synthetic_measurement(8.5f, 0.0f, 0.0f, VISION_LAMP_PAIR, &m_far);
        assert(target_eskf_update_vision(&e, e.outpost.last_obs_ms + 20ULL, &msp, &m_far) == 0);
        assert(e.vis_rejects == prev_rej + 1);
        TargetMeasurement m_off;
        build_synthetic_measurement(3.0f, 1.8f, 0.0f, VISION_LAMP_PAIR, &m_off);
        assert(target_eskf_update_vision(&e, e.outpost.last_obs_ms + 40ULL, &msp, &m_off) == 0);
        assert(e.vis_rejects == prev_rej + 2);
    }

    /* Stale axis expiration after > 3.0 s without observations */
    {
        TargetMeasurement m_far;
        build_synthetic_measurement(8.5f, 0.0f, 0.0f, VISION_LAMP_PAIR, &m_far);
        (void)target_eskf_update_vision(&e, e.outpost.last_obs_ms + 3100ULL, &msp, &m_far);
        assert(e.outpost.axis_valid == 0 && e.outpost.locked == 0);
    }

    /* 2. CW (-0.8*pi rad/s) rotating outpost with permuted stepped heights */
    TargetEskf ecw;
    target_eskf_init(&ecw, 0.0f, 0.033f, 1.46f);
    target_eskf_set_outpost_mode(&ecw, 1);
    ecw.calib_done = 1; ecw.tof_initialized = 1; ecw.tof_valid = 1;
    ecw.z_arena_m = ego_z; ecw.h_agl_m = ego_z;
    const float plate_z_cw[3] = {1.555f, 1.357f, 1.456f};
    for (int step = 0; step <= 135; ++step) {
        uint64_t ms = 1000ULL + (uint64_t)(step * 20);
        double t_s = (double)(ms - 28ULL) * 0.001;
        int vis_k = -1;
        float best_cos = 0.72f, vis_ang = 0.0f;
        for (int k = 0; k < 3; ++k) {
            float ang = 1.10f - OUTPOST_OMEGA_MAG_RAD_S * (float)t_s + (float)k * OUTPOST_PLATE_STEP_RAD;
            float c = cosf(ang - 3.14159265f);
            if (c > best_cos) { best_cos = c; vis_k = k; vis_ang = ang; }
        }
        if (vis_k >= 0) {
            float px = true_ax + OUTPOST_RADIUS_M * cosf(vis_ang);
            float py = -0.03f + OUTPOST_RADIUS_M * sinf(vis_ang);
            float pz = plate_z_cw[vis_k] - ego_z;
            TargetMeasurement m;
            build_synthetic_measurement(px, py, pz, VISION_LAMP_PAIR, &m);
            float dx_c = px - CAMERA_OFFSET_X_M, dy_c = py, dz_c = pz - CAMERA_OFFSET_Z_M;
            m.range_m = sqrtf(dx_c * dx_c + dy_c * dy_c + dz_c * dz_c);
            m.t_exp_ms = (double)(ms - 28ULL);
            assert(target_eskf_update_vision(&ecw, ms, &msp, &m) == 1);
        }
    }
    assert(ecw.outpost.omega_sign == -1);
    assert(ecw.outpost.locked == 1);
    assert(ecw.outpost.layout_complete == 1);
    assert(fabsf(ecw.outpost.axis_xy[0] - true_ax) < 0.03f);

    /* 3. Stationary Outpost (omega = 0) fallback */
    TargetEskf estat;
    target_eskf_init(&estat, 0.0f, 0.033f, 1.46f);
    target_eskf_set_outpost_mode(&estat, 1);
    estat.calib_done = 1; estat.tof_initialized = 1; estat.tof_valid = 1;
    estat.z_arena_m = ego_z; estat.h_agl_m = ego_z;
    for (int step = 0; step < 30; ++step) {
        uint64_t ms = 1000ULL + (uint64_t)(step * 20);
        TargetMeasurement m;
        build_synthetic_measurement(1.00f, 0.0f, 0.08f, VISION_LAMP_PAIR, &m);
        float dx_c = 1.00f - CAMERA_OFFSET_X_M, dz_c = 0.08f - CAMERA_OFFSET_Z_M;
        m.range_m = sqrtf(dx_c * dx_c + dz_c * dz_c);
        m.t_exp_ms = (double)(ms - 28ULL);
        assert(target_eskf_update_vision(&estat, ms, &msp, &m) == 1);
    }
    assert(estat.outpost.stationary == 1 && estat.outpost.omega_sign == 0);

    printf("test_rotating_outpost_tracker_and_height_layout PASS "
           "(ccw_ax=[%.3f,%.3f] rms=%.4f cw_sign=%d stat=%d)\n",
           e.outpost.axis_xy[0], e.outpost.axis_xy[1], e.outpost.fit_rms_m,
           ecw.outpost.omega_sign, estat.outpost.stationary);
}

int main(void)
{
    test_preflight_gyro_bias();
    test_terrain_step_immunity_and_pixel_height_lock();
    test_distractor_rejection_and_online_k_hat();
    test_timing_budget();
    test_flow_gyro_window_integration();
    test_khat_vibration_and_saturation_immunity();
    test_cam_magic_and_weak_mtf_green_resilience();
    test_post_impact_flow_blank_and_sloped_skirt_descent();
    test_ahrs_bias_learning_and_close_yaw_relaxation();
    test_10state_armor_yaw_multi_hit_drift_and_bloom_immunity();
    test_orthogonal_4pt_roll_tilt_and_altitude_anchor();
    test_post_impact_descent_no_terrain_ratchet_and_low_agl_recovery();
    test_green_continuity_and_tof_step_off_vz_safety();
    test_barometer_fusion_arbitration_and_propwash_gating();
    test_v2_inverted_camera_and_mtf_lever_arm();
    test_noflow_uncalibrated_accel_and_ground_takeoff_safety();
    test_rotating_outpost_tracker_and_height_layout();
    return 0;
}
