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

    /* Impact re-anchor MUST preserve k_hat and ego_pos! */
    float k_before = e.x[8];
    float ego_x_before = e.ego_pos[0];
    target_eskf_on_impact(&e, 0.0f);
    assert(fabsf(e.x[8] - k_before) < 1e-6f);
    assert(fabsf(e.ego_pos[0] - ego_x_before) < 1e-6f);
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

int main(void)
{
    test_preflight_gyro_bias();
    test_terrain_step_immunity_and_pixel_height_lock();
    test_distractor_rejection_and_online_k_hat();
    test_timing_budget();
    test_flow_gyro_window_integration();
    test_khat_vibration_and_saturation_immunity();
    return 0;
}
