#ifndef DRONE_TARGET_ESKF_H
#define DRONE_TARGET_ESKF_H

#include "camera_model.h"
#include "msp.h"
#include "mtf02.h"
#include "vision.h"

#include <stdint.h>

#define ESKF_DIM 10
#define ESKF_CMD_QUEUE_LEN 8

/* RMUC 2027 rotating Outpost geometry & official speed constants */
#define OUTPOST_OBS_CAP 128
#define OUTPOST_RADIUS_M 0.268f
#define OUTPOST_OMEGA_MAG_RAD_S 2.51327412f /* 0.8 * pi rad/s (0.4 rev/s) */
#define OUTPOST_PLATE_STEP_RAD 2.09439510f  /* 2*pi / 3 = 120 deg */
#define OUTPOST_HEIGHT_STEP_M 0.099f        /* RMUC 2027 CAD stepped Z: 1.357 / 1.465 / 1.555 m */
#define OUTPOST_MIN_PLATE_Z_OBS 2U
#define OUTPOST_HEIGHT_WINDOW 10U

typedef struct {
    double t_s;
    float pos_w[3];     /* Observed armor 3D position in Launch-Local FLU (m) */
    float ego_xy[2];    /* Drone ego_pos XY at observation time (m) */
    float weight;       /* Foreshortening / quality weight */
    float r_geom_m;     /* Measured slant range at observation time (m) */
    float cos_ob;       /* Apparent obliquity cos(theta) estimate in [0.35, 1.0] */
} OutpostObs;

typedef struct {
    int enabled;             /* 1 when attacking rotating Outpost */
    int axis_valid;          /* 1 once rough or refined axis center is available */
    int locked;              /* 1 once rotation direction, phase, and near-standoff axis are locked */
    int stationary;          /* 1 if confirmed non-rotating (omega == 0 fallback) */
    int omega_sign;          /* +1 CCW, -1 CW, 0 undetermined */
    float omega_rad_s;       /* Signed angular speed: +-0.8*pi or 0 */
    float axis_xy[2];        /* Fixed vertical rotation axis in Launch-Local FLU (m) */
    float phase0_rad;        /* Reference angle of plate 0 at t_ref_s (rad) */
    double t_ref_s;          /* Reference timestamp for phase0_rad (s) */
    float fit_rms_m;         /* Current lateral XY fit RMS error (m) */
    float plate_z[3];        /* Final arena Z height of each of the 3 stepped plates */
    float plate_z_meas[3];   /* Bounded-window near-range measured Z average per plate */
    unsigned plate_hits[3];  /* Near-range clean Z observation count per plate */
    int layout_complete;     /* 1 once 6-permutation stepped Z layout is uniquely locked */
    int layout_confirmed;    /* 1 once all 3 plates confirmed with low residual (persists across impacts) */
    int has_prior_lock;      /* 1 once full rotation lock succeeded (enables fast post-impact re-anchor) */
    int layout_index;        /* Best permutation index in [0..5] of {-1, 0, +1} * STEP */
    unsigned z_mismatch_streak; /* Self-healing guard: resets layout if near-range Z disagrees */
    float mean_z_m;          /* Weighted mean observed armor Z (m) */
    float vote_ccw_score;    /* Accumulated signed lateral-motion vote (+ => CCW, - => CW) */
    float vote_dt_s;         /* Accumulated duration of same-plate motion pairs */
    float vote_abs_lat_m;    /* Accumulated |d_lat| to separate spinning vs stationary */
    uint64_t last_obs_ms;
    double first_obs_s;
    double last_vote_t_s;
    float last_vote_pos[3];
    int has_last_vote;
    double last_push_s;
    unsigned obs_count;
    unsigned obs_head;
    OutpostObs obs[OUTPOST_OBS_CAP];
} OutpostTracker;

typedef struct {
    float thrust_n;
    float dt_s;
} EskfThrustSlot;

typedef struct {
    float ax;
    float ay;
    float dt_s;
} EskfTiltSlot;

/* Unified Layer 2 estimator:
 *  1) Cross-arena terrain-step-immune odometry (z_arena / h_agl separation,
 *     preflight gyro-bias calibration, X/Y calibrated optical flow + tilt-drag).
 *  2) 10-state target-relative pixel-space ESKF:
 *     x = [p_rel(0..2), v_ego(3..5), b_a(6..7), k_hat(8), armor_yaw(9)]
 *     in Launch-Local FLU (+X launch nose, +Y launch left, +Z arena up).
 */
typedef struct {
    int initialized;
    uint64_t last_ms;

    /* Preflight static gyro + 0x2F31 accel bias calibration */
    int calib_done;
    float calib_elapsed_s;
    unsigned calib_samples;
    float gyro_bias_sum[3];
    float gyro_bias[3];
    unsigned acc_calib_samples;
    float acc_bias_sum[3];
    float acc_bias_g[3];
    int acc_calib_done;
    float launch_yaw_cw_deg;
    float init_battery_v;
    float z_launch_m;
    float aim_altitude_m; /* Nominal armor Z (1.06 m in arena; 0 = disable height gate) */

    /* Step-immune arena altitude vs real-time AGL */
    int tof_initialized;
    float z_arena_m;
    float h_agl_m;
    float terrain_z_m;
    float prev_raw_tof_m;
    int has_prev_raw_tof;
    float vz_m_s;
    uint64_t last_tof_ms;
    int tof_valid;
    unsigned terrain_step_count;
    unsigned terrain_ascent_streak;
    float terrain_ascent_accum_m;
    uint8_t tof_glitch_streak;

    /* Onboard FC barometer (DPS310/BMP280) terrain-independent vertical reference */
    int baro_zero_valid;
    unsigned baro_zero_samples;
    float baro_zero_sum_m;
    float baro_zero_m;
    float baro_bias_m;          /* Online tracked drift + steady hover propwash offset */
    int baro_bias_locked;
    float baro_z_m;             /* Bias-compensated arena-frame baro altitude (m) */
    float baro_vario_m_s;       /* Filtered baro climb rate (m/s) */
    uint64_t last_baro_ms;
    int baro_valid;
    float baro_prev_thrust_n;
    float baro_thr_rate_lpf;    /* |dT/dt| LPF to gate throttle-punch propwash suction */
    unsigned baro_veto_count;   /* Diagnostic count of false ToF terrain ascents vetoed by baro */

    /* Cross-arena ego position in Launch-Local FLU */
    float ego_pos[3];
    float vel_body_fwd;
    float vel_body_left;
    float flow_vel[2];          /* 60 ms LPF optical-flow velocity in Launch-Local FLU (matches position_hold.c) */
    int flow_vel_valid;
    uint64_t last_flow_integ_ms;
    int flow_valid;
    uint8_t last_flow_quality;
    uint64_t last_flow_ms;

    /* 10-state ESKF: [p_rel_x, p_rel_y, p_rel_z, vx, vy, vz, bax, bay, k_hat, armor_yaw_rad] */
    float x[ESKF_DIM];
    float P[ESKF_DIM][ESKF_DIM];

    /* Target lock & geometry state */
    int target_locked;
    int target_anchored;       /* Set on first confirmed Base impact */
    uint64_t last_impact_ms;   /* Timestamp of most recent impact (blanks stale lagged flow) */
    unsigned vis_updates;
    unsigned vis_rejects;
    unsigned vis_streak;
    uint64_t last_vis_ms;
    float armor_yaw_rad;       /* Armor normal yaw in Launch-Local FLU (pointing toward drone) */
    float last_vis_range_m;
    uint8_t last_vis_kind;
    float target_world_anchor[3];

    /* Base green guide beacon bearing & filtered optical rates (within ~1 m of armor, ~10-20 cm higher) */
    int green_locked;
    int green_ever_seen;
    unsigned green_streak;
    uint64_t last_green_ms;
    float green_ray_w[3];       /* Unit sightline in Launch-Local FLU */
    float green_yaw_rad;        /* Launch-Local FLU bearing angle atan2(ry, rx) */
    float green_elev_rad;       /* Launch-Local elevation angle asin(rz) */
    float green_yaw_rate_rad_s; /* 140 ms LPF bearing rate for scale-free PN lateral damping */
    float green_elev_rate;      /* 140 ms LPF dr_w_z/dt for scale-free elevation vertical damping */
    float green_area_px;
    float green_cand_ray_w[3];  /* Pending competing green cluster for multi-frame continuity switch */
    unsigned green_cand_streak;
    uint64_t green_cand_ms;

    /* 45 ms delayed thrust & ~35 ms delayed horizontal tilt FIFOs for causal prediction */
    EskfThrustSlot thrust_q[ESKF_CMD_QUEUE_LEN];
    unsigned thrust_q_count;
    float delayed_thrust_n;
    EskfTiltSlot tilt_q[ESKF_CMD_QUEUE_LEN];
    unsigned tilt_q_count;
    float k_hat_filtered;
    unsigned k_hat_updates;

    /* Rotating Outpost 3-plate circular phase & axis observer (active when outpost.enabled == 1) */
    OutpostTracker outpost;

    /* Camera intrinsics copy for reprojection Jacobians (preserved across target_eskf_init) */
    uint32_t cam_magic;
    float cam_fx;
    float cam_fy;
    float board_width_m;
    float lamp_length_m;
} TargetEskf;

void target_eskf_init(TargetEskf *e, float launch_yaw_cw_deg, float z_launch_m,
                      float aim_altitude_m);
void target_eskf_set_camera(TargetEskf *e, float fx, float fy,
                            float board_width_m, float lamp_length_m);

/* Accumulate static preflight gyro samples (0.8..1.0 s). Returns 1 once complete. */
int target_eskf_preflight_sample(TargetEskf *e, const float gyro_rad_s[3],
                                 float yaw_cw_deg, float battery_v, float dt_s);

/* Push executed/commanded thrust (N) into 45 ms actuator delay queue. */
void target_eskf_push_thrust(TargetEskf *e, float thrust_n, float dt_s);

/* Predict ego odometry + 9-state ESKF, fuse ToF, optical flow, and 0x2F31 specific force. */
void target_eskf_predict_and_fuse_sensors(TargetEskf *e, uint64_t now_ms, float dt_s,
                                          const MspClient *msp, const Mtf02Sample *mtf,
                                          unsigned mtf_alignment, float mtf_rotation_deg,
                                          int armed, int airborne);

/* Fuse Layer 1 TargetMeasurement (4 endpoints or 2 centroids) in pixel space.
 * Returns 1 if accepted & fused, 0 if rejected/invalid. */
int target_eskf_update_vision(TargetEskf *e, uint64_t now_ms,
                              const MspClient *msp, const TargetMeasurement *meas);

/* Confirmed physical impact on armor: re-anchor target landmark WITHOUT teleporting
 * ego position and WITHOUT resetting/halving b_a or k_hat. */
void target_eskf_on_impact(TargetEskf *e, float yaw_cw_deg);

/* Query helpers for guidance & Commit/Abort gating */
void target_eskf_rel_in_attack_frame(const TargetEskf *e, float *range_fwd_m,
                                     float *lat_left_m, float *rel_z_m,
                                     float *v_fwd_m_s, float *v_left_m_s, float *v_z_m_s);
void target_eskf_uncertainties(const TargetEskf *e, float *sigma_fwd_m,
                               float *sigma_lat_m, float *sigma_z_m);

/* Rotating Outpost mode helpers */
void target_eskf_set_outpost_mode(TargetEskf *e, int enabled);
void target_eskf_outpost_axis_frame(const TargetEskf *e, float atk_yaw_rad,
                                    float *r_axis_m, float *lat_axis_m,
                                    float *v_fwd_m_s, float *v_left_m_s, float *v_z_m_s);
int target_eskf_outpost_next_intercept(const TargetEskf *e, uint64_t now_ms,
                                       float atk_yaw_rad, float min_tgo_s,
                                       int *plate_idx_out, float *tgo_out, float *plate_z_out);
int target_eskf_outpost_plate_state(const TargetEskf *e, uint64_t now_ms,
                                    float atk_yaw_rad, int plate_idx,
                                    float *tgo_out, float *dphi_rad_out, float *plate_z_out);

#endif
