#ifndef DRONE_STRIKE_ESTIMATOR_H
#define DRONE_STRIKE_ESTIMATOR_H

#include "msp.h"
#include "mtf02.h"
#include "vertical_estimator.h"

#include <stdint.h>

#define STRIKE_CMD_QUEUE_LEN 6

typedef struct {
    float thrust_n;
    float dt_s;
} StrikeCmdSlot;

typedef struct {
    int initialized;
    uint64_t last_ms;
    float launch_yaw_cw_deg;

    /* Vertical state: Thrust-kinematic + ToF direct arena-floor filter */
    VerticalEstimator vertical;
    int vertical_init;
    uint64_t last_tof_fused_ms;
    float prev_raw_tof_h_m;
    float prev_occ_tof_h_m;
    uint64_t tof_step_until_ms;
    uint64_t tof_occluded_since_ms;
    uint64_t tof_low_since_ms;
    float z_launch_m;
    float floor_ground_m;
    float terrain_offset_m;    /* Step-isolated surface offset: arena_z ~= raw_tof + terrain_offset_m */
    float arena_z_m;           /* True height above arena floor */
    float vz_m_s;
    float hover_acc_bias_m_s2; /* Online vertical hover accel bias */
    int pad_launched;          /* 1 once >0.78m downward pad cliff is crossed */
    int floor_mode;            /* 1 in flat-floor test mode: bypass RMUC ground-armor/pad gates */

    /* Horizontal state in Launch-Local FLU frame (+X=launch nose, +Y=left) */
    float pos_x_m;
    float pos_y_m;
    float vel_x_m_s;
    float vel_y_m_s;
    float vel_fwd_m_s;
    float vel_left_m_s;

    /* Optical flow & aerodynamic tilt-drag parameters */
    uint64_t last_flow_ms;
    uint64_t flow_bad_since_ms;
    int flow_valid;
    uint8_t last_flow_quality;
    float flow_confidence;
    float flow_lpf_vf;
    float flow_lpf_vl;
    int flow_lpf_init;
    float trim_fwd_m_s2;
    float trim_left_m_s2;
    float drag_c1_est;
    float drag_atilt_lpf;
    float prev_drag_vf;
    uint64_t prev_drag_ms;
    int drag_init;

    /* Visual relative velocity fallback & online camera-yaw mounting bias */
    int vis_vel_valid;
    uint64_t vis_vel_ms;
    float prev_rel_fwd_m;
    float prev_rel_left_m;
    float prev_cam_theta_rad;
    float cam_yaw_bias_rad;    /* Online estimated camera horizontal mounting offset (+ = CCW/left) */
    float vis_vel_fwd_m_s;
    float vis_vel_left_m_s;

    /* Persistent 3D Target Tracker in Launch-Local frame + Log-Odds Lock */
    int target_init;
    int target_locked;
    int base_anchored;         /* 1 after first physical Base impact: locks landmark! */
    float lock_score;
    uint64_t last_vis_ms;
    float target_pos_m[3];     /* [x_L, y_L, arena_z] */
    float attack_yaw_cw_deg;   /* Inbound CW heading toward target */
    float last_vis_range_m;
    float last_vis_uv[2];

    /* 45ms actuator-delay forward predicted ego position & velocity */
    StrikeCmdSlot cmd_hist[STRIKE_CMD_QUEUE_LEN];
    unsigned cmd_hist_count;
    float pred_pos_m[3];
    float pred_vel_m_s[3];
    float pred_att_deg[2];
} StrikeEstimator;

void strike_estimator_reset(StrikeEstimator *est);
void strike_estimator_start_session(StrikeEstimator *est, float launch_yaw_cw_deg, float init_h_m);
void strike_estimator_step(StrikeEstimator *est, uint64_t now_ms, float dt_s,
                           const MspClient *msp, const Mtf02Sample *mtf,
                           unsigned mtf_alignment, float mtf_rotation_deg,
                           int suppress_upward_tof_step,
                           int vis_new_frame, int vis_present, int lamp_pair,
                           const float vis_uv[2], float vis_range_m);
void strike_estimator_push_cmd(StrikeEstimator *est, float thrust_n, float dt_s);
void strike_estimator_confirm_impact(StrikeEstimator *est, float current_yaw_cw_deg);

void strike_launch_to_body_xy(const StrikeEstimator *est, float yaw_cw_deg,
                              float lx, float ly, float *fwd, float *left);

#endif
