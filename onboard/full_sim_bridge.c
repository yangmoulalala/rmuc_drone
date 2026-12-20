/* Thin 3D-simulation HAL linking the EXACT same onboard C stack as real hardware:
 *   1. Layer 1 Vision: vision_detect_nv12() + camera_build_target_measurement()
 *   2. Layer 2-5 Control: autopilot_core_step() + flight_map_action()
 *
 * ZERO duplicated control/state-machine logic exists here (100% shared with drone_shadow.c).
 */
#include "autopilot_core.h"
#include "camera_model.h"
#include "flight_control.h"
#include "hardware_config.h"
#include "msp.h"
#include "mtf02.h"
#include "vision.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* ---------------- Vision C Bridge (Layer 1) ---------------- */

typedef struct {
    CameraModel model;
    VisionConfig cfg;
} FullSimVisionCtx;

typedef struct {
    int valid;
    int geometry_valid;
    int quad_ok;
    int lamp_pair;
    int area;
    float cx, cy;
    float lamp_length_px;
    float lamp_centers[4];
    float lamp_quads[16];
    float board_quad[8];
    float uv[2];
    float sensor_uv[2];
    float range_m;
    float score;
    /* Layer 1 TargetMeasurement payload for 9-state pixel-space ESKF */
    int meas_valid;
    int meas_kind;
    float pts_norm[8];
    float center_norm[2];
    float sep_px;
    float sigma_px;
    /* Base green guide beacon payload */
    int green_valid;
    float green_norm[2];
    float green_px[2];
    float green_box[4];
    float green_area_px;
    float armor_box[4];
} FullSimVisionOut;

void *full_sim_vision_create(int width, int height,
                             float fx, float fy, float cx, float cy,
                             float k1, float k2, float p1, float p2, float k3,
                             float board_w, float board_h, float lamp_len)
{
    FullSimVisionCtx *v = (FullSimVisionCtx *)calloc(1, sizeof(FullSimVisionCtx));
    if (!v) return NULL;
    v->model.width = width > 0 ? width : VISION_WIDTH;
    v->model.height = height > 0 ? height : VISION_HEIGHT;
    v->model.fx = fx;
    v->model.fy = fy;
    v->model.cx = cx;
    v->model.cy = cy;
    v->model.distortion[0] = k1;
    v->model.distortion[1] = k2;
    v->model.distortion[2] = p1;
    v->model.distortion[3] = p2;
    v->model.distortion[4] = k3;

    vision_default_config(&v->cfg);
    v->cfg.board_width_m = board_w > 0.0f ? board_w : CAMERA_TARGET_WIDTH_M;
    v->cfg.board_height_m = board_h > 0.0f ? board_h : CAMERA_TARGET_HEIGHT_M;
    v->cfg.lamp_length_m = lamp_len > 0.0f ? lamp_len : CAMERA_LAMP_LENGTH_M;
    return v;
}

void full_sim_vision_set_color(void *ptr, int target_color)
{
    FullSimVisionCtx *v = (FullSimVisionCtx *)ptr;
    if (!v) return;
    v->cfg.target_color = (target_color == VISION_COLOR_BLUE) ? VISION_COLOR_BLUE : VISION_COLOR_RED;
}

void full_sim_vision_destroy(void *ptr)
{
    free(ptr);
}

int full_sim_vision_detect_nv12(void *ptr, const uint8_t *nv12, float gyro_norm_rad_s,
                                double t_exp_ms, FullSimVisionOut *out)
{
    FullSimVisionCtx *v = (FullSimVisionCtx *)ptr;
    if (!v || !nv12 || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->range_m = 30.0f;

    VisionDetection det;
    memset(&det, 0, sizeof(det));
    if (vision_detect_nv12(nv12, v->model.width, v->model.height, &v->cfg, &det) != 0)
        return -1;

    out->valid = det.valid;
    out->quad_ok = det.quad_ok;
    out->lamp_pair = det.lamp_pair;
    out->area = det.area;
    out->cx = det.cx;
    out->cy = det.cy;
    out->lamp_length_px = det.lamp_length_px;
    out->score = det.score;
    memcpy(out->lamp_centers, det.lamp_centers, sizeof(out->lamp_centers));
    memcpy(out->lamp_quads, det.lamp_quads, sizeof(out->lamp_quads));
    memcpy(out->board_quad, det.board_quad, sizeof(out->board_quad));

    if (det.valid || det.green_valid) {
        if (det.valid) {
            CameraMeasurement meas;
            memset(&meas, 0, sizeof(meas));
            if (camera_measure_target(&v->model, &det, v->cfg.lamp_length_m,
                                      v->cfg.board_width_m, &meas) == 0) {
                out->geometry_valid = 1;
                out->sensor_uv[0] = meas.uv[0];
                out->sensor_uv[1] = meas.uv[1];
                camera_sensor_to_policy_uv(out->sensor_uv, out->uv);
                out->range_m = meas.range_m;
            }
        }
        TargetMeasurement tm;
        if (camera_build_target_measurement(&v->model, &det, v->cfg.lamp_length_m,
                                            v->cfg.board_width_m, t_exp_ms,
                                            gyro_norm_rad_s, &tm) == 0) {
            out->meas_valid = tm.valid ? 1 : 0;
            out->meas_kind = (int)tm.kind;
            memcpy(out->pts_norm, tm.pts_norm, sizeof(out->pts_norm));
            memcpy(out->center_norm, tm.center_norm, sizeof(out->center_norm));
            out->sep_px = tm.sep_px;
            out->sigma_px = tm.sigma_px;
            out->green_valid = tm.green_valid ? 1 : 0;
            memcpy(out->green_norm, tm.green_norm, sizeof(out->green_norm));
            memcpy(out->green_px, tm.green_px, sizeof(out->green_px));
            memcpy(out->green_box, tm.green_box, sizeof(out->green_box));
            out->green_area_px = tm.green_area_px;
            memcpy(out->armor_box, tm.armor_box, sizeof(out->armor_box));
        }
    }
    return 0;
}

/* ---------------- Thin Autopilot HAL Bridge ---------------- */

typedef struct {
    AutopilotCore ap;
    MspClient msp;
    Mtf02Sample mtf;
} FullSimCtrlCtx;

typedef struct {
    int rc_valid;
    int use_raw_sticks;
    int fc_mode;
    int state;
    int s55_active;
    int hold_active;
    int terminal_coast;
    uint16_t semantic_rc[4];
    float action[4];
    float applied_action[4];
    float height_m;
    float vel_fwd_m_s;
    float vel_left_m_s;
    float battery_filtered_v;
    int flow_valid;
    int low_battery_latched;
    int last_impact_succeeded;
    unsigned impact_count;
    unsigned miss_count;
    unsigned attack_attempts;
    unsigned turtle_attempts;
    unsigned total_turtle_flips;
    float d_standoff_m;
    int speed_capped_by_tw;
    float impact_speed_est_m_s;
    float k_hat;
    float sigma_lat_m;
    float sigma_z_m;
    char state_name[32];
    char mode_name[32];
    char reason[64];
    /* V2 telemetry & 0x2F32 direct-control outputs */
    int direct_ctrl_active;
    float direct_throttle;
    float direct_rates[3];
    int baro_valid;
    float baro_z_m;
    float baro_bias_m;
    unsigned baro_veto_count;
    float vib_fwd_floor_g;
    float vib_tot_floor_g;
    /* Rotating Outpost tracker diagnostics */
    int outpost_locked;
    int outpost_omega_sign;
    float outpost_fit_rms_m;
    int outpost_strike_plate;
} FullSimStepOut;

static void init_sim_msp(MspClient *m)
{
    memset(m, 0, sizeof(*m));
    m->fd = -1;
    memcpy(m->fc_variant, "BTFL", 5);
    m->api_major = 1; m->api_minor = 48;
    m->fc_major = 26; m->fc_minor = 6; m->fc_patch = 2;
    m->bf_custom_snapshot = 1;
    m->snapshot_supported = 1;
    /* Do NOT hardcode mission_supported=1 here: it becomes 1 only when 0x2F31 arrives! */
    m->mission_supported = 0;
    m->box_count = 3;
    m->box_ids[0] = 0;   /* ARM */
    m->box_ids[1] = 50;  /* MSP OVERRIDE */
    m->box_ids[2] = 27;  /* FAILSAFE */
    m->active_modes_length = 1;
    m->rc_count = 8;
    m->rc_map_count = 4;
    m->rc_map[0] = 0; m->rc_map[1] = 1; m->rc_map[2] = 2; m->rc_map[3] = 3;
    m->bf_rates_type = 3;
    m->bf_midrc = 1500;
    m->bf_throttle_limit_type = 0;
    m->bf_throttle_limit_percent = 100;
    m->bf_thr_mid = 50; m->bf_thr_expo = 0; m->bf_thr_hover = 50;
    for (int i = 0; i < 3; ++i) {
        m->bf_rc_rates[i] = 20;
        m->rates[i] = 67;
        m->bf_expo[i] = 0;
        m->bf_rate_limit[i] = 1998;
    }
    m->tuning_valid = 1;
    m->deadband_valid = 1;
    m->bf_rx_valid = 1;
    m->battery_cells = HARDWARE_BATTERY_CELLS;
    m->battery_valid = 1;
    m->battery_volts = (DRONE_HW_VERSION == 2) ? 8.00f : 3.70f;
}

void *full_sim_ctrl_create(int profile, float strike_speed_m_s, float cruise_speed_m_s,
                           float low_battery_volts, float impact_fwd_decel_g,
                           unsigned max_turtle_attempts)
{
    FullSimCtrlCtx *h = (FullSimCtrlCtx *)calloc(1, sizeof(FullSimCtrlCtx));
    if (!h) return NULL;
    AutopilotConfig cfg;
    autopilot_config_default(&cfg);
    if (profile >= AP_PROFILE_LOCAL_FLOOR && profile <= AP_PROFILE_CROSS_ARENA_20M)
        autopilot_apply_profile_defaults(&cfg, (AutopilotMissionProfile)profile);
    if (isfinite(strike_speed_m_s) && strike_speed_m_s >= 1.0f && strike_speed_m_s <= 3.2f)
        cfg.strike_speed_m_s = strike_speed_m_s;
    if (isfinite(cruise_speed_m_s) && cruise_speed_m_s >= 1.2f && cruise_speed_m_s <= 3.5f)
        cfg.cruise_speed_m_s = cruise_speed_m_s;
    if (isfinite(low_battery_volts) &&
        low_battery_volts >= HARDWARE_LOW_BAT_ARG_MIN_V &&
        low_battery_volts <= HARDWARE_LOW_BAT_ARG_MAX_V)
        cfg.low_battery_volts = low_battery_volts;
    if (isfinite(impact_fwd_decel_g) && impact_fwd_decel_g >= 0.6f && impact_fwd_decel_g <= 8.0f)
        cfg.impact_fwd_decel_g = impact_fwd_decel_g;
    if (max_turtle_attempts <= 6)
        cfg.max_turtle_attempts = max_turtle_attempts;

    autopilot_core_reset(&h->ap, &cfg);
    init_sim_msp(&h->msp);
    return h;
}

void full_sim_ctrl_destroy(void *ptr)
{
    free(ptr);
}

void full_sim_ctrl_set_params(
    void *ptr,
    int profile,
    float takeoff_altitude_m,
    float aim_altitude_m,
    float strike_speed_m_s,
    float cruise_speed_m_s,
    float retreat_speed_m_s,
    float min_clearance_agl_m,
    float low_battery_volts,
    float impact_fwd_decel_g,
    int max_turtle_attempts,
    int target_color,
    int waypoint_count,
    const float *waypoints_xyzt)
{
    FullSimCtrlCtx *h = (FullSimCtrlCtx *)ptr;
    if (!h) return;
    AutopilotConfig cfg = h->ap.cfg;
    if (profile >= AP_PROFILE_LOCAL_FLOOR && profile <= AP_PROFILE_CROSS_ARENA_20M) {
        if (cfg.profile != (AutopilotMissionProfile)profile) {
            autopilot_apply_profile_defaults(&cfg, (AutopilotMissionProfile)profile);
        }
    }
    if (isfinite(takeoff_altitude_m) && takeoff_altitude_m >= 0.25f && takeoff_altitude_m <= 2.5f)
        cfg.takeoff_altitude_m = takeoff_altitude_m;
    if (isfinite(aim_altitude_m))
        cfg.aim_altitude_m = (aim_altitude_m >= 0.30f && aim_altitude_m <= 3.0f) ? aim_altitude_m : 0.0f;
    if (isfinite(strike_speed_m_s) && strike_speed_m_s >= 1.0f && strike_speed_m_s <= 3.2f)
        cfg.strike_speed_m_s = strike_speed_m_s;
    if (isfinite(cruise_speed_m_s) && cruise_speed_m_s >= 1.2f && cruise_speed_m_s <= 3.5f)
        cfg.cruise_speed_m_s = cruise_speed_m_s;
    if (isfinite(retreat_speed_m_s) && retreat_speed_m_s >= 0.5f && retreat_speed_m_s <= 2.2f)
        cfg.retreat_speed_m_s = retreat_speed_m_s;
    if (isfinite(min_clearance_agl_m) && min_clearance_agl_m >= 0.25f && min_clearance_agl_m <= 1.2f)
        cfg.min_clearance_agl_m = min_clearance_agl_m;
    if (isfinite(low_battery_volts) &&
        low_battery_volts >= HARDWARE_LOW_BAT_ARG_MIN_V &&
        low_battery_volts <= HARDWARE_LOW_BAT_ARG_MAX_V)
        cfg.low_battery_volts = low_battery_volts;
    if (isfinite(impact_fwd_decel_g) && impact_fwd_decel_g >= 0.6f && impact_fwd_decel_g <= 8.0f)
        cfg.impact_fwd_decel_g = impact_fwd_decel_g;
    if (max_turtle_attempts >= 0 && max_turtle_attempts <= 6)
        cfg.max_turtle_attempts = (unsigned)max_turtle_attempts;
    cfg.target_color = (target_color == VISION_COLOR_BLUE) ? VISION_COLOR_BLUE : VISION_COLOR_RED;
    if (waypoint_count > 0 && waypoints_xyzt) {
        unsigned n = (unsigned)waypoint_count;
        if (n > AUTOPILOT_MAX_WAYPOINTS) n = AUTOPILOT_MAX_WAYPOINTS;
        cfg.waypoint_count = n;
        for (unsigned i = 0; i < n; ++i) {
            cfg.waypoints[i].x_m = waypoints_xyzt[4 * i + 0];
            cfg.waypoints[i].y_m = waypoints_xyzt[4 * i + 1];
            cfg.waypoints[i].z_arena_m = waypoints_xyzt[4 * i + 2];
            cfg.waypoints[i].tol_m = waypoints_xyzt[4 * i + 3];
        }
    }
    autopilot_core_update_config(&h->ap, &cfg);
}

void full_sim_ctrl_set_target_mode(void *ptr, int target_mode)
{
    FullSimCtrlCtx *h = (FullSimCtrlCtx *)ptr;
    if (!h) return;
    AutopilotConfig cfg = h->ap.cfg;
    int next_mode = (target_mode == AP_TARGET_OUTPOST) ? AP_TARGET_OUTPOST : AP_TARGET_BASE;
    if (cfg.target_mode != next_mode) {
        cfg.target_mode = next_mode;
        if (!h->ap.session_active && cfg.profile != AP_PROFILE_LOCAL_FLOOR)
            autopilot_apply_profile_defaults(&cfg, cfg.profile);
    }
    autopilot_core_update_config(&h->ap, &cfg);
}

int full_sim_ctrl_step(
    void *ptr,
    uint64_t now_ms,
    int human_arm,
    int human_override,
    int fc_armed,
    int fc_crashflip,
    int fc_interlock,
    int mission_telem_new,
    float roll_deg,
    float pitch_deg,
    float yaw_deg,
    float wx_rad_s,
    float wy_rad_s,
    float wz_rad_s,
    float acc_bx_g,
    float acc_by_g,
    float acc_bz_g,
    float impact_peak_g,
    float forward_decel_peak_g,
    float battery_volts,
    int range_new,
    int range_mm,
    int range_quality,
    int flow_new,
    float flow_rate_x_rad_s,
    float flow_rate_y_rad_s,
    int flow_quality,
    unsigned flow_dt_ms,
    int vis_new_frame,
    int camera_fault,
    const FullSimVisionOut *vis_out,
    int baro_valid,
    float baro_alt_m,
    float baro_vario_m_s,
    int direct_ctrl_supported,
    float att_delay_ms,
    float gyro_delay_ms,
    float mtf_flow_delay_ms,
    float mtf_rotation_deg,
    FullSimStepOut *out)
{
    FullSimCtrlCtx *h = (FullSimCtrlCtx *)ptr;
    if (!h || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->semantic_rc[0] = 1500;
    out->semantic_rc[1] = 1500;
    out->semantic_rc[2] = 1500;
    out->semantic_rc[3] = 1000;

    MspClient *m = &h->msp;
    m->active_modes[0] = (fc_armed ? 1U : 0U) | (human_override ? 2U : 0U);
    m->last_modes_ms = now_ms;
    m->last_snapshot_ms = now_ms;
    m->last_attitude_ms = now_ms;
    m->last_imu_ms = now_ms;
    m->last_tuning_ms = now_ms;
    m->last_deadband_ms = now_ms;
    m->last_bf_rx_ms = now_ms;
    m->last_battery_ms = now_ms;
    m->attitude_valid = 1;
    m->imu_valid = 1;
    m->roll_deg = roll_deg;
    m->pitch_deg = pitch_deg;
    m->yaw_deg = yaw_deg;
    m->rates_rad_s[0] = wx_rad_s;
    m->rates_rad_s[1] = wy_rad_s;
    m->rates_rad_s[2] = wz_rad_s;
    double att_d = (isfinite(att_delay_ms) && att_delay_ms >= 0.0f)
                       ? (double)att_delay_ms
                       : ((DRONE_HW_VERSION == 2) ? 11.0 : 19.0);
    double gyro_d = (isfinite(gyro_delay_ms) && gyro_delay_ms >= 0.0f)
                        ? (double)gyro_delay_ms
                        : ((DRONE_HW_VERSION == 2) ? 8.0 : 14.0);
    m->snapshot_sample_ms = (double)now_ms;
    m->attitude_sample_ms = (double)now_ms > att_d ? ((double)now_ms - att_d) : 0.0;
    m->gyro_sample_ms = (double)now_ms > gyro_d ? ((double)now_ms - gyro_d) : 0.0;
    if (m->gyro_history_count == MSP_GYRO_HISTORY) {
        memmove(m->gyro_history, m->gyro_history + 1,
                sizeof(m->gyro_history) - sizeof(m->gyro_history[0]));
        --m->gyro_history_count;
    }
    m->gyro_history[m->gyro_history_count++] = (MspGyroSample){
        .time_ms = m->gyro_sample_ms,
        .rates = {wx_rad_s, wy_rad_s, wz_rad_s}
    };
    m->battery_volts = battery_volts;
    if (mission_telem_new) {
        int dir_ok = direct_ctrl_supported ? 1 : 0;
        int dir_act = (dir_ok && fc_interlock && human_arm && human_override && fc_armed && !fc_crashflip) ? 1 : 0;
        m->mission_supported = 1;
        m->last_mission_ms = now_ms;
        m->mission_fc_flags = DRONE_MISSION_FLAG_ACCEL_VALID |
                              (fc_crashflip ? DRONE_MISSION_FLAG_CRASHFLIP_ACTIVE : 0) |
                              (fc_interlock && human_arm && human_override ? DRONE_MISSION_FLAG_INTERLOCK_OK : 0) |
                              (fc_armed ? DRONE_MISSION_FLAG_ARMED : 0) |
                              (baro_valid ? DRONE_MISSION_FLAG_BARO_VALID : 0) |
                              (dir_ok ? DRONE_MISSION_FLAG_DIRECT_SUPPORTED : 0) |
                              (dir_act ? DRONE_MISSION_FLAG_DIRECT_ACTIVE : 0);
        m->mission_accel_g[0] = acc_bx_g;
        m->mission_accel_g[1] = acc_by_g;
        m->mission_accel_g[2] = acc_bz_g;
        m->mission_impact_peak_g = impact_peak_g;
        m->mission_forward_decel_peak_g = forward_decel_peak_g;
        if (baro_valid && isfinite(baro_alt_m) && isfinite(baro_vario_m_s)) {
            m->baro_valid = 1;
            m->baro_alt_m = baro_alt_m;
            m->baro_vario_m_s = baro_vario_m_s;
            m->last_baro_ms = now_ms;
            ++m->baro_count;
        }
    }

    if (range_new) {
        h->mtf.distance_mm = range_mm;
        h->mtf.range_quality = (uint8_t)(range_quality > 0 ? range_quality : 0);
        h->mtf.range_valid = range_quality > 0;
        h->mtf.range_received_ms = now_ms;
    }
    if (flow_new) {
        /* Real hardware alignment=8 (CW270_DEG_FLIP: X'=-Y, Y'=-X) */
        h->mtf.flow_rate_x_rad_s = -flow_rate_y_rad_s;
        h->mtf.flow_rate_y_rad_s = -flow_rate_x_rad_s;
        h->mtf.flow_quality = (uint8_t)(flow_quality > 0 ? flow_quality : 0);
        h->mtf.flow_delta_ms = flow_dt_ms;
        h->mtf.flow_delta_us = (uint64_t)flow_dt_ms * 1000ULL;
        h->mtf.has_flow_delay = 1;
        h->mtf.flow_delay_ms = (isfinite(mtf_flow_delay_ms) && mtf_flow_delay_ms >= 0.0f)
                                   ? mtf_flow_delay_ms
                                   : MTF02_DEFAULT_FLOW_DELAY_MS;
        h->mtf.valid = flow_quality > 0;
        h->mtf.received_ms = now_ms;
        h->mtf.received_us = now_ms * 1000ULL;
    }

    TargetMeasurement tm;
    memset(&tm, 0, sizeof(tm));
    if (vis_new_frame && vis_out && (vis_out->meas_valid || vis_out->green_valid) && !camera_fault) {
        tm.t_exp_ms = (double)now_ms;
        if (vis_out->meas_valid) {
            tm.valid = 1;
            tm.kind = (uint8_t)vis_out->meas_kind;
            memcpy(tm.pts_norm, vis_out->pts_norm, sizeof(tm.pts_norm));
            memcpy(tm.center_norm, vis_out->center_norm, sizeof(tm.center_norm));
            memcpy(tm.uv, vis_out->uv, sizeof(tm.uv));
            tm.range_m = vis_out->range_m;
            tm.lamp_len_px = vis_out->lamp_length_px;
            tm.sep_px = vis_out->sep_px;
            tm.sigma_px = vis_out->sigma_px;
            tm.score = vis_out->score;
            memcpy(tm.armor_box, vis_out->armor_box, sizeof(tm.armor_box));
        }
        if (vis_out->green_valid) {
            tm.green_valid = 1;
            memcpy(tm.green_norm, vis_out->green_norm, sizeof(tm.green_norm));
            memcpy(tm.green_px, vis_out->green_px, sizeof(tm.green_px));
            memcpy(tm.green_box, vis_out->green_box, sizeof(tm.green_box));
            tm.green_area_px = vis_out->green_area_px;
        }
    }

    AutopilotInput ap_in;
    memset(&ap_in, 0, sizeof(ap_in));
    ap_in.human_arm = human_arm;
    ap_in.human_override = human_override;
    ap_in.fc_armed = fc_armed;
    ap_in.fc_crashflip = fc_crashflip;
    ap_in.interlock_ok = fc_interlock;
    ap_in.camera_fault = camera_fault;
    ap_in.mtf_alignment = MTF02_CONFIGURED_ALIGNMENT;
    ap_in.mtf_rotation_deg = isfinite(mtf_rotation_deg) ? mtf_rotation_deg : 0.0f;
    ap_in.msp = m;
    ap_in.mtf = &h->mtf;
    ap_in.vision = (tm.valid || tm.green_valid) ? &tm : NULL;

    AutopilotOutput ap_out;
    if (autopilot_core_step(&h->ap, now_ms, &ap_in, &ap_out) != 0) return -1;

    out->fc_mode = ap_out.fc_mode;
    out->state = (int)ap_out.state;
    out->use_raw_sticks = ap_out.use_raw_sticks;
    out->terminal_coast = (ap_out.state == AP_TERMINAL_BALLISTIC);
    out->hold_active = (ap_out.state == AP_STANDOFF_ALIGN || ap_out.state == AP_RETREAT_RESET);
    out->s55_active = 0;

    if (ap_out.rc_valid) {
        if (ap_out.use_raw_sticks) {
            memcpy(out->semantic_rc, ap_out.raw_semantic_rc, sizeof(out->semantic_rc));
            out->rc_valid = 1;
        } else {
            MspClient msp_map = *m;
            if (!isfinite(msp_map.battery_volts) || msp_map.battery_volts < HARDWARE_VBAT_CLIP_LO)
                msp_map.battery_volts = HARDWARE_VBAT_CLIP_LO;
            if (direct_ctrl_supported &&
                flight_map_direct(&msp_map, ap_out.action, &out->direct_throttle,
                                  out->direct_rates, out->applied_action) == 0) {
                memcpy(out->action, ap_out.action, sizeof(out->action));
                out->direct_ctrl_active = 1;
                out->semantic_rc[3] = (uint16_t)(1000.0f + 1000.0f * out->direct_throttle + 0.5f);
                out->semantic_rc[0] = (uint16_t)flight_rate_rc(&msp_map, 0, out->direct_rates[0]);
                out->semantic_rc[1] = (uint16_t)flight_rate_rc(&msp_map, 1, out->direct_rates[1]);
                out->semantic_rc[2] = (uint16_t)flight_rate_rc(&msp_map, 2, out->direct_rates[2]);
                out->rc_valid = 1;
            } else if (flight_map_action(&msp_map, ap_out.action, out->semantic_rc, out->applied_action) == 0) {
                memcpy(out->action, ap_out.action, sizeof(out->action));
                out->rc_valid = 1;
            }
        }
    }

    out->height_m = h->ap.eskf.z_arena_m;
    out->vel_fwd_m_s = h->ap.eskf.vel_body_fwd;
    out->vel_left_m_s = h->ap.eskf.vel_body_left;
    out->battery_filtered_v = h->ap.battery_filtered_v;
    out->flow_valid = h->ap.eskf.flow_valid;
    out->low_battery_latched = h->ap.low_battery_latched;
    out->last_impact_succeeded = h->ap.last_impact_succeeded;
    out->impact_count = h->ap.impact_count;
    out->miss_count = h->ap.miss_count;
    out->attack_attempts = h->ap.attack_attempts;
    out->turtle_attempts = h->ap.turtle_attempts;
    out->total_turtle_flips = h->ap.total_turtle_flips;
    out->d_standoff_m = ap_out.d_standoff_m;
    out->speed_capped_by_tw = ap_out.speed_capped_by_tw;
    out->impact_speed_est_m_s = ap_out.impact_speed_est_m_s;
    out->k_hat = ap_out.k_hat;
    out->sigma_lat_m = ap_out.sigma_lat_m;
    out->sigma_z_m = ap_out.sigma_z_m;
    out->baro_valid = h->ap.eskf.baro_valid;
    out->baro_z_m = h->ap.eskf.baro_z_m;
    out->baro_bias_m = h->ap.eskf.baro_bias_m;
    out->baro_veto_count = h->ap.eskf.baro_veto_count;
    out->vib_fwd_floor_g = h->ap.vib_fwd_floor_g;
    out->vib_tot_floor_g = h->ap.vib_tot_floor_g;
    out->outpost_locked = h->ap.eskf.outpost.locked;
    out->outpost_omega_sign = h->ap.eskf.outpost.omega_sign;
    out->outpost_fit_rms_m = h->ap.eskf.outpost.fit_rms_m;
    out->outpost_strike_plate = h->ap.outpost_strike_plate;

    strncpy(out->state_name, autopilot_state_name(ap_out.state), sizeof(out->state_name) - 1);
    strncpy(out->mode_name, "autopilot", sizeof(out->mode_name) - 1);
    if (ap_out.reason) strncpy(out->reason, ap_out.reason, sizeof(out->reason) - 1);
    return 0;
}
