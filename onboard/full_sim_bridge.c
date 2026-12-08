/* Full onboard C simulation bridge exposing BOTH:
 *   1. Real onboard vision pipeline: vision_detect_nv12() + camera_measure_target()
 *      + camera_sensor_to_policy_uv() on rendered 640x480 NV12 frames.
 *   2. Real onboard dual-mode control pipeline (exact drone_shadow.c logic):
 *      - mode=0 (--mission): mission_control.c + vertical_estimator.c +
 *        target_guard (5 frames / 160 ms) + MTF02 alignment=8 + flight_control.c
 *        + optional s55 approach policy.
 *      - mode=1 (s55_hold): position_hold.c (prefilter + ADRC/LESO) +
 *        flight_policy.c (temporal s55 neural policy) + flight_safety.c +
 *        350 ms coasting holdoff + 220 ms terminal_coast + flight_control.c.
 */
#include "camera_model.h"
#include "control_guard.h"
#include "flight_control.h"
#include "flight_policy.h"
#include "flight_safety.h"
#include "hardware_config.h"
#include "mission_control.h"
#include "msp.h"
#include "mtf02.h"
#include "position_hold.h"
#include "vision.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* ---------------- Vision C Bridge ---------------- */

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

int full_sim_vision_detect_nv12(void *ptr, const uint8_t *nv12, FullSimVisionOut *out)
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
    return 0;
}

/* ---------------- Dual-Mode Onboard Control Bridge ---------------- */

typedef struct {
    int mode; /* 0 = --mission, 1 = s55_hold */
    MissionController mc;
    PositionHold hold;
    HoldPrefilter prefilter;
    HoldSwitch hold_switch;
    FlightPolicy policy;
    FlightAlignment alignment;
    FlightSafety safety;
    ControlHandoff handoff;
    TargetGuard guard;
    MspClient msp;
    Mtf02Sample mtf;
    int last_session;
    int hold_failed;
    float last_vision_range_m;
    float last_valid_uv[2];
    uint64_t last_hold_search_ms;
    float hold_swept_deg;
    float hold_altitude_m;
    float last_sent_action[4];
    int s55_retreat_active;
    uint64_t s55_retreat_start_ms;
    uint64_t s55_last_impact_ms;
    float s55_retreat_traveled_m;
    float s55_retreat_yaw_deg;
    float s55_attack_yaw_deg;
    int s55_attack_yaw_valid;
    float s55_retreat_height_m;
    unsigned s55_impact_count;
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
    char mode_name[32];
    char reason[64];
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
    m->mission_supported = 1;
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
    m->battery_cells = 1;
    m->battery_valid = 1;
    m->battery_volts = 3.70f;
}

static void hold_rearm_visual_target_sim(const PositionHold *hold, TargetGuard *guard,
                                         uint64_t now_ms, int hold_eligible,
                                         int target_stable, unsigned stable_ms)
{
    if (!hold_eligible || !hold->active || hold->range_fault || !guard->loss_latched || !target_stable)
        return;
    target_guard_rearm(guard);
    target_guard_observe(guard, now_ms, 1, stable_ms);
}

void *full_sim_ctrl_create(int mode, float approach_speed_m_s, float low_battery_volts,
                           float impact_fwd_decel_g, unsigned max_turtle_attempts,
                           int use_s55_approach)
{
    FullSimCtrlCtx *h = (FullSimCtrlCtx *)calloc(1, sizeof(FullSimCtrlCtx));
    if (!h) return NULL;
    h->mode = mode ? 1 : 0;
    MissionConfig cfg;
    mission_config_default(&cfg);
    if (approach_speed_m_s >= 0.8f && approach_speed_m_s <= 3.5f) {
        cfg.approach_speed_m_s = approach_speed_m_s;
        cfg.ram_speed_m_s = approach_speed_m_s;
    }
    if (low_battery_volts >= 2.4f && low_battery_volts <= 4.2f)
        cfg.low_battery_volts = low_battery_volts;
    if (impact_fwd_decel_g >= 0.8f && impact_fwd_decel_g <= 10.0f)
        cfg.impact_fwd_decel_g = impact_fwd_decel_g;
    if (max_turtle_attempts > 0 && max_turtle_attempts <= 6)
        cfg.max_turtle_attempts = max_turtle_attempts;
    cfg.use_s55_approach = use_s55_approach ? 1 : 0;

    mission_reset(&h->mc, &cfg);
    position_hold_reset(&h->hold);
    position_hold_prefilter_reset(&h->prefilter);
    flight_policy_reset(&h->policy);
    flight_safety_reset(&h->safety);
    target_guard_reset(&h->guard);
    init_sim_msp(&h->msp);
    h->last_session = -1;
    h->last_vision_range_m = 30.0f;
    h->last_sent_action[0] = -1.0f;
    return h;
}

void full_sim_ctrl_destroy(void *ptr)
{
    free(ptr);
}

void full_sim_ctrl_set_params(
    void *ptr,
    float hold_altitude_m,
    float takeoff_altitude_m,
    float aim_altitude_m,
    float approach_speed_m_s,
    float search_yaw_rate_deg_s,
    float hit_retreat_dist_m,
    float retreat_speed_m_s,
    float low_battery_volts,
    float impact_fwd_decel_g,
    int max_turtle_attempts,
    int use_s55_approach)
{
    FullSimCtrlCtx *h = (FullSimCtrlCtx *)ptr;
    if (!h) return;
    MissionConfig cfg = h->mc.cfg;
    if (isfinite(hold_altitude_m)) {
        if (hold_altitude_m >= 0.25f && hold_altitude_m <= 3.0f) {
            h->hold_altitude_m = hold_altitude_m;
            cfg.search_altitude_m = hold_altitude_m;
        } else if (hold_altitude_m <= 0.0f) {
            h->hold_altitude_m = 0.0f;
            cfg.search_altitude_m = 0.0f;
        }
    }
    if (isfinite(takeoff_altitude_m) && takeoff_altitude_m >= 0.25f && takeoff_altitude_m <= 3.0f)
        cfg.takeoff_altitude_m = takeoff_altitude_m;
    if (isfinite(aim_altitude_m)) {
        if (aim_altitude_m >= 0.30f && aim_altitude_m <= 3.0f)
            cfg.aim_altitude_m = aim_altitude_m;
        else if (aim_altitude_m <= 0.0f)
            cfg.aim_altitude_m = 0.0f;
    }
    if (isfinite(approach_speed_m_s) && approach_speed_m_s >= 0.8f && approach_speed_m_s <= 3.5f) {
        cfg.approach_speed_m_s = approach_speed_m_s;
        cfg.ram_speed_m_s = approach_speed_m_s;
    }
    if (isfinite(search_yaw_rate_deg_s) && search_yaw_rate_deg_s >= 0.0f && search_yaw_rate_deg_s <= 160.0f)
        cfg.search_yaw_rate_deg_s = search_yaw_rate_deg_s;
    if (isfinite(hit_retreat_dist_m) && hit_retreat_dist_m >= 0.5f && hit_retreat_dist_m <= 3.5f)
        cfg.hit_retreat_dist_m = hit_retreat_dist_m;
    if (isfinite(retreat_speed_m_s) && retreat_speed_m_s >= 0.3f && retreat_speed_m_s <= 2.2f)
        cfg.retreat_speed_m_s = retreat_speed_m_s;
    if (isfinite(low_battery_volts) && low_battery_volts >= 2.4f && low_battery_volts <= 4.2f)
        cfg.low_battery_volts = low_battery_volts;
    if (isfinite(impact_fwd_decel_g) && impact_fwd_decel_g >= 0.8f && impact_fwd_decel_g <= 8.0f)
        cfg.impact_fwd_decel_g = impact_fwd_decel_g;
    if (max_turtle_attempts >= 0 && max_turtle_attempts <= 6)
        cfg.max_turtle_attempts = (unsigned)max_turtle_attempts;
    if (use_s55_approach >= 0)
        cfg.use_s55_approach = use_s55_approach ? 1 : 0;

    h->mc.cfg = cfg;
    if (h->mc.state == MISSION_IDLE) {
        h->mc.height_target_m = cfg.takeoff_altitude_m;
        h->mc.search_altitude_m = (cfg.search_altitude_m >= 0.25f)
            ? cfg.search_altitude_m
            : fmaxf(0.65f, cfg.takeoff_altitude_m - 0.16f);
    } else if (h->mc.state == MISSION_SEARCH && cfg.search_altitude_m >= 0.25f) {
        h->mc.search_altitude_m = cfg.search_altitude_m;
    }
    if (h->hold.active && !h->hold.landing_active && h->hold_altitude_m >= 0.25f) {
        h->hold.height_target_m = h->hold_altitude_m;
    }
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
    int vis_valid,
    int vis_new_frame,
    int camera_fault,
    float vis_u,
    float vis_v,
    float vis_range_m,
    float vis_lamp_px,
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
    m->snapshot_sample_ms = (double)now_ms;
    m->attitude_sample_ms = now_ms >= 19 ? (double)(now_ms - 19) : 0.0;
    m->gyro_sample_ms = now_ms >= 14 ? (double)(now_ms - 14) : 0.0;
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
        m->mission_supported = 1;
        m->last_mission_ms = now_ms;
        m->mission_fc_flags = DRONE_MISSION_FLAG_ACCEL_VALID |
                              (fc_crashflip ? DRONE_MISSION_FLAG_CRASHFLIP_ACTIVE : 0) |
                              (fc_interlock && human_arm && human_override ? DRONE_MISSION_FLAG_INTERLOCK_OK : 0) |
                              (fc_armed ? DRONE_MISSION_FLAG_ARMED : 0);
        m->mission_accel_g[0] = acc_bx_g;
        m->mission_accel_g[1] = acc_by_g;
        m->mission_accel_g[2] = acc_bz_g;
        m->mission_impact_peak_g = impact_peak_g;
        m->mission_forward_decel_peak_g = forward_decel_peak_g;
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
        h->mtf.flow_delay_ms = 35.0f;
        h->mtf.valid = flow_quality > 0;
        h->mtf.received_ms = now_ms;
        h->mtf.received_us = now_ms * 1000ULL;
    }

    float gravity[3], aligned_gravity[3];
    flight_gravity(roll_deg, pitch_deg, gravity);
    memcpy(aligned_gravity, gravity, sizeof(gravity));
    float rates[3] = {wx_rad_s, wy_rad_s, wz_rad_s};
    float raw_uv[2] = {vis_u, vis_v};
    float uv[2] = {vis_u, vis_v};
    int vis_ok = (vis_valid && !camera_fault);
    double image_ms = now_ms >= 43 ? (double)(now_ms - 43) : 0.0;
    if (flight_align_ms(&h->alignment, m, (double)now_ms, image_ms,
                        raw_uv, aligned_gravity, uv) != 0) {
        memcpy(aligned_gravity, gravity, sizeof(gravity));
        uv[0] = vis_u;
        uv[1] = vis_v;
    }

    /* Always step s55 temporal policy so it stays warm for both modes */
    float s55_action[4] = {-1.0f, 0.0f, 0.0f, 0.0f};
    int s55_valid = 0;
    if (vis_new_frame) {
        s55_valid = (flight_policy_step(&h->policy, m, (double)now_ms * 1e-3,
                                        aligned_gravity, rates, uv, vis_ok,
                                        vis_range_m, s55_action) == 0);
    }

    /* ---------------- MODE 0: --mission ---------------- */
    if (h->mode == 0) {
        strncpy(out->mode_name, "mission", sizeof(out->mode_name) - 1);
        target_guard_observe_frame(&h->guard, now_ms, vis_new_frame, vis_ok, 160);
        if (h->guard.loss_latched && vis_ok) {
            target_guard_rearm(&h->guard);
            target_guard_observe_frame(&h->guard, now_ms, vis_new_frame, 1, 160);
        }

        const int holding_disarm =
            h->mc.state == MISSION_GROUND_RECOVER ||
            h->mc.state == MISSION_TURTLE_PREP ||
            h->mc.state == MISSION_TURTLE_FLIP ||
            h->mc.state == MISSION_TURTLE_SETTLE ||
            h->mc.state == MISSION_LANDED_DONE ||
            h->mc.state == MISSION_FAULT_DISARM;
        const uint8_t safe_mode = holding_disarm ? DRONE_FC_MODE_HOLD_DISARM : DRONE_FC_MODE_NORMAL;
        const char *mblock = control_block_reason(m, 5, now_ms, 1);
        if (!mblock) {
            const char *map_block = flight_mapping_block_reason(m, now_ms);
            const int mission_active = h->mc.state != MISSION_IDLE;
            if (map_block && !(strcmp(map_block, "battery_invalid") == 0 &&
                               (mission_active || holding_disarm))) {
                mblock = map_block;
            }
        }
        if (mblock) {
            out->rc_valid = 0;
            out->fc_mode = safe_mode;
            if (!human_override) {
                MissionConfig kept = h->mc.cfg;
                mission_reset(&h->mc, &kept);
            }
            out->state = (int)h->mc.state;
            strncpy(out->reason, mblock, sizeof(out->reason) - 1);
            out->height_m = (h->mc.height_m > 0.0f) ? h->mc.height_m :
                            ((h->mtf.range_valid && -gravity[2] > 0.55f) ?
                             h->mtf.distance_mm * 0.001f * (-gravity[2]) : 0.0f);
            out->battery_filtered_v = h->mc.battery_filtered_v;
            out->impact_count = h->mc.impact_count;
            out->miss_count = h->mc.miss_count;
            out->total_turtle_flips = h->mc.total_turtle_flips;
            if (vis_new_frame) {
                float stopped[4] = {-1.0f, 0.0f, 0.0f, 0.0f};
                flight_policy_sent(&h->policy, stopped);
            }
            return 0;
        }

        MissionVisionInput mvis = {
            .present = vis_ok,
            .stable = (vis_new_frame && vis_ok &&
                       h->guard.valid_streak >= 5 && now_ms - h->guard.valid_since_ms >= 160),
            .new_frame = vis_new_frame,
            .camera_fault = camera_fault,
            .lamp_pair = (vis_lamp_px > 0.5f) ? 1 : (vis_ok ? 2 : 0),
            .uv = {uv[0], uv[1]},
            .range_m = vis_range_m,
            .lamp_px = vis_lamp_px
        };

        MissionOutput mo;
        if (mission_step(&h->mc, now_ms, m, &h->mtf, MTF02_CONFIGURED_ALIGNMENT, 0.0f,
                         &mvis, s55_action, s55_valid, &mo) != 0)
            return -1;

        out->rc_valid = mo.rc_valid;
        out->use_raw_sticks = mo.use_raw_sticks;
        out->fc_mode = mo.fc_mode;
        out->state = (int)mo.state;
        out->s55_active = (h->mc.cfg.use_s55_approach && mo.state == MISSION_APPROACH && s55_valid);
        if (mo.rc_valid) {
            if (mo.use_raw_sticks) {
                memcpy(out->semantic_rc, mo.raw_semantic_rc, sizeof(out->semantic_rc));
                out->action[0] = -1.0f;
                out->applied_action[0] = -1.0f;
            } else {
                memcpy(out->action, mo.action, sizeof(out->action));
                MspClient m_map = *m;
                if (!isfinite(m_map.battery_volts) || m_map.battery_volts < 2.65f)
                    m_map.battery_volts = 2.65f;
                if (flight_map_action(&m_map, mo.action, out->semantic_rc, out->applied_action) != 0) {
                    out->rc_valid = 0;
                }
            }
        }
        if (vis_new_frame) {
            float sent[4] = {-1.0f, 0.0f, 0.0f, 0.0f};
            if (out->rc_valid) memcpy(sent, out->applied_action, sizeof(sent));
            flight_policy_sent(&h->policy, sent);
        }
        out->height_m = h->mc.height_m;
        out->vel_fwd_m_s = h->mc.vel_fwd_m_s;
        out->vel_left_m_s = h->mc.vel_left_m_s;
        out->battery_filtered_v = h->mc.battery_filtered_v;
        out->flow_valid = h->mc.flow_valid;
        out->low_battery_latched = h->mc.low_battery_latched;
        out->last_impact_succeeded = h->mc.last_impact_succeeded;
        out->impact_count = h->mc.impact_count;
        out->miss_count = h->mc.miss_count;
        out->attack_attempts = h->mc.attack_attempts;
        out->turtle_attempts = h->mc.turtle_attempts;
        out->total_turtle_flips = h->mc.total_turtle_flips;
        if (mo.reason) {
            strncpy(out->reason, mo.reason, sizeof(out->reason) - 1);
            out->reason[sizeof(out->reason) - 1] = '\0';
        }
        return 0;
    }

    /* ---------------- MODE 1: s55_hold (exact drone_shadow.c default mode) ---------------- */
    strncpy(out->mode_name, "s55_hold", sizeof(out->mode_name) - 1);
    target_guard_observe_frame(&h->guard, now_ms, vis_new_frame, vis_ok, 160);

    int session = msp_mode_active(m, 0) | (msp_mode_active(m, 50) << 1) | (msp_failsafe_active(m) << 2);
    if (!msp_mode_active(m, 0))
        position_hold_prefilter_reset(&h->prefilter);
    if (session != h->last_session) {
        target_guard_rearm(&h->guard);
        flight_safety_reset(&h->safety);
        position_hold_reset(&h->hold);
        h->hold_failed = 0;
        h->last_vision_range_m = 30.0f;
        h->last_hold_search_ms = 0;
        h->hold_swept_deg = 0.0f;
        h->s55_retreat_active = 0;
        h->s55_retreat_start_ms = 0;
        h->s55_last_impact_ms = 0;
        h->s55_retreat_traveled_m = 0.0f;
        h->s55_attack_yaw_valid = 0;
        h->s55_impact_count = 0;
        memset(&h->hold_switch, 0, sizeof(h->hold_switch));
    }
    if ((session & 3) != (h->last_session & 3))
        memset(&h->handoff, 0, sizeof(h->handoff));
    h->last_session = session;

    position_hold_prefilter_observe(&h->prefilter, &h->mtf, now_ms, m,
                                    MTF02_CONFIGURED_ALIGNMENT, 0.0f);

    const char *block_reason = control_block_reason(m, 5, now_ms, 1);
    if (!block_reason && !msp_mode_active(m, 0)) block_reason = "disarmed";
    if (!block_reason) {
        const char *map_block = flight_mapping_block_reason(m, now_ms);
        if (map_block && !(strcmp(map_block, "battery_invalid") == 0 &&
                           (h->hold.active || msp_mode_active(m, 0)) &&
                           m->battery_cells == 1 && m->battery_volts >= 1.8f))
            block_reason = map_block;
    }

    MspClient msp_map = *m;
    if (msp_mode_active(m, 0) && (!isfinite(msp_map.battery_volts) || msp_map.battery_volts < 2.65f))
        msp_map.battery_volts = 2.65f;

    const int hold_eligible = (!block_reason);
    const char *visual_reason = control_visual_block_reason(0, s55_valid || h->policy.initialized, 1, !camera_fault);
    const int target_present = (!visual_reason && h->guard.current_valid);
    if (target_present && isfinite(vis_range_m) && vis_range_m > 0.05f && vis_range_m < 15.0f) {
        h->last_vision_range_m = vis_range_m;
        h->last_valid_uv[0] = uv[0];
        h->last_valid_uv[1] = uv[1];
        if (!h->s55_attack_yaw_valid && vis_range_m >= 1.20f) {
            float bearing_deg = atanf(uv[0] * 0.85408138f) * 57.2957795f;
            h->s55_attack_yaw_deg = m->yaw_deg + bearing_deg;
            while (h->s55_attack_yaw_deg > 180.0f) h->s55_attack_yaw_deg -= 360.0f;
            while (h->s55_attack_yaw_deg < -180.0f) h->s55_attack_yaw_deg += 360.0f;
            h->s55_attack_yaw_valid = 1;
        }
    }
    /* Keep s55 inside its <=2.85 m training envelope; beyond 2.85 m hold aligns first */
    const int target_in_s55_range = !isfinite(vis_range_m) || vis_range_m <= 2.85f;
    const int target_stable = vis_new_frame && target_present && target_in_s55_range &&
                              h->guard.valid_streak >= 5 &&
                              now_ms - h->guard.valid_since_ms >= 160 && !h->hold.range_fault;
    const int hold_height_ready = position_hold_height_ready(&h->mtf, now_ms, m);
    if (hold_eligible && !h->hold_switch.ready && hold_height_ready &&
        h->prefilter.height_ready_since_ms && now_ms >= h->prefilter.height_ready_since_ms) {
        h->hold_switch.ready = 1;
        h->hold_switch.ready_since_ms = h->prefilter.height_ready_since_ms;
    }
    hold_rearm_visual_target_sim(&h->hold, &h->guard, now_ms, hold_eligible, target_stable, 160);

    const long long vision_loss_ms = target_guard_loss_ms(&h->guard, now_ms);
    const int close_coast_ms = (h->last_vision_range_m <= 1.25f) ? 450 : 350;

    /* Continuous-strike supervisor for s55_hold:
     * Detect physical armor/wall impact (via BMI270 linear deceleration) or
     * close-range visual blind-zone stall, pull back cleanly with position_hold
     * to standoff distance at aim height, then re-engage s55 for the next strike. */
    if (hold_eligible && !h->s55_retreat_active &&
        (h->guard.acquired || target_guard_coasting(&h->guard)) &&
        (now_ms >= h->s55_last_impact_ms + 650)) {
        float lin_mag_g = 0.0f, fwd_dec_g = 0.0f;
        if (m->mission_supported) {
            lin_mag_g = m->mission_impact_peak_g;
            fwd_dec_g = m->mission_forward_decel_peak_g;
        } else if (m->accel_valid) {
            float lx = m->accel_body_g[0] + gravity[0];
            float ly = m->accel_body_g[1] + gravity[1];
            float lz = m->accel_body_g[2] + gravity[2];
            lin_mag_g = sqrtf(lx * lx + ly * ly + lz * lz);
            fwd_dec_g = fmaxf(0.0f, -lx);
        }
        const float impact_thresh = fminf(1.05f, fmaxf(0.85f, h->mc.cfg.impact_fwd_decel_g * 0.55f));
        const float g_tilt_cos = -gravity[2];
        const float g_gyro_norm = sqrtf(rates[0] * rates[0] + rates[1] * rates[1] + rates[2] * rates[2]);
        const int impact_kick = (g_tilt_cos < 0.78f || g_gyro_norm > 5.5f);
        /* Do not gate BMI270/attitude impact detection on last_vision_range_m: a single-frame
         * close-range reflection glitch (r > 3m at d = 0.25m) must never mask a collision. */
        const int impact_hit = (fwd_dec_g >= impact_thresh || lin_mag_g >= 1.75f || impact_kick);
        const int close_miss = (h->last_vision_range_m <= 1.25f &&
                                target_guard_coasting(&h->guard) &&
                                vision_loss_ms >= 380);
        if (impact_hit || close_miss) {
            h->s55_retreat_active = 1;
            h->s55_retreat_start_ms = now_ms;
            h->s55_last_impact_ms = now_ms;
            h->s55_retreat_traveled_m = 0.0f;
            h->s55_retreat_yaw_deg = h->s55_attack_yaw_valid ? h->s55_attack_yaw_deg : m->yaw_deg;
            float z_aim = (h->mc.cfg.aim_altitude_m >= 0.30f) ? h->mc.cfg.aim_altitude_m :
                          ((h->hold_altitude_m >= 0.25f) ? h->hold_altitude_m : 1.00f);
            h->s55_retreat_height_m = fminf(2.0f, fmaxf(0.45f, z_aim - 0.04f));
            if (impact_hit) ++h->s55_impact_count;
            target_guard_disengage(&h->guard);
            flight_policy_reset(&h->policy);
        }
    }
    if (h->s55_retreat_active) {
        const uint64_t ret_elapsed = (now_ms >= h->s55_retreat_start_ms) ? (now_ms - h->s55_retreat_start_ms) : 0;
        const float ret_target = fminf(1.60f, fmaxf(0.92f, h->mc.cfg.hit_retreat_dist_m));
        const int dist_reached = (target_present && isfinite(vis_range_m) && vis_range_m >= ret_target) ||
                                 (h->s55_retreat_traveled_m >= ret_target * 1.15f);
        if (!hold_eligible ||
            (ret_elapsed >= 320 && dist_reached && target_present && fabsf(uv[0]) <= 0.16f) ||
            ret_elapsed >= 3400) {
            h->s55_retreat_active = 0;
            if (hold_eligible) {
                target_guard_rearm(&h->guard);
                flight_policy_reset(&h->policy);
            }
        }
    }

    const int hold_target_present = !h->s55_retreat_active &&
        ((target_present && target_in_s55_range) ||
         (target_guard_coasting(&h->guard) && vision_loss_ms >= 0 && vision_loss_ms < close_coast_ms));
    int hold_request = h->s55_retreat_active ? 1 :
        position_hold_select(&h->hold_switch, now_ms, hold_eligible,
                             hold_target_present, target_stable,
                             hold_height_ready, h->hold.active);
    if ((!hold_eligible || (target_stable && !h->s55_retreat_active)) && !h->handoff.released) {
        position_hold_reset(&h->hold);
        h->hold_failed = 0;
    }
    if (camera_fault && hold_eligible && h->hold.active)
        position_hold_request_landing(&h->hold, now_ms, "camera_fault_landing");

    if (!block_reason) block_reason = visual_reason;
    if (block_reason) target_guard_disengage(&h->guard);
    else block_reason = target_guard_block_reason(&h->guard);

    if (!hold_eligible && block_reason &&
        strcmp(block_reason, "target_not_stable") &&
        strcmp(block_reason, "target_loss_latched") &&
        strcmp(block_reason, "angle_mode_conflict"))
        flight_safety_reset(&h->safety);

    int pos_hold_cmd = 0;
    float safe_action[4] = {-1.0f, 0.0f, 0.0f, 0.0f};
    float mapped_action[4] = {-1.0f, 0.0f, 0.0f, 0.0f};
    uint16_t semantic[4] = {1500, 1500, 1500, 1000};

    if (hold_eligible && hold_request == 1) {
        float hold_dt = (h->last_hold_search_ms && now_ms > h->last_hold_search_ms &&
                         now_ms - h->last_hold_search_ms <= 100) ?
                        (now_ms - h->last_hold_search_ms) * 0.001f : 0.0142857f;
        h->last_hold_search_ms = now_ms;
        const uint64_t ret_elapsed_ms = (h->s55_retreat_active && now_ms >= h->s55_retreat_start_ms) ?
                                        (now_ms - h->s55_retreat_start_ms) : 0;
        const float tilt_cos = fminf(1.0f, fmaxf(-1.0f, -gravity[2]));
        const float gyro_norm = sqrtf(rates[0] * rates[0] + rates[1] * rates[1] + rates[2] * rates[2]);
        const int retreat_stabilizing = h->s55_retreat_active &&
            (ret_elapsed_ms < 220 || tilt_cos < 0.90f || gyro_norm > 2.8f || !hold_height_ready);
        if (retreat_stabilizing) {
            /* Arrest post-impact bounce & apply crisp nose-up pull-back off the Base lip
             * without tripping position_hold's initial ToF/tilt guards. */
            float pitch_now = asinf(fminf(0.95f, fmaxf(-0.95f, gravity[0])));
            float roll_now = asinf(fminf(0.95f, fmaxf(-0.95f, -gravity[1])));
            float tp = (tilt_cos >= 0.88f) ? -0.24f : 0.0f;
            float r_rate = fminf(2.4f, fmaxf(-2.4f, 4.2f * (0.0f - roll_now) - 0.18f * rates[0]));
            float p_rate = fminf(2.4f, fmaxf(-2.4f, 4.2f * (tp - pitch_now) - 0.18f * rates[1]));
            if (target_present) {
                float bearing_deg = atanf(uv[0] * 0.85408138f) * 57.2957795f;
                h->s55_retreat_yaw_deg = m->yaw_deg + bearing_deg;
                while (h->s55_retreat_yaw_deg > 180.0f) h->s55_retreat_yaw_deg -= 360.0f;
                while (h->s55_retreat_yaw_deg < -180.0f) h->s55_retreat_yaw_deg += 360.0f;
            }
            float y_err = h->s55_retreat_yaw_deg - m->yaw_deg;
            while (y_err > 180.0f) y_err -= 360.0f;
            while (y_err < -180.0f) y_err += 360.0f;
            float y_rate = fminf(1.8f, fmaxf(-1.8f, -2.2f * y_err * 0.0174532925f - 0.25f * rates[2]));
            /* Never climb on Base-lip ToF readings during post-impact recovery;
             * slightly below hover (0.97x) arrests upward armor-bevel bounce cleanly. */
            float f_hov = 0.97f * FLIGHT_MASS_KG * 9.81f / fmaxf(0.65f, tilt_cos);
            h->s55_retreat_traveled_m += 0.90f * hold_dt;
            float rec_action[4] = {
                fminf(1.0f, fmaxf(-1.0f, 2.0f * f_hov / FLIGHT_MAX_THRUST_N - 1.0f)),
                r_rate / FLIGHT_MAX_RATE_RAD_S,
                p_rate / FLIGHT_MAX_RATE_RAD_S,
                y_rate / FLIGHT_MAX_RATE_RAD_S
            };
            const float no_target[2] = {0.0f, 0.0f};
            if (tilt_cos > 0.50f &&
                !flight_safety_apply(&h->safety, now_ms, gravity, rates, no_target, 0.0f,
                                     FLIGHT_SAFETY_POSITION_HOLD, rec_action, safe_action) &&
                !flight_map_action(&msp_map, safe_action, semantic, mapped_action)) {
                pos_hold_cmd = 1;
            } else if (!flight_map_action(&msp_map, rec_action, semantic, mapped_action)) {
                memcpy(safe_action, rec_action, sizeof(safe_action));
                pos_hold_cmd = 1;
            }
            position_hold_reset(&h->hold);
        } else {
            if (h->hold.active && !h->hold.landing_active && !h->hold.range_fault) {
                if (h->s55_retreat_active) {
                    const float base_yaw = h->s55_attack_yaw_valid ? h->s55_attack_yaw_deg : h->s55_retreat_yaw_deg;
                    float lateral_bias = 0.0f;
                    if (target_present) {
                        float bearing_deg = atanf(uv[0] * 0.85408138f) * 57.2957795f;
                        float aim_yaw = m->yaw_deg + bearing_deg;
                        float diff = aim_yaw - base_yaw;
                        while (diff > 180.0f) diff -= 360.0f;
                        while (diff < -180.0f) diff += 360.0f;
                        /* If target is to our right (diff > 0), step slightly right while retreating
                         * so we re-center onto the armor normal axis instead of drifting obliquely. */
                        lateral_bias = fminf(0.75f, fmaxf(-0.75f, diff * 0.0174532925f * 2.4f));
                        diff = fminf(26.0f, fmaxf(-26.0f, diff));
                        h->hold.yaw_hold_deg = base_yaw + diff;
                        while (h->hold.yaw_hold_deg > 180.0f) h->hold.yaw_hold_deg -= 360.0f;
                        while (h->hold.yaw_hold_deg < -180.0f) h->hold.yaw_hold_deg += 360.0f;
                    } else if (ret_elapsed_ms >= 420) {
                        /* Sweep yaw +-42 deg around anchored attack axis (starting toward last bearing) */
                        float dir = (h->last_valid_uv[0] >= 0.0f) ? 1.0f : -1.0f;
                        float phase = (float)(ret_elapsed_ms - 420) * 0.0052f;
                        h->hold.yaw_hold_deg = base_yaw + dir * 42.0f * sinf(phase);
                        while (h->hold.yaw_hold_deg > 180.0f) h->hold.yaw_hold_deg -= 360.0f;
                        while (h->hold.yaw_hold_deg < -180.0f) h->hold.yaw_hold_deg += 360.0f;
                    } else {
                        h->hold.yaw_hold_deg = base_yaw;
                    }
                    h->hold.height_target_m = h->s55_retreat_height_m;
                    const float ret_target = fminf(1.60f, fmaxf(0.92f, h->mc.cfg.hit_retreat_dist_m));
                    const float ret_spd = fminf(1.80f, fmaxf(1.20f, h->mc.cfg.retreat_speed_m_s));
                    if (h->s55_retreat_traveled_m < ret_target * 1.35f &&
                        (h->hold.horizontal_mode == HOLD_HORIZONTAL_POSITION ||
                         h->hold.horizontal_mode == HOLD_HORIZONTAL_VELOCITY)) {
                        /* Retreat straight back along anchored attack_yaw (armor normal) + lateral recenter */
                        float yr = base_yaw * 0.0174532925f;
                        float step_back = ret_spd * hold_dt;
                        float step_right = lateral_bias * ret_spd * hold_dt;
                        h->hold.position_north_m += step_back * cosf(yr) + step_right * sinf(yr);
                        h->hold.position_east_m += step_back * sinf(yr) - step_right * cosf(yr);
                        h->s55_retreat_traveled_m += step_back;
                    }
                } else if (target_present) {
                    /* Center heading onto visible target and step closer if >2.85 m */
                    float bearing_deg = atanf(uv[0] * 0.85408138f) * 57.2957795f;
                    h->hold.yaw_hold_deg = m->yaw_deg + bearing_deg;
                    while (h->hold.yaw_hold_deg > 180.0f) h->hold.yaw_hold_deg -= 360.0f;
                    while (h->hold.yaw_hold_deg < -180.0f) h->hold.yaw_hold_deg += 360.0f;
                    if (vis_range_m > 2.85f &&
                        (h->hold.horizontal_mode == HOLD_HORIZONTAL_POSITION ||
                         h->hold.horizontal_mode == HOLD_HORIZONTAL_VELOCITY)) {
                        float yr = m->yaw_deg * 0.0174532925f;
                        h->hold.position_north_m -= 0.65f * cosf(yr) * hold_dt;
                        h->hold.position_east_m -= 0.65f * sinf(yr) * hold_dt;
                    }
                } else if (h->guard.have_valid && vision_loss_ms >= 450 && h->mc.cfg.search_yaw_rate_deg_s > 0.0f) {
                    /* Target was previously tracked and slipped out of FOV: sweep yaw toward last bearing.
                     * If we already anchored the armor attack axis, stay at aim height and scan around it. */
                    if (h->s55_attack_yaw_valid) {
                        h->hold.height_target_m = h->s55_retreat_height_m;
                        float phase = (float)(vision_loss_ms - 450) * 0.0025f;
                        h->hold.yaw_hold_deg = h->s55_attack_yaw_deg + 55.0f * sinf(phase);
                        while (h->hold.yaw_hold_deg > 180.0f) h->hold.yaw_hold_deg -= 360.0f;
                        while (h->hold.yaw_hold_deg < -180.0f) h->hold.yaw_hold_deg += 360.0f;
                    } else {
                        float dir = (h->last_valid_uv[0] >= 0.0f) ? 1.0f : -1.0f;
                        float yaw_spd = fminf(120.0f, fmaxf(10.0f, h->mc.cfg.search_yaw_rate_deg_s));
                        float dyaw = dir * yaw_spd * hold_dt;
                        h->hold.yaw_hold_deg += dyaw;
                        while (h->hold.yaw_hold_deg > 180.0f) h->hold.yaw_hold_deg -= 360.0f;
                        while (h->hold.yaw_hold_deg < -180.0f) h->hold.yaw_hold_deg += 360.0f;
                        h->hold_swept_deg += fabsf(dyaw);
                        if (h->hold_swept_deg >= 370.0f) {
                            h->hold_swept_deg = 0.0f;
                            if (h->hold_altitude_m >= 0.25f)
                                h->hold.height_target_m = h->hold_altitude_m;
                            else if (h->mc.cfg.aim_altitude_m >= 0.30f)
                                h->hold.height_target_m = fminf(2.0f, fmaxf(0.45f, h->mc.cfg.aim_altitude_m - 0.06f));
                            else
                                h->hold.height_target_m = (h->hold.height_target_m < 0.78f) ? 0.96f : 0.76f;
                        }
                    }
                }
            }
            float hold_rates[3] = {0.0f, 0.0f, 0.0f};
            int was_hold_active = h->hold.active;
            if (position_hold_step_prefiltered(&h->hold, &h->prefilter, &h->mtf,
                                               now_ms, m, MTF02_CONFIGURED_ALIGNMENT, 0.0f, hold_rates) == 0) {
                if (!was_hold_active && h->hold.active && !h->hold.landing_active) {
                    if (h->s55_retreat_active)
                        h->hold.height_target_m = h->s55_retreat_height_m;
                    else if (h->hold_altitude_m >= 0.25f)
                        h->hold.height_target_m = h->hold_altitude_m;
                }
                if (camera_fault)
                    position_hold_request_landing(&h->hold, now_ms, "camera_fault_landing");
                else if (h->s55_retreat_active && h->hold.landing_active) {
                    /* Do not abort into height_reference_landing on a Base-lip ToF step during retreat */
                    position_hold_reset(&h->hold);
                }
                float hold_action[4];
                hold_action[0] = 2.0f * h->hold.thrust_n / FLIGHT_MAX_THRUST_N - 1.0f;
                for (int axis = 0; axis < 3; ++axis)
                    hold_action[axis + 1] = hold_rates[axis] / FLIGHT_MAX_RATE_RAD_S;
                const float no_target[2] = {0.0f, 0.0f};
                if (!flight_safety_apply(&h->safety, now_ms, gravity, rates, no_target, 0.0f,
                                         FLIGHT_SAFETY_POSITION_HOLD, hold_action, safe_action) &&
                    !flight_map_action(&msp_map, safe_action, semantic, mapped_action)) {
                    pos_hold_cmd = 1;
                } else {
                    h->hold_switch.failed = 1;
                    h->hold.reason = "safety_or_mapping";
                }
            } else if (h->s55_retreat_active) {
                /* Momentary ToF glitch during retreat: keep gentle nose-up pull-back instead of aborting. */
                float f_hov = FLIGHT_MASS_KG * 9.81f / fmaxf(0.65f, tilt_cos);
                float rec_action[4] = {
                    fminf(1.0f, fmaxf(-1.0f, 2.0f * f_hov / FLIGHT_MAX_THRUST_N - 1.0f)),
                    0.0f, -0.05f, 0.0f
                };
                if (!flight_map_action(&msp_map, rec_action, semantic, mapped_action)) {
                    memcpy(safe_action, rec_action, sizeof(safe_action));
                    pos_hold_cmd = 1;
                }
            } else {
                h->hold_switch.failed = 1;
            }
        }
    }
    if (hold_eligible && (hold_request < 0 || h->hold_switch.failed)) {
        const char *hr = h->hold.reason;
        h->hold.active = 0;
        h->hold.reason = hr;
        h->hold_failed = 1;
        block_reason = "position_hold_sensor_or_command_invalid";
        target_guard_disengage(&h->guard);
    }

    int visual_cmd = 0;
    if (!block_reason && !pos_hold_cmd) {
        const int coasting = target_guard_coasting(&h->guard);
        const int term_coast = coasting && h->last_vision_range_m <= 1.25f &&
                               vision_loss_ms >= 0 && vision_loss_ms < 450;
        float cmd_action[4];
        FlightSafetyMode smode;
        if (term_coast) {
            /* Continuous-impact s55 policy uses its 1.07s temporal history through
             * close-range impact & rebound dropouts; pass s55_action directly with
             * continuous-strike safety envelope (no stale-uv FoV clamp). */
            memcpy(cmd_action, s55_action, sizeof(cmd_action));
            smode = FLIGHT_SAFETY_CONTINUOUS_STRIKE;
            out->terminal_coast = 1;
        } else {
            memcpy(cmd_action, s55_action, sizeof(cmd_action));
            smode = coasting ? FLIGHT_SAFETY_LEVEL_RECOVERY : FLIGHT_SAFETY_CONTINUOUS_STRIKE;
        }
        if (!flight_safety_apply(&h->safety, now_ms, aligned_gravity, rates, uv,
                                 vis_lamp_px, smode, cmd_action, safe_action) &&
            !flight_map_action(&msp_map, safe_action, semantic, mapped_action)) {
            visual_cmd = 1;
            target_guard_sent(&h->guard);
        } else {
            block_reason = "command_invalid";
            target_guard_disengage(&h->guard);
        }
    } else if (!pos_hold_cmd && !h->hold_failed && block_reason && hold_eligible &&
               (target_guard_coasting(&h->guard) || hold_height_ready) &&
               -gravity[2] > 0.5f && msp_map.battery_volts > 2.5f &&
               (!strcmp(block_reason, "target_not_stable") ||
                !strcmp(block_reason, "target_loss_latched") ||
                block_reason == visual_reason)) {
        const float wait_action[4] = {-1.0f, 0.0f, 0.0f, 0.0f};
        const float no_target[2] = {0.0f, 0.0f};
        if (!flight_safety_apply(&h->safety, now_ms, gravity, rates, no_target, 0.0f,
                                 FLIGHT_SAFETY_LEVEL_RECOVERY, wait_action, safe_action) &&
            !flight_map_action(&msp_map, safe_action, semantic, mapped_action)) {
            pos_hold_cmd = 1;
        }
    }

    int cmd_valid = control_handoff_allow(&h->handoff, pos_hold_cmd || visual_cmd);
    out->rc_valid = cmd_valid;
    out->fc_mode = DRONE_FC_MODE_NORMAL;
    out->hold_active = (cmd_valid && pos_hold_cmd);
    out->s55_active = (cmd_valid && visual_cmd);
    out->state = out->s55_active ? (out->terminal_coast ? 4 : 3) :
                 (out->hold_active ? (h->hold.landing_active ? 12 : 2) : 0);
    if (cmd_valid) {
        memcpy(out->semantic_rc, semantic, sizeof(out->semantic_rc));
        memcpy(out->action, safe_action, sizeof(out->action));
        memcpy(out->applied_action, mapped_action, sizeof(out->applied_action));
    }
    if (vis_new_frame) {
        float sent[4] = {-1.0f, 0.0f, 0.0f, 0.0f};
        if (cmd_valid) memcpy(sent, mapped_action, sizeof(sent));
        flight_policy_sent(&h->policy, sent);
    }

    out->height_m = h->hold.active ? h->hold.height_m :
                    ((h->mtf.range_valid && -gravity[2] > 0.55f) ?
                     h->mtf.distance_mm * 0.001f * (-gravity[2]) : 0.0f);
    out->vel_fwd_m_s = h->hold.velocity_north_m_s;
    out->vel_left_m_s = -h->hold.velocity_east_m_s;
    out->battery_filtered_v = battery_volts;
    out->flow_valid = (h->hold.horizontal_mode == HOLD_HORIZONTAL_POSITION ||
                       h->hold.horizontal_mode == HOLD_HORIZONTAL_VELOCITY);
    out->impact_count = h->s55_impact_count;
    const char *rsn = out->s55_active ? (out->terminal_coast ? "s55_terminal_coast" : "s55_visual_policy") :
                      (h->s55_retreat_active ? "s55_retreat" :
                      (out->hold_active ? (h->hold.reason ? h->hold.reason : "position_hold") :
                       (block_reason ? block_reason : "idle")));
    strncpy(out->reason, rsn, sizeof(out->reason) - 1);
    return 0;
}
