/* Ctypes bridge exposing the exact onboard C mission controller, real
 * control_block_reason/flight_mapping_block_reason guards, MTF02P alignment=8
 * (CW270_DEG_FLIP), 5-frame/160 ms RAW10 target_guard, and Betaflight RC mapper
 * to the 3D adversarial physics simulator. */
#include "mission_control.h"
#include "control_guard.h"
#include "flight_control.h"
#include "msp.h"
#include "mtf02.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    MissionController mc;
    TargetGuard guard;
    MspClient msp;
    Mtf02Sample mtf;
    uint64_t last_flow_rx_ms;
    uint64_t last_range_rx_ms;
} MissionSimHandle;

typedef struct {
    int rc_valid;
    int use_raw_sticks;
    int fc_mode;
    int state;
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
    char reason[64];
} MissionSimStepOut;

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

void *mission_sim_create(float approach_speed_m_s, float low_battery_volts,
                         float impact_fwd_decel_g, unsigned max_turtle_attempts)
{
    MissionSimHandle *h = (MissionSimHandle *)calloc(1, sizeof(MissionSimHandle));
    if (!h) return NULL;
    MissionConfig cfg;
    mission_config_default(&cfg);
    if (approach_speed_m_s >= 0.8f && approach_speed_m_s <= 3.5f) {
        cfg.approach_speed_m_s = approach_speed_m_s;
        cfg.ram_speed_m_s = approach_speed_m_s;
    }
    if (low_battery_volts >= 2.8f && low_battery_volts <= 4.2f)
        cfg.low_battery_volts = low_battery_volts;
    if (impact_fwd_decel_g >= 0.8f && impact_fwd_decel_g <= 10.0f)
        cfg.impact_fwd_decel_g = impact_fwd_decel_g;
    if (max_turtle_attempts > 0 && max_turtle_attempts <= 6)
        cfg.max_turtle_attempts = max_turtle_attempts;
    mission_reset(&h->mc, &cfg);
    target_guard_reset(&h->guard);
    init_sim_msp(&h->msp);
    return h;
}

void mission_sim_destroy(void *ptr)
{
    free(ptr);
}

int mission_sim_step(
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
    MissionSimStepOut *out)
{
    MissionSimHandle *h = (MissionSimHandle *)ptr;
    if (!h || !out) return -1;
    memset(out, 0, sizeof(*out));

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
    m->attitude_sample_ms = (double)now_ms;
    m->gyro_sample_ms = (double)now_ms;
    if (m->gyro_history_count == MSP_GYRO_HISTORY) {
        memmove(m->gyro_history, m->gyro_history + 1,
                sizeof(m->gyro_history) - sizeof(m->gyro_history[0]));
        --m->gyro_history_count;
    }
    m->gyro_history[m->gyro_history_count++] = (MspGyroSample){
        .time_ms = (double)now_ms,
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
        h->last_range_rx_ms = now_ms;
    }
    if (flow_new) {
        /* P1-2: Encode raw sensor rates using real hardware alignment=8 (CW270_DEG_FLIP:
         * X'=-Y, Y'=-X) so mission_control.c's exact case 8 path is exercised in sim! */
        h->mtf.flow_rate_x_rad_s = -flow_rate_y_rad_s;
        h->mtf.flow_rate_y_rad_s = -flow_rate_x_rad_s;
        h->mtf.flow_quality = (uint8_t)(flow_quality > 0 ? flow_quality : 0);
        h->mtf.flow_delta_ms = flow_dt_ms;
        h->mtf.flow_delta_us = (uint64_t)flow_dt_ms * 1000ULL;
        h->mtf.valid = flow_quality > 0;
        h->mtf.received_ms = now_ms;
        h->mtf.received_us = now_ms * 1000ULL;
        h->last_flow_rx_ms = now_ms;
    }

    /* P1-2: Match real drone_shadow.c RAW10 stability requirement: 5 frames & 160 ms! */
    target_guard_observe_frame(&h->guard, now_ms, vis_new_frame, vis_valid && !camera_fault, 160);
    if (h->guard.loss_latched && vis_valid && !camera_fault) {
        target_guard_rearm(&h->guard);
        target_guard_observe_frame(&h->guard, now_ms, vis_new_frame, 1, 160);
    }

    /* Run real drone_shadow.c guards (control_block_reason + flight_mapping_block_reason) */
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
        out->height_m = h->mc.height_m;
        out->battery_filtered_v = h->mc.battery_filtered_v;
        out->impact_count = h->mc.impact_count;
        out->miss_count = h->mc.miss_count;
        out->total_turtle_flips = h->mc.total_turtle_flips;
        return 0;
    }

    MissionVisionInput mvis = {
        .present = (vis_valid && !camera_fault),
        .stable = (vis_new_frame && vis_valid && !camera_fault &&
                   h->guard.valid_streak >= 5 && now_ms - h->guard.valid_since_ms >= 160),
        .new_frame = vis_new_frame,
        .camera_fault = camera_fault,
        .lamp_pair = (vis_lamp_px > 0.5f) ? 1 : ((vis_valid && !camera_fault) ? 2 : 0),
        .uv = {vis_u, vis_v},
        .range_m = vis_range_m,
        .lamp_px = vis_lamp_px
    };

    MissionOutput mo;
    if (mission_step(&h->mc, now_ms, m, &h->mtf, MTF02_CONFIGURED_ALIGNMENT, 0.0f,
                     &mvis, NULL, 0, &mo) != 0)
        return -1;

    out->rc_valid = mo.rc_valid;
    out->use_raw_sticks = mo.use_raw_sticks;
    out->fc_mode = mo.fc_mode;
    out->state = (int)mo.state;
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
