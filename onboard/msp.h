#ifndef DRONE_MSP_H
#define DRONE_MSP_H

#include "hardware_config.h"
#include <stdint.h>
#include <string.h>

#define MSP_BF_MULTIPLE 230
#define MSP_BF_ATTITUDE 108
#define MSP_BF_ALTITUDE 109
#define MSP_BF_STATUS 150
#define MSP_BF_BATTERY 130
#define MSP_BF_RX_CONFIG 44
#define MSP_BF_SENSOR_CONFIG 96
/* Standard BF packets have no FC timestamps or sequence IDs. Each command
 * has one outstanding request; timestamps below are conservative host times. */
#define MSP2_DRONE_STATE_SNAPSHOT 0x2F30
#define MSP2_DRONE_MISSION_STATE 0x2F31
#define MSP2_DRONE_DIRECT_CTRL 0x2F32
#define MSP_SNAPSHOT_PENDING 8
#define MSP_GYRO_HISTORY 32
#define MSP_SNAPSHOT_TIMEOUT_MS 60
#define MSP_ACCEL_COMMAND 102
#define MSP_ACCEL_HISTORY 32
#if DRONE_HW_VERSION == 2
#define MSP_DEFAULT_BAUD 2000000
#else
#define MSP_DEFAULT_BAUD 921600
#endif

#ifndef DRONE_FC_MODE_DEFINED
#define DRONE_FC_MODE_DEFINED
typedef enum {
    DRONE_FC_MODE_NORMAL = 0,
    DRONE_FC_MODE_CRASHFLIP = 1,
    DRONE_FC_MODE_HOLD_DISARM = 2
} DroneFcMissionMode;
#endif

#define DRONE_MISSION_FLAG_ACCEL_VALID      0x01
#define DRONE_MISSION_FLAG_CRASHFLIP_ACTIVE 0x02
#define DRONE_MISSION_FLAG_HOLD_DISARM      0x04
#define DRONE_MISSION_FLAG_INTERLOCK_OK     0x08
#define DRONE_MISSION_FLAG_ARMED            0x10
#define DRONE_MISSION_FLAG_BARO_VALID       0x20
#define DRONE_MISSION_FLAG_DIRECT_ACTIVE    0x40
#define DRONE_MISSION_FLAG_DIRECT_SUPPORTED 0x80
typedef struct { uint64_t time_ms; float up_m_s2; } MspAccelSample;

typedef struct { uint32_t id; uint64_t sent_ms; } MspSnapshotRequest;
typedef struct { double time_ms; float rates[3]; } MspGyroSample;

typedef struct {
    int fd;
    uint64_t bf_att_pending_ms, bf_att_retry_ms;
    uint64_t bf_multi_pending_ms, bf_multi_retry_ms;
    uint8_t bf_multi_ids[3], bf_multi_count;
    unsigned bf_multi_turn, bf_multi_timeouts;

    uint64_t bf_pair_att_ms, bf_pair_imu_ms;
    unsigned bf_att_timeouts, bf_imu_timeouts, bf_rejected;
    uint32_t arming_disabled_flags;
    uint8_t bf_rc_rates[3], bf_expo[3], bf_rates_type;
    uint16_t bf_rate_limit[3], bf_midrc;
    uint8_t bf_throttle_limit_type, bf_throttle_limit_percent, bf_thr_mid, bf_thr_expo, bf_thr_hover;
    int bf_rx_valid, bf_custom_snapshot;
    uint64_t last_bf_rx_ms;

    uint8_t state;
    uint8_t direction;
    uint8_t version;
    uint8_t flags;
    uint16_t command;
    uint16_t length;
    uint16_t last_message_length;
    uint16_t offset;
    uint8_t checksum;
    uint8_t payload[256];
    uint64_t last_rx_ms;
    uint64_t last_snapshot_ms;
    uint32_t snapshot_next_id;
    MspSnapshotRequest snapshot_pending[MSP_SNAPSHOT_PENDING];
    unsigned snapshot_requests, snapshot_timeouts;
    MspGyroSample gyro_history[MSP_GYRO_HISTORY];
    unsigned gyro_history_count;
    float accel_body_g[3], accel_up_m_s2;
    int accel_valid;
    uint64_t last_accel_ms, accel_pending_ms, accel_retry_after_ms;
    unsigned accel_count, accel_rejected, accel_timeouts, accel_rtt_ms;
    MspAccelSample accel_history[MSP_ACCEL_HISTORY];
    unsigned accel_history_count;
    uint32_t snapshot_fc_us;
    /* FC-clock sample timing for estimation, distinct from conservative
     * last_* safety clocks. Anchored within each request/receipt interval;
     * fractional milliseconds preserve the FC's actual sample spacing. */
    double snapshot_sample_ms, attitude_sample_ms, gyro_sample_ms;
    unsigned snapshot_clock_adjustments;
    double snapshot_clock_shift_ms;
    unsigned snapshot_count, snapshot_rejected, snapshot_resets;
    uint32_t snapshot_attitude_age_us, snapshot_gyro_age_us;
    unsigned snapshot_rtt_ms;
    int snapshot_supported;
    uint64_t last_attitude_ms;
    uint64_t last_imu_ms;
    uint64_t last_modes_ms;
    uint64_t last_identity_ms;
    int attitude_valid;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float rates_rad_s[3];
    int imu_valid;
    uint8_t box_ids[64];
    int box_count;
    uint8_t active_modes[16];
    int active_modes_length;
    int api_major, api_minor;
    char fc_variant[5];
    int fc_major, fc_minor, fc_patch;
    char board[33];
    uint16_t rc[16];
    int rc_count;
    uint8_t rc_map[8];
    int rc_map_count;
    uint64_t last_rc_ms;
    unsigned replies;
    unsigned attitude_count, imu_count;
    unsigned errors;
    unsigned rc_ack_count;
    uint64_t last_rc_ack_ms;
    float battery_volts;
    int battery_cells, battery_valid;
    uint64_t last_battery_ms;
    uint8_t rc_expo, yaw_expo, rates[3], deadband, yaw_deadband;
    uint8_t rate_dynamics[6];
    int tuning_valid, deadband_valid, dynamics_valid;
    uint64_t last_tuning_ms, last_deadband_ms, last_dynamics_ms;
    /* Betaflight 0x2F31 mission telemetry & interlocked crashflip status */
    uint8_t mission_fc_flags;
    float mission_accel_g[3];
    float mission_impact_peak_g;
    float mission_forward_decel_peak_g;
    float mission_jerk_peak_g_s;
    uint32_t mission_fc_us;
    uint64_t last_mission_ms;
    int mission_supported;
    unsigned mission_count, mission_rejected;
    /* Onboard FC barometer (DPS310/BMP280 via 0x2F31 v2 or standard MSP_ALTITUDE 109) */
    float baro_alt_m;
    float baro_vario_m_s;
    int baro_valid;
    uint64_t last_baro_ms;
    unsigned baro_count;
    uint16_t direct_ctrl_seq;
    unsigned direct_ctrl_tx_count;
} MspClient;

static inline double msp_gyro_sample_ms(const MspClient *m)
{
    return m->gyro_sample_ms ? m->gyro_sample_ms : (double)m->last_imu_ms;
}

static inline double msp_attitude_sample_ms(const MspClient *m)
{
    return m->attitude_sample_ms ? m->attitude_sample_ms : (double)m->last_attitude_ms;
}

static inline int msp_is_betaflight(const MspClient *m)
{
    return !strcmp(m->fc_variant,"BTFL") && m->api_major==1 &&
           ((m->fc_major==4 && m->fc_minor==5 && m->api_minor==46) ||
            (m->fc_major==26 && m->fc_minor==6 && m->api_minor==48));
}
int msp_open_baud(MspClient *msp, const char *device, unsigned baud);
int msp_open(MspClient *msp, const char *device);
void msp_close(MspClient *msp);
int msp_send_request(MspClient *msp, uint16_t command);
int msp_send_mission_ctrl(MspClient *msp, uint8_t mode);
int msp_send_direct_ctrl(MspClient *msp, int active, float throttle_0_1,
                         const float rates_rad_s[3]);
int msp_set_raw_rc(MspClient *msp, const uint16_t channels[8]);
int msp_poll(MspClient *msp);
void msp_request_identity(MspClient *msp);
int msp_probe_bf_snapshot(MspClient *msp);
void msp_request_telemetry(MspClient *msp);
void msp_request_rc(MspClient *msp);
void msp_request_rx_map(MspClient *msp);
void msp_request_modes(MspClient *msp);
int msp_mode_active(const MspClient *msp, int permanent_id);
int msp_failsafe_active(const MspClient *msp);

#endif
