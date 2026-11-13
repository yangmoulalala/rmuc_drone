#ifndef DRONE_MSP_H
#define DRONE_MSP_H

#include <stdint.h>

typedef struct {
    int fd;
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
    uint64_t last_attitude_ms;
    uint64_t last_imu_ms;
    uint64_t last_modes_ms;
    uint64_t last_identity_ms;
    int attitude_valid;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float prev_roll_deg;
    float prev_pitch_deg;
    float prev_yaw_deg;
    uint64_t prev_attitude_ms;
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
} MspClient;

int msp_open(MspClient *msp, const char *device);
void msp_close(MspClient *msp);
int msp_send_request(MspClient *msp, uint16_t command);
int msp_set_raw_rc(MspClient *msp, const uint16_t channels[8]);
int msp_poll(MspClient *msp);
void msp_request_identity(MspClient *msp);
void msp_request_telemetry(MspClient *msp);
void msp_request_rc(MspClient *msp);
void msp_request_rx_map(MspClient *msp);
void msp_request_modes(MspClient *msp);
int msp_mode_active(const MspClient *msp, int permanent_id);

#endif
