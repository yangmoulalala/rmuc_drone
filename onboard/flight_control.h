#ifndef DRONE_FLIGHT_CONTROL_H
#define DRONE_FLIGHT_CONTROL_H

#include "msp.h"

#include "hardware_config.h"
#include "thrust_map.h"
#define FLIGHT_MASS_KG HARDWARE_MASS_KG
#define FLIGHT_MAX_THRUST_N CANDIDATE_THRUST_MAX_N
#define FLIGHT_MAX_RATE_RAD_S 10.0f

/* BF 4.5.1/2026.6.2 Betaflight/Raceflight/KISS/Actual and legacy iNAV 10 curves.
 * axis 0/1/2 is roll/pitch/yaw; yaw RC is inverted by iNAV before its PID. */
float flight_rc_rate(const MspClient *msp, int axis, unsigned rc_us);
unsigned flight_rate_rc(const MspClient *msp, int axis, float rate_rad_s);
const char *flight_mapping_block_reason(const MspClient *msp, uint64_t now_ms);
int flight_map_action(const MspClient *msp, const float action[4],
                      uint16_t semantic_rc[4], float applied_action[4]);
int flight_map_direct(const MspClient *msp, const float action[4],
                      float *throttle_0_1_out, float rates_rad_s_out[3],
                      float applied_action[4]);
void flight_gravity(float roll_deg, float pitch_deg, float gravity[3]);

#endif
