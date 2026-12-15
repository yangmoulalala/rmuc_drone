/* Single-source real thrust map:
 *  - DRONE_HW_VERSION == 2: V2 2S 520mAh 105g fitted from LYIF722DUAL Blackbox
 *    (14901 airborne samples, bin RMSE 0.0245 N @ 7.6 V, T_ref(u) = 1.2671*u + 1.6493*u^2,
 *    peak 2.92 N @ 7.6 V, aligned with cfg/hardware-v2.json).
 *  - DRONE_HW_VERSION == 1: V1 1S 550mAh 110g calibrated to 2.05 N peak @ 3.5 V
 *    (aligned with cfg/hardware-current.json & cfg/drone-sim-profile.json).
 */
#ifndef DRONE_CANDIDATE_THRUST_MAP_H
#define DRONE_CANDIDATE_THRUST_MAP_H
#include "hardware_config.h"
#include <math.h>

#if DRONE_HW_VERSION == 2
#define CANDIDATE_THRUST_REF_V 7.6f
#define CANDIDATE_THRUST_MAX_N 2.92f
static inline float candidate_thrust_rc_us(float force_n, float voltage_v) {
    if (!(voltage_v > 0.0f) || !isfinite(voltage_v) || !isfinite(force_n)) return NAN;
    float y = fmaxf(force_n, 0.0f) * powf(CANDIDATE_THRUST_REF_V / voltage_v, 2.0f);
    float u;
    if (y < 0.64552425f) u = y * 0.54219496f;
    else if (y > 1.43619531f) u = 0.625f + (y - 1.43619531f) * 0.25272863f;
    else u = 2.0f * y / (1.2671f + sqrtf(1.60554241f + 6.5972f * y));
    return 1000.0f + 1000.0f * fminf(1.0f, fmaxf(0.0f, u));
}
static inline int candidate_thrust_in_support(float rc_us, float voltage_v) {
    return rc_us >= 1350.0f && rc_us <= 1625.0f &&
           voltage_v >= 6.80f && voltage_v <= 8.35f;
}
#else
#define CANDIDATE_THRUST_REF_V 3.5f
#define CANDIDATE_THRUST_MAX_N 2.05f
static inline float candidate_thrust_rc_us(float force_n, float voltage_v) {
    if (!(voltage_v > 0.0f) || !isfinite(voltage_v) || !isfinite(force_n)) return NAN;
    float y = fmaxf(force_n, 0.0f) * powf(CANDIDATE_THRUST_REF_V / voltage_v, 2.0f);
    float u;
    if (y < 1.03861505753f) u = y * 0.566138528166f;
    else if (y > 1.61069739841f) u = 0.776f + (y - 1.61069739841f) * 0.509899100359f;
    else u = 2.0f * y / (0.799001941082f + sqrtf(0.638404101853f + 6.58061358891f * y));
    return 1000.0f + 1000.0f * fminf(1.0f, fmaxf(0.0f, u));
}
static inline int candidate_thrust_in_support(float rc_us, float voltage_v) {
    return rc_us >= 1588.000000f && rc_us <= 1776.000000f &&
           voltage_v >= 3.040000f && voltage_v <= 3.410000f;
}
#endif

#endif
