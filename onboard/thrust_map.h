/* Single-source real 1S 550mAh thrust map calibrated to 2.05 N peak @ 3.5 V
 * (aligned with cfg/hardware-current.json & cfg/drone-sim-profile.json).
 * Local quadratic [0.588..0.776] -> [1.0386..1.6107] N; upper tail reaches
 * 2.05 N at u=1.0 (2000 us), eliminating the phantom 2.80 N extrapolation.
 */
#ifndef DRONE_CANDIDATE_THRUST_MAP_H
#define DRONE_CANDIDATE_THRUST_MAP_H
#include <math.h>
#define CANDIDATE_THRUST_REF_V 3.5f
#define CANDIDATE_THRUST_MAX_N 2.05f
static inline float candidate_thrust_rc_us(float force_n, float voltage_v) {
    if (!(voltage_v > 0.0f) || !isfinite(voltage_v) || !isfinite(force_n)) return NAN;
    float y = fmaxf(force_n, 0.0f) * powf(CANDIDATE_THRUST_REF_V / voltage_v, 2.0f);
    float u;
    if (y < 1.03861505753f) u = y * 0.566138528166f;
    else if (y > 1.61069739841f) u = 0.776f + (y - 1.61069739841f) * 0.509899100359f;
    else u = 2.0f*y / (0.799001941082f + sqrtf(0.638404101853f + 6.58061358891f*y));
    return 1000.0f + 1000.0f*fminf(1.0f, fmaxf(0.0f, u));
}
static inline int candidate_thrust_in_support(float rc_us, float voltage_v) {
    return rc_us >= 1588.000000f && rc_us <= 1776.000000f &&
           voltage_v >= 3.040000f && voltage_v <= 3.410000f;
}
#endif
