/* s44 runtime adapter, copied from the frozen candidate without numeric changes.
 * Local ANGLE-flight IMU proxy only; tails and full thrust are assumptions.
 * Caller must supply measured battery volts. Policy action remains Newtons.
 */
#ifndef DRONE_CANDIDATE_THRUST_MAP_H
#define DRONE_CANDIDATE_THRUST_MAP_H
#include <math.h>
static inline float candidate_thrust_rc_us(float force_n, float voltage_v) {
    if (!(voltage_v > 0.0f) || !isfinite(voltage_v) || !isfinite(force_n)) return NAN;
    float y = fmaxf(force_n, 0.0f) * powf(3.5f / voltage_v, 2.0f);
    float u;
    if (y < 1.03861505753f) u = y * 0.566138528166f;
    else if (y > 1.61069739841f) u = 0.776f + (y - 1.61069739841f) * 0.188345673927f;
    else u = 2.0f*y / (0.799001941082f + sqrtf(0.638404101853f + 6.58061358891f*y));
    return 1000.0f + 1000.0f*fminf(1.0f, fmaxf(0.0f, u));
}
static inline int candidate_thrust_in_support(float rc_us, float voltage_v) {
    return rc_us >= 1588.000000f && rc_us <= 1776.000000f &&
           voltage_v >= 3.040000f && voltage_v <= 3.410000f;
}
#endif
