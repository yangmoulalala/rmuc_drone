#include "flight_control.h"
#include "thrust_map.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

static float clip(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

/* BF 4.5.1 and 2026.6.2 fc/rc.c: deadband then normalization (no integer expo
 * quantization). All three axes have independent profiles. BF yaw uses the
 * default yaw_control_reversed=OFF convention, same negative PID yaw sign. */
static float bf_rate(const MspClient *m,int axis,unsigned pwm)
{
    if(axis<0 || axis>2 || m->bf_rates_type>3)return NAN;
    int d=axis==2?m->yaw_deadband:m->deadband;
    float v=clip((float)pwm-m->bf_midrc,-500,500);
    float x=copysignf(fmaxf(0,fabsf(v)-d)/(500-d),v);
    float a=fabsf(x),e=m->bf_expo[axis]*.01f,rate=m->bf_rc_rates[axis]*.01f;
    float super=m->rates[axis]*.01f,y;
    switch(m->bf_rates_type) {
    case 0:
        if(rate>2)rate+=14.54f*(rate-2);
        y=200*rate*x*(a*a*a*e+1-e)/clip(1-a*super,.01f,1);break;
    case 1:
        y=1000*rate*x*(1+e*(x*x-1))*(1+a*super);break;
    case 2:
        y=200*rate*x*(x*x*e+1-e)/clip(1-a*super,.01f,1);
        y=clip(y,-1998,1998);break;
    default: {
        float center=m->bf_rc_rates[axis]*10.0f;
        float movement=fmaxf(0,m->rates[axis]*10.0f-center);
        y=x*center+movement*a*(x*x*x*x*x*e+x*(1-e));break;
    }}
    y=clip(y,-m->bf_rate_limit[axis],m->bf_rate_limit[axis]);
    return y*(axis==2?-1:1)*.0174532925199433f;
}

/* Equivalent to iNAV getAxisRcCommand -> pidRcCommandToRate. The integer
 * division is intentional: applyDeadbandRescaled uses scaleRange(int32_t). */
float flight_rc_rate(const MspClient *m, int axis, unsigned rc_us)
{
    if(msp_is_betaflight(m))return bf_rate(m,axis,rc_us);
    int x = (int)rc_us - 1500;
    int deadband = axis == 2 ? m->yaw_deadband : m->deadband;
    int expo = axis == 2 ? m->yaw_expo : m->rc_expo;
    float t, command;
    if (axis < 0 || axis > 2 || deadband >= 500 || !m->rates[axis]) return NAN;
    if (x < -500) x = -500;
    if (x > 500) x = 500;
    if (abs(x) < deadband) x = 0;
    else if (x > 0) x = (x - deadband) * 500 / (500 - deadband);
    else if (x < 0) {
        /* scaleRange(x+deadband, -500+deadband, 0, -500, 0).
         * Do not replace with symmetric truncation: integer rounding differs. */
        x = (x + 500) * 500 / (500 - deadband) - 500;
    }
    t = x / 100.0f;
    command = (float)lrintf((2500.0f + expo * (t*t - 25.0f)) * t / 25.0f);
    if (axis == 2) command = -command;
    return command * (m->rates[axis] * 10.0f / 500.0f) * 0.01745329251994329577f;
}

unsigned flight_rate_rc(const MspClient *m, int axis, float rate)
{
    unsigned lo = 1000, hi = 2000, best;
    float wanted = axis == 2 ? -rate : rate;
    if (!isfinite(rate) || axis < 0 || axis > 2 || !m->rates[axis]) return 1500;
    if (rate == 0) return 1500;
    /* Search the discrete forward curve, so the returned integer PWM is the
     * closest realizable rate, including clipping at the profile's endpoints. */
    while (lo < hi) {
        unsigned mid = (lo + hi) / 2;
        float value = flight_rc_rate(m, axis, mid) * (axis == 2 ? -1 : 1);
        if (value < wanted) lo = mid + 1;
        else hi = mid;
    }
    best = lo;
    if (lo > 1000 && fabsf(flight_rc_rate(m, axis, lo-1)-rate) <
                     fabsf(flight_rc_rate(m, axis, lo)-rate)) best = lo-1;
    return best;
}

const char *flight_mapping_block_reason(const MspClient *m, uint64_t now)
{
    int bf=msp_is_betaflight(m);
    int direct_ok = bf && m->mission_supported &&
                    (m->mission_fc_flags & DRONE_MISSION_FLAG_DIRECT_SUPPORTED);
    if(bf && !direct_ok) {
        if(!m->tuning_valid || now<m->last_tuning_ms || now-m->last_tuning_ms>3000 ||
           !m->deadband_valid || now<m->last_deadband_ms || now-m->last_deadband_ms>3000 ||
           !m->bf_rx_valid || now<m->last_bf_rx_ms || now-m->last_bf_rx_ms>3000)
            return "rc_profile_stale";
        if(m->bf_midrc!=1500 || m->bf_rates_type>3 || m->deadband>=100 || m->yaw_deadband>=100)
            return "unsupported_bf_rc_profile";
        for(int i=0;i<3;++i)
            if(!m->bf_rc_rates[i] || m->bf_expo[i]>100 || !m->rates[i] || !m->bf_rate_limit[i])
                return "rc_profile_invalid";
        if(m->bf_throttle_limit_type || m->bf_throttle_limit_percent!=100 ||
           m->bf_thr_mid!=50 || m->bf_thr_expo || m->bf_thr_hover!=50)return "unsupported_bf_throttle_profile";
    } else if (!bf) {
    if (strcmp(m->fc_variant, "INAV") || m->fc_major != 10) return "unsupported_fc_mapping";
    if (!m->tuning_valid || now-m->last_tuning_ms > 3000 ||
        !m->deadband_valid || now-m->last_deadband_ms > 3000 ||
        !m->dynamics_valid || now-m->last_dynamics_ms > 3000) return "rc_profile_stale";
    if (m->rc_expo > 100 || m->yaw_expo > 100 || !m->rates[0] ||
        !m->rates[1] || !m->rates[2] || m->deadband >= 100 || m->yaw_deadband >= 100)
        return "rc_profile_invalid";
    /* Dynamic command shaping cannot be inverted with a static expo curve. */
    if (m->rate_dynamics[0] != 100 || m->rate_dynamics[1] != 100 ||
        m->rate_dynamics[4] || m->rate_dynamics[5]) return "rate_dynamics_active";
    }
    if (!m->battery_valid || now-m->last_battery_ms > 1500) return "battery_stale";
    /* USB-only readings are not flight voltage; bounds match HARDWARE_BATTERY_CELLS. */
    if (m->battery_cells != HARDWARE_BATTERY_CELLS ||
        m->battery_volts < HARDWARE_VBAT_MIN_V || m->battery_volts > HARDWARE_VBAT_MAX_V)
        return "battery_invalid";
    return NULL;
}

int flight_map_action(const MspClient *m, const float action[4],
                      uint16_t rc[4], float applied[4])
{
    float force, limit, voltage_scale, pwm;
    int i;
    for (i=0; i<4; ++i) if (!isfinite(action[i])) return -1;
    if (!(m->battery_volts > 0) || !isfinite(m->battery_volts)) return -1;
    voltage_scale = m->battery_volts / CANDIDATE_THRUST_REF_V;
    limit = FLIGHT_MAX_THRUST_N * voltage_scale * voltage_scale;
    force = fminf((clip(action[0], -1, 1)*0.5f+0.5f)*FLIGHT_MAX_THRUST_N, limit);
    pwm = candidate_thrust_rc_us(force, m->battery_volts);
    if (!isfinite(pwm)) return -1;
    rc[3] = (uint16_t)(pwm+0.5f);
    applied[0] = 2*force/FLIGHT_MAX_THRUST_N-1;
    for (i=0; i<3; ++i) {
        rc[i] = (uint16_t)flight_rate_rc(m, i, clip(action[i+1], -1, 1)*FLIGHT_MAX_RATE_RAD_S);
        applied[i+1] = flight_rc_rate(m, i, rc[i])/FLIGHT_MAX_RATE_RAD_S;
        if (!isfinite(applied[i+1])) return -1;
    }
    return 0;
}

int flight_map_direct(const MspClient *m, const float action[4],
                      float *throttle_0_1_out, float rates_rad_s_out[3],
                      float applied[4])
{
    float force, limit, voltage_scale, pwm;
    int i;
    if (!m || !action || !throttle_0_1_out || !rates_rad_s_out || !applied) return -1;
    for (i = 0; i < 4; ++i) if (!isfinite(action[i])) return -1;
    if (!(m->battery_volts > 0) || !isfinite(m->battery_volts)) return -1;
    voltage_scale = m->battery_volts / CANDIDATE_THRUST_REF_V;
    limit = FLIGHT_MAX_THRUST_N * voltage_scale * voltage_scale;
    force = fminf((clip(action[0], -1, 1) * 0.5f + 0.5f) * FLIGHT_MAX_THRUST_N, limit);
    pwm = candidate_thrust_rc_us(force, m->battery_volts);
    if (!isfinite(pwm)) return -1;
    *throttle_0_1_out = clip((pwm - 1000.0f) * 0.001f, 0.0f, 1.0f);
    applied[0] = 2.0f * force / FLIGHT_MAX_THRUST_N - 1.0f;
    for (i = 0; i < 3; ++i) {
        float c = clip(action[i + 1], -1.0f, 1.0f);
        rates_rad_s_out[i] = c * FLIGHT_MAX_RATE_RAD_S;
        applied[i + 1] = c;
    }
    return 0;
}

void flight_gravity(float roll_deg, float pitch_deg, float g[3])
{
    const float rad = 0.01745329251994329577f;
    float r=roll_deg*rad, p=pitch_deg*rad;
    /* Negative third row of the iNAV body->earth rotation matrix. Physical
     * mounting and gyro signs still require a restrained hardware check. */
    g[0]=sinf(p); g[1]=-sinf(r)*cosf(p); g[2]=-cosf(r)*cosf(p);
}
