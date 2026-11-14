#include "flight_policy.h"
#include "flight_control.h"
#include "policy_runtime.h"

#include <math.h>
#include <string.h>

void flight_policy_reset(FlightPolicy *s)
{
    memset(s, 0, sizeof(*s));
    obs_timeline_reset(&s->observations, FLIGHT_MASS_KG, FLIGHT_MAX_THRUST_N);
    temporal_obs_reset(&s->temporal);
}

int flight_policy_step(FlightPolicy *s, const MspClient *m, double time_s,
                       const float gravity[3], const float rates[3],
                       const float uv[2], int valid, float range, float action[4])
{
    const float normal[3]={0,0,0};
    float raw[OBS_DIM], encoded[TEMPORAL_ENCODED_DIM];
    int i, session = msp_mode_active(m,0) | (msp_mode_active(m,50)<<1) |
                     (msp_mode_active(m,27)<<2);
    if (!policy_hardware_matches(FLIGHT_MASS_KG,CAMERA_TILT_DEG)) return -1;
    if (!isfinite(time_s) || !isfinite(range)) return -1;
    for (i=0;i<3;++i) if (!isfinite(gravity[i]) || !isfinite(rates[i])) return -1;
    if (!isfinite(uv[0]) || !isfinite(uv[1])) return -1;
    if (s->initialized && (session != s->session || time_s <= s->last_time_s ||
                          time_s-s->last_time_s > 0.25)) {
        unsigned resets=s->resets+1;
        flight_policy_reset(s);s->resets=resets;
    }
    s->session=session;s->initialized=1;s->last_time_s=time_s;
    /* Candidate lamp contract: aspect=1, quad/normal absent, k_hat=1. */
    obs_frame_at(&s->observations,time_s,gravity,rates,uv,valid,0,range,1,normal,1,raw);
    if (policy_observation_dim()!=TEMPORAL_ENCODED_DIM ||
        temporal_obs_encode(&s->temporal,time_s,raw,encoded)) return -1;
    policy_forward(encoded,action);
    for (i=0;i<4;++i) if (!isfinite(action[i])) return -1;
    return 0;
}

void flight_policy_sent(FlightPolicy *s, const float applied[4])
{
    obs_action_at(&s->observations,applied);
}
