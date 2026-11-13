#ifndef DRONE_FLIGHT_POLICY_H
#define DRONE_FLIGHT_POLICY_H

#include "obs.h"
#include "temporal_obs.h"
#include "msp.h"

typedef struct {
    ObsTimeline observations;
    TemporalObs temporal;
    double last_time_s;
    unsigned resets;
    int initialized, session;
} FlightPolicy;

void flight_policy_reset(FlightPolicy *state);
int flight_policy_step(FlightPolicy *state, const MspClient *msp, double time_s,
                       const float gravity[3], const float rates[3],
                       const float uv[2], int valid, float range,
                       float action[4]);
void flight_policy_sent(FlightPolicy *state, const float applied[4]);

#endif
