#ifndef DRONE_TEMPORAL_OBS_H
#define DRONE_TEMPORAL_OBS_H

/* Experimental candidate: timestamped 30 Hz history for a 142-input policy.
 * Raw input remains the existing 42-feature contract. Do not pass its encoded
 * output to the currently deployed 42-input policy. */
#define TEMPORAL_RAW_DIM 42
#define TEMPORAL_FEATURES 20
#define TEMPORAL_ENCODED_DIM 142
#define TEMPORAL_CAPACITY 256
typedef struct {
    double times[TEMPORAL_CAPACITY];
    float values[TEMPORAL_CAPACITY][TEMPORAL_FEATURES];
    int start, count;
} TemporalObs;
void temporal_obs_reset(TemporalObs *state);
int temporal_obs_encode(TemporalObs *state, double time_s,
                        const float raw[TEMPORAL_RAW_DIM],
                        float encoded[TEMPORAL_ENCODED_DIM]);
#endif
