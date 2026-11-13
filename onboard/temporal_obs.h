#ifndef DRONE_TEMPORAL_OBS_H
#define DRONE_TEMPORAL_OBS_H

/* Timestamped 30 Hz physical history for the deployed 142-input s44 policy.
 * Raw input remains the 42-feature lamp contract. */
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
