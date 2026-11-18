#ifndef DRONE_VERTICAL_ESTIMATOR_H
#define DRONE_VERTICAL_ESTIMATOR_H
#include "msp.h"

typedef enum { VERTICAL_TRACKING, VERTICAL_INERTIAL, VERTICAL_UNCERTAIN } VerticalMode;

typedef struct {
    int initialized;
    uint64_t time_ms, range_ms, last_accepted_ms, corrected_ms, candidate_since_ms;
    uint64_t uncertain_since_ms;
    float altitude_m, velocity_m_s, accel_bias_m_s2, ground_m;
    float last_accepted_z_m, innovation_m, candidate_ground_m;
    float prev_candidate_range_m, uncertain_range_m, correction_dt_s;
    unsigned candidate_count, uncertain_count, terrain_changes, rejected_ranges;
    int in_jump, fresh_correction;
    VerticalMode mode;
    const char *reason;
} VerticalEstimator;

int vertical_accel_ready(const MspClient *m, uint64_t now);
/* Vibration-immune ToF kinematic vertical estimator with separate ground offset.
 * MEMS vertical acceleration is intentionally excluded from state propagation
 * because high-RPM prop vibration rectifies RAW_IMU (-3 to -9 m/s^2 in flight).
 * Isolated ToF spikes/close-range occlusions are rejected without kicking
 * velocity or integral; sustained coherent surface plateaus rebase ground_m
 * without stepping aircraft altitude. */
int vertical_estimator_update(VerticalEstimator *e, const MspClient *m, uint64_t now,
                              float range_height_m, uint64_t range_ms, int range_valid);
#endif
