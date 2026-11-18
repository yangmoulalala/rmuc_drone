#ifndef DRONE_POSITION_HOLD_H
#define DRONE_POSITION_HOLD_H

#include "mtf02.h"
#include "msp.h"
#include "vertical_estimator.h"

#define POSITION_HOLD_ENGAGE_DELAY_MS 100
#define POSITION_HOLD_READY_MS 300
#define POSITION_HOLD_FLOW_GRACE_MS 300
#define POSITION_HOLD_RANGE_GRACE_MS 200
#define POSITION_HOLD_RAMP_DOWN_MS 1800

typedef enum {
    HOLD_TRACKING, HOLD_FLOW_GRACE, HOLD_ALTITUDE_ONLY, HOLD_RANGE_GRACE,
    HOLD_RAMP_DOWN, HOLD_STOPPED, HOLD_HEIGHT_PREDICTING, HOLD_HEIGHT_UNCERTAIN
} HoldMode;

typedef struct {
    int active;
    uint64_t engaged_ms;
    uint64_t last_sample_ms;
    float position_north_m;
    float position_east_m;
    float velocity_north_m_s;
    float velocity_east_m_s;
    float integral_north_m_s2;
    float integral_east_m_s2;
    float yaw_hold_deg;
    uint64_t last_range_ms;
    float height_target_m, height_m, vertical_speed_m_s, vertical_integral;
    float thrust_n;
    HoldMode mode;
    const char *reason;
    uint64_t last_step_ms, flow_bad_since_ms, range_bad_since_ms;
    int horizontal_latched, awaiting_flow_entry, range_fault, thrust_limited;
    float recovery_thrust_n, target_vertical_speed_m_s;
    VerticalEstimator vertical;
} PositionHold;

typedef struct {
    int range_initialized, flow_initialized, hover_bias_valid;
    uint64_t last_range_ms, last_flow_ms;
    uint64_t height_ready_since_ms, flow_ready_since_ms;
    float last_height_m, vertical_speed_m_s;
    float velocity_north_m_s, velocity_east_m_s;
    float learned_hover_bias_m_s2;
} HoldPrefilter;

typedef struct {
    uint64_t missing_since_ms, ready_since_ms;
    int missing, ready, failed;
} HoldSwitch;

/* 1=hold requested, 0=vision/wait, -1=latched command failure.
 * An active controller handles flow/range degradation itself.
 * Called after all non-visual guards. A healthy hold may clear the old visual
 * loss latch only when target_stable is true. */
int position_hold_select(HoldSwitch *s, uint64_t now, int eligible,
                         int target_present, int target_stable,
                         int sensor_ready, int active);
int position_hold_ready(const Mtf02Sample *sample, uint64_t now,
                        const MspClient *msp, unsigned alignment, float rotation_deg);
int position_hold_height_ready(const Mtf02Sample *sample, uint64_t now, const MspClient *msp);

void position_hold_prefilter_reset(HoldPrefilter *pre);
void position_hold_prefilter_observe(HoldPrefilter *pre, const Mtf02Sample *sample,
                                     uint64_t now_ms, const MspClient *msp,
                                     unsigned alignment, float rotation_deg);
void position_hold_apply_prefilter(PositionHold *hold, const HoldPrefilter *pre,
                                   uint64_t now_ms, const MspClient *msp);
void position_hold_sync_prefilter(PositionHold *hold, HoldPrefilter *pre,
                                  const Mtf02Sample *sample, uint64_t now_ms);

void position_hold_reset(PositionHold *hold);
const char *position_hold_mode_name(const PositionHold *hold);
int position_hold_step(PositionHold *hold, const Mtf02Sample *sample,
                       uint64_t now_ms, const MspClient *msp,
                       unsigned alignment, float sensor_rotation_deg,
                       float rates_rad_s[3]);
int position_hold_step_prefiltered(PositionHold *hold, HoldPrefilter *pre,
                                   const Mtf02Sample *sample, uint64_t now_ms,
                                   const MspClient *msp, unsigned alignment,
                                   float sensor_rotation_deg, float rates_rad_s[3]);

#endif
