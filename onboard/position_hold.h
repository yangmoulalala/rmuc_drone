#ifndef DRONE_POSITION_HOLD_H
#define DRONE_POSITION_HOLD_H

#include "mtf02.h"
#include "msp.h"
#include "vertical_estimator.h"

#define POSITION_HOLD_ENGAGE_DELAY_MS 100
#define POSITION_HOLD_READY_MS 300
#define POSITION_HOLD_FLOW_DELAY_MS 29
#define POSITION_HOLD_FLOW_QUALITY_ENTER 65
#define POSITION_HOLD_FLOW_QUALITY_HOLD 50
#define POSITION_HOLD_FLOW_QUALITY_FULL 90
/* External roll/pitch damping uses ~65 ms delayed FC telemetry outside BF's
 * 3.2 kHz inner rate loop (~165 deg phase lag at 7 Hz). Keep outer-loop gyro D
 * small so BF's inner rate loop provides the clean rate damping without
 * exciting a 4.6-7.1 Hz limit cycle. */
#define POSITION_HOLD_RP_GYRO_DAMPING_MIN 0.08f
#define POSITION_HOLD_RP_GYRO_DAMPING_MAX 0.15f
#define POSITION_HOLD_FLOW_GRACE_MS 300
/* Unresolved/absent range, rather than a confirmed surface step, starts landing. */
#define POSITION_HOLD_HEIGHT_GRACE_MS 1000
#define POSITION_HOLD_LANDING_RATE_M_S 0.25f
#define POSITION_HOLD_ATTITUDE_PREDICTION_MS 40

typedef enum {
    HOLD_TRACKING, HOLD_FLOW_GRACE, HOLD_ALTITUDE_ONLY, HOLD_RANGE_GRACE,
    HOLD_RAMP_DOWN, HOLD_STOPPED, HOLD_HEIGHT_PREDICTING, HOLD_HEIGHT_UNCERTAIN,
    HOLD_LANDING, HOLD_VELOCITY
} HoldMode;

/* Independent of vertical/landing mode: a bad absolute height reference does
 * not by itself invalidate flow scaled by fresh distance to the current surface. */
typedef enum {
    HOLD_HORIZONTAL_LEVEL, HOLD_HORIZONTAL_POSITION,
    HOLD_HORIZONTAL_GRACE, HOLD_HORIZONTAL_VELOCITY
} HoldHorizontalMode;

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
    /* Exact flow/gyro pair used by the horizontal estimator, for flight logs. */
    uint64_t flow_used_ms;
    float flow_gyro_rad_s[2];
    float target_tilt_rad[2], requested_rates_rad_s[3];
    float rp_gyro_damping;
    /* GNC2.1-inspired online oscillation/lag monitor and 2nd-order horizontal LESO. */
    float rate_lpf_rad_s[2];
    int rate_lpf_init;
    float osc_lag_idx;
    float leso_vel_m_s[2];
    float leso_dist_m_s2[2];
    float leso_atilt_lpf[2];
    int leso_init;
    float control_attitude_deg[2], attitude_prediction_ms;
    HoldHorizontalMode horizontal_mode;
    const char *horizontal_reason;
    uint64_t flow_ready_since_ms;
    uint64_t reanchor_quiet_since_ms;
    float flow_confidence;
    /* Diagnostic only: missing horizontal feedback does not request descent. */
    uint64_t horizontal_unavailable_since_ms;
    float horizontal_accel_m_s2[2];
    int horizontal_config_fault;
    HoldMode mode;
    const char *reason;
    uint64_t last_step_ms, flow_bad_since_ms, range_bad_since_ms;
    int horizontal_latched, awaiting_flow_entry, range_fault, thrust_limited;
    int landing_active, landed;
    uint64_t landing_started_ms, landing_touchdown_since_ms;
    uint64_t landing_range_ms;
    float landing_range_m, landing_hover_force_n, landing_settle_force_n;
    const char *landing_reason;
    /* Vertical force captured on loss of height confidence (excludes tilt). */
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
    /* Latest flow paired with its delayed gyro interval, without a wait queue. */
    Mtf02Sample matched_flow;
    float matched_gyro_rad_s[2], matched_velocity_m_s[2];
    unsigned flow_pair_rejected;
    uint64_t last_received_flow_ms;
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
/* Latches a descent while continuing ordinary mapped/safety-checked RC output.
 * Attitude/gyro, FC communications and the output mapping must remain usable. */
void position_hold_request_landing(PositionHold *hold, uint64_t now_ms, const char *reason);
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
