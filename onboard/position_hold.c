#include "position_hold.h"
#include "flight_control.h"

#include <math.h>
#include <string.h>

#define POSITION_HOLD_MIN_QUALITY 90
#define POSITION_HOLD_MIN_RANGE_MM 80
#define POSITION_HOLD_MAX_RANGE_MM 6000
#define POSITION_HOLD_MAX_SPEED_M_S 7.0f
#define POSITION_HOLD_MAX_ACCEL_M_S2 1.5f
#define POSITION_HOLD_MAX_TILT_RAD 0.17453293f
#define POSITION_HOLD_MAX_POSITION_M 3.0f
#define POSITION_HOLD_POSITION_GAIN 1.3f
#define POSITION_HOLD_VELOCITY_GAIN 2.4f
#define POSITION_HOLD_INTEGRAL_GAIN 0.25f
#define POSITION_HOLD_MAX_TRIM_ACCEL_M_S2 0.60f
#define POSITION_HOLD_ATTITUDE_GAIN 4.0f
#define POSITION_HOLD_YAW_GAIN 2.5f
#define GRAVITY_M_S2 9.81f
#define DEG_TO_RAD 0.01745329251994329577f
#define RAD_TO_DEG 57.295779513082320876f

static float clip(float value, float lower, float upper)
{
    return fminf(upper, fmaxf(lower, value));
}

static float wrap_degrees(float degrees)
{
    while (degrees > 180.0f) degrees -= 360.0f;
    while (degrees < -180.0f) degrees += 360.0f;
    return degrees;
}

void position_hold_reset(PositionHold *hold)
{
    memset(hold, 0, sizeof(*hold));
    hold->reason = "none";
}

void position_hold_prefilter_reset(HoldPrefilter *pre)
{
    memset(pre, 0, sizeof(*pre));
}

const char *position_hold_mode_name(const PositionHold *hold)
{
    if (!hold->active) return "position_hold_inactive";
    switch (hold->mode) {
    case HOLD_FLOW_GRACE: return "position_hold_flow_grace";
    case HOLD_ALTITUDE_ONLY: return "position_hold_altitude_only";
    case HOLD_RANGE_GRACE: return "position_hold_range_grace";
    case HOLD_RAMP_DOWN: return "position_hold_ramp_down";
    case HOLD_STOPPED: return "position_hold_stopped";
    case HOLD_HEIGHT_PREDICTING: return "position_hold_inertial_height";
    case HOLD_HEIGHT_UNCERTAIN: return "position_hold_height_uncertain";
    default: return "position_hold";
    }
}

static int attitude_valid(const MspClient *msp, uint64_t now_ms)
{
    if (!msp || !msp->attitude_valid || !msp->imu_valid || !msp->last_attitude_ms ||
        !msp->last_imu_ms || now_ms < msp->last_attitude_ms || now_ms < msp->last_imu_ms ||
        now_ms - msp->last_attitude_ms > 200 || now_ms - msp->last_imu_ms > 150)
        return 0;
    if (!isfinite(msp->roll_deg) || !isfinite(msp->pitch_deg) || !isfinite(msp->yaw_deg) ||
        fabsf(msp->roll_deg) > 30.0f || fabsf(msp->pitch_deg) > 30.0f ||
        fabsf(msp->yaw_deg) > 360.0f)
        return 0;
    for (int i = 0; i < 3; ++i)
        if (!isfinite(msp->rates_rad_s[i]) || fabsf(msp->rates_rad_s[i]) > 30.0f)
            return 0;
    return 1;
}

static const char *range_reason(const Mtf02Sample *s, uint64_t now)
{
    if (!s || !s->range_received_ms || now < s->range_received_ms ||
        now - s->range_received_ms > MTF02_MAX_AGE_MS) return "range_stale";
    if (!s->range_quality) return "range_quality";
    if (s->distance_mm < POSITION_HOLD_MIN_RANGE_MM) return "range_too_close";
    if (s->distance_mm > POSITION_HOLD_MAX_RANGE_MM) return "range_too_far";
    return NULL;
}

static const char *flow_reason(const Mtf02Sample *s, uint64_t now)
{
    if (!s || !s->valid || !s->received_ms || now < s->received_ms ||
        now - s->received_ms > MTF02_MAX_AGE_MS) return "flow_stale_or_interval";
    if (s->flow_quality < POSITION_HOLD_MIN_QUALITY) return "flow_quality";
    return NULL;
}

/* Optical flow is an interval average. Subtract an average of the gyro
 * history over that same reception interval, not the camera-loop gyro.
 * Sensor transport delay remains unknown; at most 25 ms of head/tail
 * extrapolation is allowed. The no-history path supports standalone callers. */
static int flow_gyro(const Mtf02Sample *s, const MspClient *m, float rates[2])
{
    if (!m->gyro_history_count) {
        rates[0] = m->rates_rad_s[0];
        rates[1] = m->rates_rad_s[1];
        return 0;
    }
    if (!s->flow_delta_ms || s->flow_delta_ms > 100 || s->received_ms < s->flow_delta_ms ||
        m->gyro_history_count > MSP_GYRO_HISTORY) return -1;
    uint64_t start = s->received_ms - s->flow_delta_ms, end = s->received_ms;
    unsigned n = m->gyro_history_count, index = 0;
    if ((m->gyro_history[0].time_ms > start && m->gyro_history[0].time_ms - start > 25) ||
        (end > m->gyro_history[n - 1].time_ms && end - m->gyro_history[n - 1].time_ms > 25))
        return -1;
    for (unsigned i = 1; i < n; ++i)
        if (m->gyro_history[i].time_ms <= m->gyro_history[i - 1].time_ms) return -1;
    while (index + 1 < n && m->gyro_history[index + 1].time_ms <= start) ++index;
    rates[0] = rates[1] = 0.0f;
    uint64_t t = start;
    while (t < end) {
        uint64_t next = end;
        if (index + 1 < n && m->gyro_history[index + 1].time_ms < next)
            next = m->gyro_history[index + 1].time_ms;
        for (unsigned a = 0; a < 2; ++a) {
            float w = m->gyro_history[index].rates[a];
            if (!isfinite(w) || fabsf(w) > 30.0f) return -1;
            rates[a] += w * (float)(next - t) / (float)s->flow_delta_ms;
        }
        t = next;
        if (index + 1 < n && m->gyro_history[index + 1].time_ms <= t) ++index;
    }
    return 0;
}

static int estimate_velocity_at_height(const Mtf02Sample *sample, const MspClient *msp,
                                       unsigned alignment, float rotation_deg,
                                       float height_m, float velocity_north[2])
{
    if (!isfinite(height_m) || height_m < 0.05f || height_m > 6.5f) return -1;
    float gyro[2];
    if (flow_gyro(sample, msp, gyro)) return -1;
    const float rotation = rotation_deg * DEG_TO_RAD;
    const float c = cosf(rotation), s = sinf(rotation);
    float sensor_x, sensor_y;
    /* Match INAV's applySensorAlignment enum before the optional installation
     * rotation. Downward-facing MTF-02P uses CW270_DEG_FLIP (enum 8). */
    switch (alignment) {
    case 0:
    case 1: sensor_x = sample->flow_rate_x_rad_s; sensor_y = sample->flow_rate_y_rad_s; break;
    case 2: sensor_x = sample->flow_rate_y_rad_s; sensor_y = -sample->flow_rate_x_rad_s; break;
    case 3: sensor_x = -sample->flow_rate_x_rad_s; sensor_y = -sample->flow_rate_y_rad_s; break;
    case 4: sensor_x = -sample->flow_rate_y_rad_s; sensor_y = sample->flow_rate_x_rad_s; break;
    case 5: sensor_x = -sample->flow_rate_x_rad_s; sensor_y = sample->flow_rate_y_rad_s; break;
    case 6: sensor_x = sample->flow_rate_y_rad_s; sensor_y = sample->flow_rate_x_rad_s; break;
    case 7: sensor_x = sample->flow_rate_x_rad_s; sensor_y = -sample->flow_rate_y_rad_s; break;
    case 8: sensor_x = -sample->flow_rate_y_rad_s; sensor_y = -sample->flow_rate_x_rad_s; break;
    default: return -1;
    }
    const float flow_x = c * sensor_x - s * sensor_y;
    const float flow_y = s * sensor_x + c * sensor_y;
    const float body_forward = -(flow_y - gyro[1]) * height_m;
    const float body_left = (flow_x - gyro[0]) * height_m;
    const float roll = msp->roll_deg * DEG_TO_RAD;
    const float pitch = msp->pitch_deg * DEG_TO_RAD;
    const float yaw = msp->yaw_deg * DEG_TO_RAD;
    const float cr = cosf(roll), sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float cy = cosf(yaw), sy = sinf(yaw);

    /* INAV RPY uses -heading in its matrix; negate earth Y to obtain NEU. */
    velocity_north[0] = cy * cp * body_forward + (cy * sp * sr + sy * cr) * body_left;
    velocity_north[1] = sy * cp * body_forward + (sy * sp * sr - cy * cr) * body_left;
    return isfinite(velocity_north[0]) && isfinite(velocity_north[1]) &&
           hypotf(velocity_north[0], velocity_north[1]) <= POSITION_HOLD_MAX_SPEED_M_S ? 0 : -1;
}

static int estimate_velocity(const Mtf02Sample *sample, const MspClient *msp,
                             unsigned alignment, float rotation_deg,
                             float velocity_north[2])
{
    const float height = sample->distance_mm * 0.001f *
                         cosf(msp->roll_deg * DEG_TO_RAD) * cosf(msp->pitch_deg * DEG_TO_RAD);
    return estimate_velocity_at_height(sample, msp, alignment, rotation_deg, height, velocity_north);
}

int position_hold_ready(const Mtf02Sample *sample, uint64_t now,
                        const MspClient *msp, unsigned alignment, float rotation_deg)
{
    float velocity[2];
    return attitude_valid(msp, now) &&
           !range_reason(sample, now) && !flow_reason(sample, now) &&
           alignment <= 8 && isfinite(rotation_deg) && fabsf(rotation_deg) <= 360.0f &&
           !estimate_velocity(sample, msp, alignment, rotation_deg, velocity);
}

int position_hold_height_ready(const Mtf02Sample *sample, uint64_t now, const MspClient *msp)
{
    return attitude_valid(msp, now) && !range_reason(sample, now);
}

void position_hold_prefilter_observe(HoldPrefilter *pre, const Mtf02Sample *sample,
                                     uint64_t now_ms, const MspClient *msp,
                                     unsigned alignment, float rotation_deg)
{
    if (!pre || !sample || !msp) return;
    if (position_hold_height_ready(sample, now_ms, msp)) {
        if (!pre->height_ready_since_ms || now_ms < pre->height_ready_since_ms)
            pre->height_ready_since_ms = now_ms;
        float vertical_cos = cosf(msp->roll_deg * DEG_TO_RAD) * cosf(msp->pitch_deg * DEG_TO_RAD);
        float height = sample->distance_mm * 0.001f * vertical_cos;
        if (sample->range_received_ms != pre->last_range_ms) {
            if (pre->range_initialized && sample->range_received_ms > pre->last_range_ms &&
                sample->range_received_ms - pre->last_range_ms <= 100) {
                float dt = (sample->range_received_ms - pre->last_range_ms) * 0.001f;
                float dh = height - pre->last_height_m;
                if (fabsf(dh) <= 0.12f + 2.5f * dt) {
                    float alpha = dt / (0.10f + dt);
                    pre->vertical_speed_m_s += alpha * (dh / dt - pre->vertical_speed_m_s);
                    pre->vertical_speed_m_s = clip(pre->vertical_speed_m_s, -2.0f, 2.0f);
                }
            } else if (!pre->range_initialized) {
                pre->vertical_speed_m_s = 0.0f;
            }
            pre->last_height_m = height;
            pre->last_range_ms = sample->range_received_ms;
            pre->range_initialized = 1;
        }
    } else {
        pre->height_ready_since_ms = 0;
        if (!sample->range_received_ms || now_ms < sample->range_received_ms ||
            now_ms - sample->range_received_ms > 200)
            pre->range_initialized = 0;
    }

    float velocity[2];
    if (position_hold_ready(sample, now_ms, msp, alignment, rotation_deg) &&
        !estimate_velocity(sample, msp, alignment, rotation_deg, velocity)) {
        if (!pre->flow_ready_since_ms || now_ms < pre->flow_ready_since_ms)
            pre->flow_ready_since_ms = now_ms;
        if (sample->received_ms != pre->last_flow_ms) {
            if (pre->flow_initialized && sample->received_ms > pre->last_flow_ms &&
                sample->received_ms - pre->last_flow_ms <= 100) {
                float dt = (sample->received_ms - pre->last_flow_ms) * 0.001f;
                float alpha = dt / (0.06f + dt);
                pre->velocity_north_m_s += alpha * (velocity[0] - pre->velocity_north_m_s);
                pre->velocity_east_m_s += alpha * (velocity[1] - pre->velocity_east_m_s);
            } else {
                pre->velocity_north_m_s = velocity[0];
                pre->velocity_east_m_s = velocity[1];
            }
            pre->last_flow_ms = sample->received_ms;
            pre->flow_initialized = 1;
        }
    } else {
        pre->flow_ready_since_ms = 0;
        if (!sample->received_ms || now_ms < sample->received_ms ||
            now_ms - sample->received_ms > 200)
            pre->flow_initialized = 0;
    }
}

void position_hold_apply_prefilter(PositionHold *hold, const HoldPrefilter *pre,
                                   uint64_t now_ms, const MspClient *msp)
{
    if (!hold || !hold->active || !pre || !msp) return;
    int flow_qualified = pre->flow_ready_since_ms && now_ms >= pre->flow_ready_since_ms &&
                         now_ms - pre->flow_ready_since_ms >= POSITION_HOLD_READY_MS;
    if (!flow_qualified) {
        hold->awaiting_flow_entry = 1;
        hold->horizontal_latched = 0;
        hold->flow_bad_since_ms = 0;
        hold->position_north_m = 0.0f;
        hold->position_east_m = 0.0f;
        hold->mode = HOLD_ALTITUDE_ONLY;
        hold->reason = "flow_not_ready_at_entry";
    } else if (pre->flow_initialized && now_ms >= pre->last_flow_ms &&
               now_ms - pre->last_flow_ms <= 100) {
        hold->velocity_north_m_s = pre->velocity_north_m_s;
        hold->velocity_east_m_s = pre->velocity_east_m_s;
    }
    if (pre->range_initialized && now_ms >= pre->last_range_ms &&
        now_ms - pre->last_range_ms <= 100) {
        float vz = clip(pre->vertical_speed_m_s, -1.5f, 1.5f);
        hold->vertical_speed_m_s = vz;
        hold->vertical.velocity_m_s = vz;
        /* Soft altitude capture avoids negative integral windup during an
         * upward manual-to-autonomous handover climb. */
        hold->height_target_m = clip(hold->height_m + clip(vz * 0.12f, -0.06f, 0.10f),
                                     0.08f, 5.8f);
    }
    if (pre->hover_bias_valid)
        hold->vertical_integral = clip(pre->learned_hover_bias_m_s2, -1.5f, 2.5f);

    float vertical_cos = fmaxf(0.5f, cosf(msp->roll_deg * DEG_TO_RAD) *
                                     cosf(msp->pitch_deg * DEG_TO_RAD));
    hold->target_vertical_speed_m_s = clip(2.0f * (hold->height_target_m - hold->height_m), -0.6f, 0.8f);
    float speed_error = hold->target_vertical_speed_m_s - hold->vertical_speed_m_s;
    float az = clip(5.0f * speed_error + hold->vertical_integral, -3.0f, 5.0f);
    float force_limit = FLIGHT_MAX_THRUST_N;
    if (isfinite(msp->battery_volts) && msp->battery_volts > 0.0f)
        force_limit = fminf(force_limit, FLIGHT_MAX_THRUST_N * powf(msp->battery_volts / 3.5f, 2.0f));
    hold->thrust_n = clip(FLIGHT_MASS_KG * (GRAVITY_M_S2 + az) / vertical_cos, 0.0f, force_limit);
}

void position_hold_sync_prefilter(PositionHold *hold, HoldPrefilter *pre,
                                  const Mtf02Sample *sample, uint64_t now_ms)
{
    if (!hold || !hold->active || !pre) return;
    if (hold->awaiting_flow_entry && pre->flow_ready_since_ms &&
        now_ms >= pre->flow_ready_since_ms &&
        now_ms - pre->flow_ready_since_ms >= POSITION_HOLD_READY_MS &&
        hold->vertical.mode == VERTICAL_TRACKING) {
        hold->awaiting_flow_entry = 0;
        hold->horizontal_latched = 0;
        hold->flow_bad_since_ms = 0;
        hold->position_north_m = 0.0f;
        hold->position_east_m = 0.0f;
        hold->velocity_north_m_s = pre->velocity_north_m_s;
        hold->velocity_east_m_s = pre->velocity_east_m_s;
        if (sample) hold->last_sample_ms = sample->received_ms;
        hold->mode = HOLD_TRACKING;
        hold->reason = "none";
    }
    if (hold->vertical.mode == VERTICAL_TRACKING && !hold->thrust_limited &&
        now_ms >= hold->engaged_ms && now_ms - hold->engaged_ms >= 400 &&
        fabsf(hold->height_target_m - hold->height_m) <= 0.12f &&
        fabsf(hold->vertical_speed_m_s) <= 0.20f) {
        float target = clip(hold->vertical_integral, -1.5f, 2.5f);
        if (!pre->hover_bias_valid) {
            pre->learned_hover_bias_m_s2 = target;
            pre->hover_bias_valid = 1;
        } else {
            pre->learned_hover_bias_m_s2 += 0.05f * (target - pre->learned_hover_bias_m_s2);
        }
    }
}

int position_hold_select(HoldSwitch *s, uint64_t now, int eligible,
                         int present, int stable, int sensor_ready, int active)
{
    if (!eligible) { memset(s, 0, sizeof(*s)); return 0; }
    if (stable) { memset(s, 0, sizeof(*s)); return 0; }
    if (s->failed) return -1;
    if (active) {
        /* Keep calling the layered controller: bad flow must not kill height
         * control, and transient range outliers use inertial prediction. */
        return 1;
    }
    if (sensor_ready) {
        if (!s->ready || now < s->ready_since_ms) { s->ready = 1; s->ready_since_ms = now; }
    } else s->ready = 0;
    if (!present) {
        if (!s->missing || now < s->missing_since_ms) { s->missing = 1; s->missing_since_ms = now; }
    } else s->missing = 0;
    return s->missing && s->ready && now - s->missing_since_ms >= POSITION_HOLD_ENGAGE_DELAY_MS &&
           now - s->ready_since_ms >= POSITION_HOLD_READY_MS;
}

int position_hold_step(PositionHold *hold, const Mtf02Sample *sample,
                       uint64_t now_ms, const MspClient *msp,
                       unsigned alignment, float sensor_rotation_deg,
                       float rates[3])
{
    float velocity[2], acceleration_north, acceleration_east;
    float yaw, c, s, acceleration_forward, acceleration_right;
    float target_roll, target_pitch, target_yaw_rate;
    float roll, pitch;

    if (!hold || !rates) return -1;
    if (!attitude_valid(msp, now_ms) || alignment > 8 || !isfinite(sensor_rotation_deg) ||
        fabsf(sensor_rotation_deg) > 360.0f) {
        hold->reason = "attitude_or_alignment";
        return -1;
    }
    if (hold->active && (now_ms < hold->last_step_ms || now_ms - hold->last_step_ms > 100)) {
        hold->reason = "control_gap";
        return -1;
    }
    if (!sample) { hold->reason = "sensor_missing"; return -1; }
    const float vertical_cos = cosf(msp->roll_deg * DEG_TO_RAD) * cosf(msp->pitch_deg * DEG_TO_RAD);
    const float height = sample->distance_mm * 0.001f * vertical_cos;

    if (!hold->active) {
        if (!position_hold_height_ready(sample, now_ms, msp)) {
            hold->reason = "entry_not_ready";
            return -1;
        }
        int horizontal_ready = position_hold_ready(sample, now_ms, msp, alignment, sensor_rotation_deg);
        velocity[0] = velocity[1] = 0.0f;
        if (horizontal_ready && estimate_velocity(sample, msp, alignment, sensor_rotation_deg, velocity))
            return -1;
        position_hold_reset(hold);
        hold->horizontal_latched = !horizontal_ready;
        if (!horizontal_ready) hold->reason = "flow_not_ready_at_entry";
        hold->active = 1;
        hold->engaged_ms = now_ms;
        hold->last_step_ms = now_ms;
        hold->last_sample_ms = sample->received_ms;
        hold->yaw_hold_deg = msp->yaw_deg;
        hold->velocity_north_m_s = velocity[0];
        hold->velocity_east_m_s = velocity[1];
        hold->height_m = hold->height_target_m = height;
        hold->last_range_ms = sample->range_received_ms;
        hold->thrust_n = FLIGHT_MASS_KG * GRAVITY_M_S2 / vertical_cos;
    }

    float step_dt = (now_ms - hold->last_step_ms) * 0.001f;
    hold->last_step_ms = now_ms;
    const char *bad_range = range_reason(sample, now_ms);
    if (vertical_estimator_update(&hold->vertical, msp, now_ms, height,
                                  sample->range_received_ms, !bad_range)) {
        hold->reason = "vertical_estimator_invalid";
        return -1;
    }
    hold->height_m = hold->vertical.altitude_m;
    hold->vertical_speed_m_s = hold->vertical.velocity_m_s;
    hold->last_range_ms = sample->range_received_ms;
    float range_dt = hold->vertical.fresh_correction ? hold->vertical.correction_dt_s : 0.0f;
    float clearance_m = clip(hold->vertical.altitude_m - hold->vertical.ground_m, 0.08f, 6.0f);

    if (hold->awaiting_flow_entry) {
        hold->mode = HOLD_ALTITUDE_ONLY;
        hold->reason = "flow_not_ready_at_entry";
    } else {
        const char *bad_flow = flow_reason(sample, now_ms);
        if (!bad_flow && (bad_range || hold->vertical.mode != VERTICAL_TRACKING))
            bad_flow = "height_prediction";
        if (!bad_flow && estimate_velocity_at_height(sample, msp, alignment,
                                                     sensor_rotation_deg, clearance_m, velocity))
            bad_flow = "flow_velocity_or_gyro_window";
        if (bad_flow) {
            if (!hold->flow_bad_since_ms) hold->flow_bad_since_ms = now_ms;
            if (now_ms - hold->flow_bad_since_ms >= POSITION_HOLD_FLOW_GRACE_MS)
                hold->horizontal_latched = 1;
            if (!hold->horizontal_latched || strcmp(hold->reason, "flow_not_ready_at_entry"))
                hold->reason = bad_flow;
        } else if (!hold->horizontal_latched) {
            /* A short gap keeps the original anchor, but missing flow is never
             * integrated as a real measurement. Long gaps require manual reset. */
            if (hold->flow_bad_since_ms) {
                if (now_ms - hold->flow_bad_since_ms >= POSITION_HOLD_FLOW_GRACE_MS)
                    hold->horizontal_latched = 1;
                else
                    hold->last_sample_ms = sample->received_ms;
            }
            hold->flow_bad_since_ms = 0;
            if (!hold->horizontal_latched) hold->reason = "none";
        }
        hold->mode = hold->horizontal_latched ? HOLD_ALTITUDE_ONLY :
                     bad_flow ? HOLD_FLOW_GRACE : HOLD_TRACKING;
    }

    if (hold->mode == HOLD_FLOW_GRACE && step_dt > 0.0f) {
        float decay = expf(-step_dt / 0.25f);
        hold->velocity_north_m_s *= decay;
        hold->velocity_east_m_s *= decay;
    }
    if (hold->mode == HOLD_TRACKING && sample->received_ms != hold->last_sample_ms) {
        const float dt = (sample->received_ms - hold->last_sample_ms) * 0.001f;
        if (sample->received_ms < hold->last_sample_ms || dt > 0.1f) {
            hold->horizontal_latched = 1;
            hold->mode = HOLD_ALTITUDE_ONLY;
            hold->reason = "flow_gap";
        } else {
            float alpha = dt / (0.06f + dt);
            velocity[0] = hold->velocity_north_m_s + alpha * (velocity[0] - hold->velocity_north_m_s);
            velocity[1] = hold->velocity_east_m_s + alpha * (velocity[1] - hold->velocity_east_m_s);
            hold->position_north_m = clip(hold->position_north_m +
                0.5f * (hold->velocity_north_m_s + velocity[0]) * dt,
                -POSITION_HOLD_MAX_POSITION_M, POSITION_HOLD_MAX_POSITION_M);
            hold->position_east_m = clip(hold->position_east_m +
                0.5f * (hold->velocity_east_m_s + velocity[1]) * dt,
                -POSITION_HOLD_MAX_POSITION_M, POSITION_HOLD_MAX_POSITION_M);
            hold->last_sample_ms = sample->received_ms;
            hold->velocity_north_m_s = velocity[0];
            hold->velocity_east_m_s = velocity[1];
            float raw_an = -POSITION_HOLD_POSITION_GAIN * hold->position_north_m -
                           POSITION_HOLD_VELOCITY_GAIN * hold->velocity_north_m_s;
            float raw_ae = -POSITION_HOLD_POSITION_GAIN * hold->position_east_m -
                           POSITION_HOLD_VELOCITY_GAIN * hold->velocity_east_m_s;
            if (hypotf(raw_an + hold->integral_north_m_s2,
                       raw_ae + hold->integral_east_m_s2) < POSITION_HOLD_MAX_ACCEL_M_S2) {
                hold->integral_north_m_s2 = clip(hold->integral_north_m_s2 -
                    POSITION_HOLD_INTEGRAL_GAIN * hold->position_north_m * dt,
                    -POSITION_HOLD_MAX_TRIM_ACCEL_M_S2, POSITION_HOLD_MAX_TRIM_ACCEL_M_S2);
                hold->integral_east_m_s2 = clip(hold->integral_east_m_s2 -
                    POSITION_HOLD_INTEGRAL_GAIN * hold->position_east_m * dt,
                    -POSITION_HOLD_MAX_TRIM_ACCEL_M_S2, POSITION_HOLD_MAX_TRIM_ACCEL_M_S2);
            }
        }
    }
    if (hold->vertical.mode != VERTICAL_TRACKING) {
        hold->mode = hold->vertical.mode == VERTICAL_INERTIAL ?
                     HOLD_HEIGHT_PREDICTING : HOLD_HEIGHT_UNCERTAIN;
        hold->reason = hold->vertical.reason;
    }

    /* Height -> vertical speed -> acceleration. Integral units are m/s^2:
     * learn a bounded hover bias rather than a tiny position integral. */
    hold->target_vertical_speed_m_s = clip(2.0f * (hold->height_target_m - hold->height_m), -0.6f, 0.8f);
    float speed_error = hold->target_vertical_speed_m_s - hold->vertical_speed_m_s;
    if (hold->vertical.mode == VERTICAL_UNCERTAIN) {
        hold->target_vertical_speed_m_s = 0.0f;
        speed_error = 0.0f;
    }
    float p_acc = 5.0f * speed_error;
    float force_limit = FLIGHT_MAX_THRUST_N;
    if (isfinite(msp->battery_volts) && msp->battery_volts > 0.0f)
        force_limit = fminf(force_limit, FLIGHT_MAX_THRUST_N * powf(msp->battery_volts / 3.5f, 2.0f));
    float az_max = fminf(6.0f, force_limit * vertical_cos / FLIGHT_MASS_KG - GRAVITY_M_S2);
    if (range_dt > 0.0f) {
        float bias = clip(hold->vertical_integral + 3.0f * speed_error * range_dt, -3.5f, 4.0f);
        if ((p_acc + bias <= az_max || speed_error < 0.0f) &&
            (p_acc + bias >= -4.0f || speed_error > 0.0f))
            hold->vertical_integral = bias;
    }
    float az = clip(p_acc + hold->vertical_integral, -4.0f, az_max);
    float wanted = clip(FLIGHT_MASS_KG * (GRAVITY_M_S2 + az) / vertical_cos, 0.0f, force_limit);
    float next = step_dt > 0.0f ?
                 clip(wanted, hold->thrust_n - 2.5f * step_dt, hold->thrust_n + 3.5f * step_dt) :
                 hold->thrust_n;
    hold->thrust_limited = fabsf(az - p_acc - hold->vertical_integral) > 1e-5f ||
                           fabsf(next - wanted) > 1e-5f;
    hold->thrust_n = next;

    acceleration_north = -POSITION_HOLD_POSITION_GAIN * hold->position_north_m -
                         POSITION_HOLD_VELOCITY_GAIN * hold->velocity_north_m_s +
                         hold->integral_north_m_s2;
    acceleration_east = -POSITION_HOLD_POSITION_GAIN * hold->position_east_m -
                        POSITION_HOLD_VELOCITY_GAIN * hold->velocity_east_m_s +
                        hold->integral_east_m_s2;
    if (hold->mode != HOLD_TRACKING) acceleration_north = acceleration_east = 0.0f;
    float acceleration_magnitude = hypotf(acceleration_north, acceleration_east);
    if (acceleration_magnitude > POSITION_HOLD_MAX_ACCEL_M_S2) {
        float scale = POSITION_HOLD_MAX_ACCEL_M_S2 / acceleration_magnitude;
        acceleration_north *= scale;
        acceleration_east *= scale;
    }

    yaw = msp->yaw_deg * DEG_TO_RAD;
    c = cosf(yaw);
    s = sinf(yaw);
    acceleration_forward = c * acceleration_north + s * acceleration_east;
    acceleration_right = -s * acceleration_north + c * acceleration_east;
    target_pitch = clip(atan2f(acceleration_forward, GRAVITY_M_S2),
                        -POSITION_HOLD_MAX_TILT_RAD, POSITION_HOLD_MAX_TILT_RAD);
    target_roll = clip(atan2f(acceleration_right, GRAVITY_M_S2),
                       -POSITION_HOLD_MAX_TILT_RAD, POSITION_HOLD_MAX_TILT_RAD);

    roll = msp->roll_deg * DEG_TO_RAD;
    pitch = msp->pitch_deg * DEG_TO_RAD;
    rates[0] = clip(POSITION_HOLD_ATTITUDE_GAIN * (target_roll - roll) -
                    0.3f * msp->rates_rad_s[0], -1.2f, 1.2f);
    rates[1] = clip(POSITION_HOLD_ATTITUDE_GAIN * (target_pitch - pitch) -
                    0.3f * msp->rates_rad_s[1], -1.2f, 1.2f);
    /* INAV heading grows clockwise, opposite to the body gyro Z convention. */
    target_yaw_rate = -POSITION_HOLD_YAW_GAIN * wrap_degrees(hold->yaw_hold_deg - msp->yaw_deg) * DEG_TO_RAD -
                      0.3f * msp->rates_rad_s[2];
    rates[2] = clip(target_yaw_rate, -0.5f, 0.5f);
    if (hold->mode == HOLD_STOPPED) rates[0] = rates[1] = rates[2] = 0.0f;
    return 0;
}

int position_hold_step_prefiltered(PositionHold *hold, HoldPrefilter *pre,
                                   const Mtf02Sample *sample, uint64_t now_ms,
                                   const MspClient *msp, unsigned alignment,
                                   float sensor_rotation_deg, float rates[3])
{
    if (!hold || !rates) return -1;
    int was_active = hold->active;
    if (was_active && pre)
        position_hold_sync_prefilter(hold, pre, sample, now_ms);
    if (position_hold_step(hold, sample, now_ms, msp, alignment, sensor_rotation_deg, rates))
        return -1;
    if (!was_active && hold->active && pre) {
        position_hold_apply_prefilter(hold, pre, now_ms, msp);
        /* Recompute first-frame attitude rate commands if entry switched to
         * awaiting_flow_entry (level target) or seeded prefiltered velocity. */
        float an = 0.0f, ae = 0.0f;
        if (hold->mode == HOLD_TRACKING) {
            an = -POSITION_HOLD_POSITION_GAIN * hold->position_north_m -
                 POSITION_HOLD_VELOCITY_GAIN * hold->velocity_north_m_s +
                 hold->integral_north_m_s2;
            ae = -POSITION_HOLD_POSITION_GAIN * hold->position_east_m -
                 POSITION_HOLD_VELOCITY_GAIN * hold->velocity_east_m_s +
                 hold->integral_east_m_s2;
            float mag = hypotf(an, ae);
            if (mag > POSITION_HOLD_MAX_ACCEL_M_S2) {
                float sc = POSITION_HOLD_MAX_ACCEL_M_S2 / mag;
                an *= sc;
                ae *= sc;
            }
        }
        float yaw = msp->yaw_deg * DEG_TO_RAD;
        float af = cosf(yaw) * an + sinf(yaw) * ae;
        float ar = -sinf(yaw) * an + cosf(yaw) * ae;
        float tp = clip(atan2f(af, GRAVITY_M_S2), -POSITION_HOLD_MAX_TILT_RAD, POSITION_HOLD_MAX_TILT_RAD);
        float tr = clip(atan2f(ar, GRAVITY_M_S2), -POSITION_HOLD_MAX_TILT_RAD, POSITION_HOLD_MAX_TILT_RAD);
        rates[0] = clip(POSITION_HOLD_ATTITUDE_GAIN * (tr - msp->roll_deg * DEG_TO_RAD) -
                        0.3f * msp->rates_rad_s[0], -1.2f, 1.2f);
        rates[1] = clip(POSITION_HOLD_ATTITUDE_GAIN * (tp - msp->pitch_deg * DEG_TO_RAD) -
                        0.3f * msp->rates_rad_s[1], -1.2f, 1.2f);
    } else if (was_active && pre) {
        position_hold_sync_prefilter(hold, pre, sample, now_ms);
    }
    return 0;
}
