#include "vertical_estimator.h"
#include <math.h>
#include <string.h>

#define VERTICAL_GATE_M 0.14f
#define VERTICAL_JUMP_STEP_M 0.12f
#define VERTICAL_MIN_TERRAIN_RANGE_M 0.08f
#define VERTICAL_TERRAIN_COHERENCE_M 0.06f
#define VERTICAL_TERRAIN_MIN_SAMPLES 11u
#define VERTICAL_TERRAIN_MIN_MS 200u
#define VERTICAL_UNCERTAIN_TIMEOUT_MS 1000u
#define VERTICAL_ALT_TAU_S 0.025f
#define VERTICAL_VEL_TAU_S 0.060f

static float clip(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

int vertical_accel_ready(const MspClient *m, uint64_t now)
{
    return m && m->accel_valid && m->last_accel_ms && now >= m->last_accel_ms &&
           now - m->last_accel_ms <= 100 && isfinite(m->accel_up_m_s2) &&
           fabsf(m->accel_up_m_s2) <= 40.0f;
}

int vertical_estimator_update(VerticalEstimator *e, const MspClient *m, uint64_t now,
                              float range, uint64_t stamp, int range_valid)
{
    if (!e || !m) return -1;
    e->fresh_correction = 0;
    e->correction_dt_s = 0.0f;
    range_valid = range_valid && stamp && now >= stamp && now - stamp <= 100 &&
                  isfinite(range) && range > 0.0f;
    if (!e->initialized) {
        if (!range_valid) return -1;
        memset(e, 0, sizeof(*e));
        e->initialized = 1;
        e->time_ms = now;
        e->range_ms = stamp;
        e->last_accepted_ms = stamp;
        e->corrected_ms = now;
        e->altitude_m = range;
        e->last_accepted_z_m = range;
        e->mode = VERTICAL_TRACKING;
        e->reason = "none";
        return 0;
    }
    if (now < e->time_ms || now - e->time_ms > 100) return -1;
    float step_dt = (now - e->time_ms) * 0.001f;
    e->time_ms = now;

    /* Propagate kinematically between 50 Hz ToF frames without MEMS accel.
     * Between normal samples (<=50 ms), velocity holds constant for zero-lag
     * constant-rate tracking; during rejected spikes or dropouts, velocity
     * decays smoothly toward zero so coasting can never run away. */
    if (step_dt > 0.0f) {
        if (e->in_jump || !range_valid || now - e->corrected_ms > 50) {
            float tau = (now - e->corrected_ms <= 240) ? 0.80f : 0.25f;
            e->velocity_m_s *= expf(-step_dt / tau);
        }
        e->altitude_m += e->velocity_m_s * step_dt;
    }

    int was_uncertain = (now - e->corrected_ms > VERTICAL_UNCERTAIN_TIMEOUT_MS);
    e->mode = VERTICAL_INERTIAL;
    e->reason = range_valid ? "range_wait" : "range_unavailable";

    if (range_valid && stamp != e->range_ms) {
        float dt = e->range_ms && stamp > e->range_ms ?
                   clip((stamp - e->range_ms) * 0.001f, 0.005f, 0.10f) : 0.02f;
        e->range_ms = stamp;
        float age = (now - stamp) * 0.001f;
        float predicted = e->altitude_m - e->velocity_m_s * age;
        float z_meas = range + e->ground_m;
        float residual = z_meas - predicted;
        float innovation_change = residual - e->innovation_m;
        e->innovation_m = residual;
        float coast_s = now > e->corrected_ms ? (now - e->corrected_ms) * 0.001f : 0.0f;
        float gate = VERTICAL_GATE_M + (e->in_jump ? 0.0f :
                     0.35f * clip(coast_s - 0.04f, 0.0f, 1.0f));

        if (was_uncertain) {
            /* After >1s without valid range, require 3 consistent readings
             * before re-anchoring ground_m so coast drift does not jump z. */
            if (!e->uncertain_count || fabsf(range - e->uncertain_range_m) > VERTICAL_TERRAIN_COHERENCE_M) {
                e->uncertain_range_m = range;
                e->uncertain_count = 1;
                e->uncertain_since_ms = stamp;
            } else {
                e->uncertain_range_m += 0.35f * (range - e->uncertain_range_m);
                ++e->uncertain_count;
            }
            if (e->uncertain_count >= 3 && stamp >= e->uncertain_since_ms &&
                stamp - e->uncertain_since_ms >= 40 && range >= 0.12f) {
                /* If uncertainty came from >20 rejected in_jump frames (aircraft
                 * climbed/descended past the gate) rather than a dead sensor over
                 * a stepped platform, restore true range altitude instead of
                 * corrupting ground_m by several meters. */
                if (e->rejected_ranges > 20 && fabsf(e->ground_m) < 0.05f &&
                    fabsf(predicted - e->uncertain_range_m) > 0.60f) {
                    e->altitude_m = e->uncertain_range_m + e->ground_m;
                } else {
                    e->ground_m = predicted - e->uncertain_range_m;
                }
                e->last_accepted_z_m = range + e->ground_m;
                e->last_accepted_ms = stamp;
                e->velocity_m_s = 0.0f;
                e->uncertain_count = 0;
                e->candidate_count = 0;
                e->rejected_ranges = 0;
                e->in_jump = 0;
                e->innovation_m = 0.0f;
                e->corrected_ms = now;
                e->fresh_correction = 1;
                e->correction_dt_s = dt;
                e->mode = VERTICAL_TRACKING;
                e->reason = "range_reacquired";
            }
        } else if (fabsf(residual) > gate &&
                   (e->in_jump || fabsf(innovation_change) > VERTICAL_JUMP_STEP_M)) {
            e->in_jump = 1;
            ++e->rejected_ranges;
            /* A valid close surface can be the roof of a passing vehicle.
             * Require the same coherent plateau as any other surface; a brief
             * close return still cannot rebase the aircraft estimate. */
            if (range < VERTICAL_MIN_TERRAIN_RANGE_M) {
                e->candidate_count = 0;
                e->reason = "range_outlier";
            } else {
                e->reason = "terrain_candidate";
                float ground = predicted - range;
                int range_step_ok = !e->candidate_count ||
                                    fabsf(range - e->prev_candidate_range_m) <= 0.06f;
                e->prev_candidate_range_m = range;
                if (!e->candidate_count || !range_step_ok ||
                    fabsf(ground - e->candidate_ground_m) > VERTICAL_TERRAIN_COHERENCE_M) {
                    e->candidate_ground_m = ground;
                    e->candidate_count = 1;
                    e->candidate_since_ms = stamp;
                } else {
                    e->candidate_ground_m += 0.25f * (ground - e->candidate_ground_m);
                    ++e->candidate_count;
                }
                /* Persistent, coherent new ground (>=200 ms & >=11 frames):
                 * rebase the surface, never z or vz. Transient spikes/glitches
                 * (<200 ms) therefore cause zero thrust or altitude kick. */
                if (e->candidate_count >= VERTICAL_TERRAIN_MIN_SAMPLES &&
                    stamp >= e->candidate_since_ms &&
                    stamp - e->candidate_since_ms >= VERTICAL_TERRAIN_MIN_MS) {
                    e->ground_m = e->candidate_ground_m;
                    e->last_accepted_z_m = range + e->ground_m;
                    e->last_accepted_ms = stamp;
                    e->candidate_count = 0;
                    e->in_jump = 0;
                    e->innovation_m = 0.0f;
                    ++e->terrain_changes;
                    e->corrected_ms = now;
                    e->fresh_correction = 1;
                    e->correction_dt_s = dt;
                    e->mode = VERTICAL_TRACKING;
                    e->reason = "terrain_rebased";
                }
            }
        } else {
            e->in_jump = 0;
            e->candidate_count = 0;
            e->uncertain_count = 0;
            float dt_acc = e->last_accepted_ms && stamp > e->last_accepted_ms ?
                           clip((stamp - e->last_accepted_ms) * 0.001f, 0.005f, 0.25f) : dt;
            float vz_raw = clip((z_meas - e->last_accepted_z_m) / dt_acc, -2.5f, 2.5f);
            float alpha_v = dt_acc / (VERTICAL_VEL_TAU_S + dt_acc);
            e->velocity_m_s = clip(e->velocity_m_s + alpha_v * (vz_raw - e->velocity_m_s), -2.5f, 2.5f);
            float z_now = z_meas + e->velocity_m_s * age;
            float alpha_z = dt_acc / (VERTICAL_ALT_TAU_S + dt_acc);
            e->altitude_m += alpha_z * (z_now - e->altitude_m);
            e->last_accepted_z_m = z_meas;
            e->last_accepted_ms = stamp;
            e->corrected_ms = now;
            e->fresh_correction = 1;
            e->correction_dt_s = dt;
            e->mode = VERTICAL_TRACKING;
            e->reason = "none";
        }
    } else if (range_valid && now - e->corrected_ms <= 100 && !e->in_jump && !e->candidate_count) {
        e->mode = VERTICAL_TRACKING;
        e->reason = "none";
    }

    if (now - e->corrected_ms > VERTICAL_UNCERTAIN_TIMEOUT_MS) {
        e->mode = VERTICAL_UNCERTAIN;
        e->reason = "height_unobservable";
        e->velocity_m_s = clip(e->velocity_m_s * 0.92f, -1.0f, 1.0f);
    }
    return isfinite(e->altitude_m) && isfinite(e->velocity_m_s) ? 0 : -1;
}
