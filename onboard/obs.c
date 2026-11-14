#include "obs.h"
#include "hardware_config.h"

#include <math.h>
#include <string.h>

static float clipf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void obs_reset(ObsState *state, float mass, float max_thrust)
{
    memset(state, 0, sizeof(*state));
    state->action_history[12] = 2.0f * mass * 9.81f / max_thrust - 1.0f;
}

void obs_frame(ObsState *state, const float g_b[3], const float rates[3],
               const float uv_raw[2], int valid, int quad_ok, float z_est,
               float aspect, const float n_b[3], float k_hat,
               float dt, float obs[OBS_DIM])
{
    const float logr_min = -1.6094379124341003f;
    const float logr_max = 3.4011973816621555f;
    const float kx = 0.8540813798f;
    const float ky = 0.4804207761f;
    const float tilt = CAMERA_TILT_SIN;
    const float tilt_cos = CAMERA_TILT_COS;
    float uv[2], uv_prev[2], logr, dlogr;
    float ray[3], ray_norm, o_b[3], o_dot[3];
    int i;

    memset(obs, 0, sizeof(float) * OBS_DIM);
    if (z_est < 0.2f) z_est = 0.2f;
    logr = logf(z_est);
    if (!state->initialized) {
        state->prev_uv[0] = uv_raw[0];
        state->prev_uv[1] = uv_raw[1];
        state->prev_logr = logr;
        state->initialized = 1;
    }

    uv_prev[0] = state->prev_uv[0];
    uv_prev[1] = state->prev_uv[1];
    if (valid) {
        uv[0] = uv_raw[0];
        uv[1] = uv_raw[1];
    } else {
        uv[0] = state->prev_uv[0];
        uv[1] = state->prev_uv[1];
        logr = state->prev_logr;
    }
    dlogr = logr - state->prev_logr;
    state->age = valid ? 0.0f : clipf(state->age + 1.0f, 0.0f, 5.0f);

    for (i = 0; i < 3; ++i) obs[i] = g_b[i];
    for (i = 0; i < 3; ++i) obs[3 + i] = clipf(rates[i] / 10.0f, -1.5f, 1.5f);
    obs[6] = uv[0]; obs[7] = uv[1]; obs[8] = valid ? 1.0f : 0.0f;
    obs[9] = clipf(logr, logr_min, logr_max);
    obs[10] = clipf(aspect - 1.0f, -1.5f, 1.5f);
    if (valid && quad_ok) {
        obs[11] = n_b[0]; obs[12] = n_b[1]; obs[13] = n_b[2]; obs[14] = 1.0f;
    }
    obs[15] = uv_prev[0]; obs[16] = uv_prev[1]; obs[17] = dlogr;
    obs[18] = state->age / 5.0f;
    memcpy(obs + 19, state->action_history, sizeof(state->action_history));

    ray[0] = uv[0] * kx;
    ray[1] = -uv[1] * ky;
    ray[2] = 1.0f;
    ray_norm = sqrtf(ray[0] * ray[0] + ray[1] * ray[1] + ray[2] * ray[2]);
    if (ray_norm < 1e-6f) ray_norm = 1e-6f;
    for (i = 0; i < 3; ++i) ray[i] /= ray_norm;

    o_b[0] = expf(obs[9]) * (tilt * ray[1] + tilt_cos * ray[2]);
    o_b[1] = expf(obs[9]) * (-ray[0]);
    o_b[2] = expf(obs[9]) * (-tilt_cos * ray[1] + tilt * ray[2]);
    if (!state->have_o_prev) {
        o_dot[0] = o_dot[1] = o_dot[2] = 0.0f;
        state->have_o_prev = 1;
    } else {
        for (i = 0; i < 3; ++i)
            o_dot[i] = 0.6f * state->o_dot_state[i] +
                       0.4f * (o_b[i] - state->o_prev[i]) / dt;
    }
    for (i = 0; i < 3; ++i) {
        state->o_dot_state[i] = o_dot[i];
        state->o_prev[i] = o_b[i];
        obs[35 + i] = clipf(o_b[i], -30.0f, 30.0f);
        obs[38 + i] = clipf(o_dot[i], -15.0f, 15.0f);
    }
    obs[41] = k_hat - 1.0f;

    state->prev_uv[0] = uv[0]; state->prev_uv[1] = uv[1];
    state->prev_logr = logr;
}

void obs_push_action(ObsState *state, const float action[4])
{
    memmove(state->action_history, state->action_history + 4, sizeof(float) * 12);
    memcpy(state->action_history + 12, action, sizeof(float) * 4);
}

void obs_timeline_reset(ObsTimeline *t, float mass, float max_thrust)
{
    memset(t, 0, sizeof(*t));
    obs_reset(&t->initial, mass, max_thrust);
}

static int timeline_index(const ObsTimeline *t, int i)
{
    return (t->start + i) % OBS_TIMELINE_CAPACITY;
}

/* Observations interpolate at t-33 ms; applied commands use causal hold. */
static ObsState timeline_previous(const ObsTimeline *t, double when)
{
    int i, a, b;
    float w;
    ObsState result;
    if (!t->count) return t->initial;
    a = timeline_index(t, 0);
    if (when <= t->times[a]) return t->states[a];
    for (i = 1; i < t->count; ++i) {
        b = timeline_index(t, i);
        if (t->times[b] >= when) {
            w = (float)((when - t->times[a]) / (t->times[b] - t->times[a]));
            result = t->states[a];
            for (int j = 0; j < 2; ++j)
                result.prev_uv[j] += w * (t->states[b].prev_uv[j] - result.prev_uv[j]);
            result.prev_logr += w * (t->states[b].prev_logr - result.prev_logr);
            for (int j = 0; j < 3; ++j) {
                result.o_prev[j] += w * (t->states[b].o_prev[j] - result.o_prev[j]);
                result.o_dot_state[j] += w * (t->states[b].o_dot_state[j] - result.o_dot_state[j]);
            }
            return result;
        }
        a = b;
    }
    return t->states[a];
}

static const float *timeline_action(const ObsTimeline *t, double when)
{
    int i;
    for (i = t->count - 1; i >= 0; --i) {
        int k = timeline_index(t, i);
        if (t->times[k] <= when + 1e-8) return t->actions[k];
    }
    /* Preserve reset's four training-step commands during startup. */
    if (t->count) {
        double age = (when - t->times[t->start]) / OBS_TRAIN_PERIOD;
        int k = 4 + (int)floor(age + 1e-8);
        if (k < 0) k = 0;
        if (k > 3) k = 3;
        return t->initial.action_history + 4*k;
    }
    return t->initial.action_history;
}

void obs_frame_at(ObsTimeline *t, double time_s,
                  const float g_b[3], const float rates[3], const float uv[2],
                  int valid, int quad_ok, float z_est, float aspect,
                  const float n_b[3], float k_hat, float obs[OBS_DIM])
{
    ObsState previous = timeline_previous(t, time_s - OBS_TRAIN_PERIOD);
    float history[16];
    double interval = OBS_TRAIN_PERIOD;
    double dt = t->count ? time_s - t->last_time : OBS_TRAIN_PERIOD;
    int i, k;
    if (dt < 0) dt = 0;
    if (dt > interval) interval = dt;
    /* Invalid measurements hold the newest valid position, not t-33 ms. */
    if (!valid && t->count) {
        const ObsState *latest = &t->states[timeline_index(t, t->count - 1)];
        uv = latest->prev_uv;
        z_est = expf(latest->prev_logr);
    }
    for (i = 0; i < 4; ++i) {
        const float *a = t->count ? timeline_action(t, time_s - (4-i)*OBS_TRAIN_PERIOD)
                                 : t->initial.action_history + 4*i;
        memcpy(history + 4*i, a, 4*sizeof(float));
    }
    memcpy(previous.action_history, history, sizeof(history));
    /* uv/logr already hold their latest values above; valid=1 is intentional
     * only for constructing geometry. Restore detection flags afterwards. */
    obs_frame(&previous, g_b, rates, uv, 1, valid && quad_ok, z_est,
              aspect, n_b, k_hat, (float)interval, obs);
    t->lost_time = valid ? 0 : t->lost_time + dt;
    previous.age = clipf((float)(t->lost_time / OBS_TRAIN_PERIOD), 0, 5);
    obs[8] = valid ? 1 : 0;
    obs[18] = previous.age / 5;
    if (t->count == OBS_TIMELINE_CAPACITY) {
        t->start = (t->start + 1) % OBS_TIMELINE_CAPACITY;
        --t->count;
    }
    k = timeline_index(t, t->count++);
    t->times[k] = t->last_time = time_s;
    t->states[k] = previous;
    /* Default to the previous actual command until the guard supplies one. */
    memcpy(t->actions[k], history + 12, 4*sizeof(float));
}

void obs_action_at(ObsTimeline *t, const float applied[4])
{
    if (t->count)
        memcpy(t->actions[timeline_index(t, t->count - 1)], applied, 4*sizeof(float));
}
