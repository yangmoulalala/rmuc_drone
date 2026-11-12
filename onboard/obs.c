#include "obs.h"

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
    const float tilt = 0.2079116908f;
    const float tilt_cos = 0.9781476007f;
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
