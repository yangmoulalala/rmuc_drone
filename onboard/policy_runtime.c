#include "policy_runtime.h"

#include <math.h>

#include "policy.h"

static float hidden1[POLICY_HIDDEN];
static float hidden2[POLICY_HIDDEN];
static float normalized[POLICY_OBS_DIM];

int policy_observation_dim(void) { return POLICY_OBS_DIM; }

static void dense_tanh(int rows, int cols, const float *weights,
                       const float *bias, const float *input, float *output)
{
    int i, j;
    for (i = 0; i < rows; ++i) {
        float sum = bias[i];
        for (j = 0; j < cols; ++j)
            sum += weights[i * cols + j] * input[j];
        output[i] = tanhf(sum);
    }
}

void policy_forward(const float *obs, float *action)
{
    int i, j;
    for (i = 0; i < POLICY_OBS_DIM; ++i)
        normalized[i] = (obs[i] - ACME_POLICY_obs_mean[i]) / ACME_POLICY_obs_std[i];
    dense_tanh(POLICY_HIDDEN, POLICY_OBS_DIM, ACME_POLICY_W1,
               ACME_POLICY_b1, normalized, hidden1);
    dense_tanh(POLICY_HIDDEN, POLICY_HIDDEN, ACME_POLICY_W2,
               ACME_POLICY_b2, hidden1, hidden2);
    for (i = 0; i < POLICY_OUT_DIM; ++i) {
        float sum = ACME_POLICY_b3[i];
        for (j = 0; j < POLICY_HIDDEN; ++j)
            sum += ACME_POLICY_W3[i * POLICY_HIDDEN + j] * hidden2[j];
        action[i] = tanhf(sum);
    }
}

void policy_to_command(const float *action, float max_thrust, float max_rate,
                       float command[4])
{
    command[0] = (action[0] * 0.5f + 0.5f) * max_thrust;
    command[1] = action[1] * max_rate;
    command[2] = action[2] * max_rate;
    command[3] = action[3] * max_rate;
}
