#include "policy_runtime.h"
#include "hardware_config.h"

#include <math.h>

#include "policy.h"

static float hidden1[POLICY_HIDDEN];
static float hidden2[POLICY_HIDDEN];
static float normalized[POLICY_OBS_DIM];

int policy_observation_dim(void) { return POLICY_OBS_DIM; }

const char *policy_identity(void)
{
#ifdef ACME_POLICY_ID
    return ACME_POLICY_ID;
#else
    return "historical_unidentified";
#endif
}

int policy_hardware_matches(float mass_kg, float tilt_deg)
{
#if defined(ACME_POLICY_CAMERA_TILT_DEG) && defined(ACME_POLICY_MASS_KG) && \
    defined(ACME_POLICY_CAMERA_OFFSET_X_M) && defined(ACME_POLICY_CAMERA_OFFSET_Z_M) && \
    defined(ACME_POLICY_CAMERA_FX) && defined(ACME_POLICY_CAMERA_FY) && \
    defined(ACME_POLICY_CAMERA_CX) && defined(ACME_POLICY_CAMERA_CY) && \
    defined(ACME_POLICY_CAMERA_K1) && defined(ACME_POLICY_CAMERA_K2) && \
    defined(ACME_POLICY_CAMERA_P1) && defined(ACME_POLICY_CAMERA_P2) && \
    defined(ACME_POLICY_CAMERA_K3) && defined(ACME_POLICY_CAMERA_TARGET_WIDTH_M) && \
    defined(ACME_POLICY_CAMERA_TARGET_HEIGHT_M) && defined(ACME_POLICY_CAMERA_LAMP_LENGTH_M)
    return fabsf(ACME_POLICY_CAMERA_TILT_DEG-tilt_deg)<0.001f &&
           fabsf(ACME_POLICY_MASS_KG-mass_kg)<0.00001f &&
           fabsf(ACME_POLICY_CAMERA_OFFSET_X_M-CAMERA_OFFSET_X_M)<1e-5f &&
           fabsf(ACME_POLICY_CAMERA_OFFSET_Z_M-CAMERA_OFFSET_Z_M)<1e-5f &&
           fabsf(ACME_POLICY_CAMERA_FX-CAMERA_FX)<2e-5f &&
           fabsf(ACME_POLICY_CAMERA_FY-CAMERA_FY)<2e-5f &&
           fabsf(ACME_POLICY_CAMERA_CX-CAMERA_CX)<2e-5f &&
           fabsf(ACME_POLICY_CAMERA_CY-CAMERA_CY)<2e-5f &&
           fabsf(ACME_POLICY_CAMERA_K1-CAMERA_K1)<2e-5f &&
           fabsf(ACME_POLICY_CAMERA_K2-CAMERA_K2)<2e-5f &&
           fabsf(ACME_POLICY_CAMERA_P1-CAMERA_P1)<2e-5f &&
           fabsf(ACME_POLICY_CAMERA_P2-CAMERA_P2)<2e-5f &&
           fabsf(ACME_POLICY_CAMERA_K3-CAMERA_K3)<2e-5f &&
           fabsf(ACME_POLICY_CAMERA_TARGET_WIDTH_M-CAMERA_TARGET_WIDTH_M)<1e-6f &&
           fabsf(ACME_POLICY_CAMERA_TARGET_HEIGHT_M-CAMERA_TARGET_HEIGHT_M)<1e-6f &&
           fabsf(ACME_POLICY_CAMERA_LAMP_LENGTH_M-CAMERA_LAMP_LENGTH_M)<1e-6f;
#else
    (void)mass_kg; (void)tilt_deg;
    return 0; /* Missing geometry provenance cannot activate a new runtime. */
#endif
}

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
