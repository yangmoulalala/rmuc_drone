/* Reference C implementation of the policy forward pass.
 *
 * This is the code that runs on the SG2002 / RV1103.  It is deliberately
 * dumb: no allocator, no framework, ~1.5 KB of scratch, and no dependency on
 * ONNX Runtime / TPU-MLIR / RKNN.  Compile it on the host first and check it
 * against deploy/golden.npz (see deploy/test_c.sh) -- that is the whole
 * verification story, and it catches every bug that a framework would
 * otherwise hide.
 *
 * Build (host):
 *     gcc -O2 -o /tmp/poltest deploy/policy.c deploy/policy_test.c -lm
 */
#include <math.h>
#include <string.h>

#include "policy.h"

static float h1[POLICY_HIDDEN];
static float h2[POLICY_HIDDEN];
static float z[POLICY_OBS_DIM];

/* y = tanh(W x + b), W is (rows x cols) in row-major order.
 * `scale` is NULL for fp32 (POLICY_DEQUANT collapses to a plain read) and a
 * per-output-neuron array for int8. */
static void dense(int rows, int cols,
                  const void *W, const float *scale, const float *b,
                  const float *x, float *y)
{
    for (int i = 0; i < rows; ++i) {
        float acc = b[i];
        for (int j = 0; j < cols; ++j) {
#ifdef POLICY_INT8
            acc += POLICY_DEQUANT((const signed char *)W, scale, rows, cols, i, j)
                   * x[j];
#else
            (void)scale;
            acc += POLICY_DEQUANT((const float *)W, scale, rows, cols, i, j)
                   * x[j];
#endif
        }
        y[i] = tanhf(acc);
    }
}

/* Normalise, two hidden layers, linear output.  Returns the 4-vector.
 * `act` is written in place; no allocation, safe to call at 30 Hz forever. */
void policy_forward(const float *obs, float *act)
{
    /* z = (obs - mean) / std  -- baked-in buffers, so this is the only
     * preprocessing the vehicle needs to do. */
    for (int j = 0; j < POLICY_OBS_DIM; ++j)
        z[j] = (obs[j] - ACME_POLICY_obs_mean[j]) / ACME_POLICY_obs_std[j];

#ifdef POLICY_INT8
    dense(POLICY_HIDDEN, POLICY_OBS_DIM, ACME_POLICY_W1_q,
          ACME_POLICY_W1_scale, ACME_POLICY_b1, z, h1);
    dense(POLICY_HIDDEN, POLICY_HIDDEN, ACME_POLICY_W2_q,
          ACME_POLICY_W2_scale, ACME_POLICY_b2, h1, h2);
    /* output layer: no tanh inside dense(), applied below */
    for (int i = 0; i < POLICY_OUT_DIM; ++i) {
        float acc = ACME_POLICY_b3[i];
        for (int j = 0; j < POLICY_HIDDEN; ++j)
            acc += POLICY_DEQUANT(ACME_POLICY_W3_q, ACME_POLICY_W3_scale,
                                  POLICY_OUT_DIM, POLICY_HIDDEN, i, j) * h2[j];
        act[i] = tanhf(acc);
    }
#else
    dense(POLICY_HIDDEN, POLICY_OBS_DIM, ACME_POLICY_W1, NULL,
          ACME_POLICY_b1, z, h1);
    dense(POLICY_HIDDEN, POLICY_HIDDEN, ACME_POLICY_W2, NULL,
          ACME_POLICY_b2, h1, h2);
    for (int i = 0; i < POLICY_OUT_DIM; ++i) {
        float acc = ACME_POLICY_b3[i];
        for (int j = 0; j < POLICY_HIDDEN; ++j)
            acc += ACME_POLICY_W3[i * POLICY_HIDDEN + j] * h2[j];
        act[i] = tanhf(acc);
    }
#endif
}

/* Policy output -> the four values Betaflight receives at 250 Hz.
 *   T      = (a0*0.5+0.5) * max_thrust        [N]
 *   wx..wz = a1..a3 * max_rate                [rad/s]
 * Identical to the first lines of sim/env.py:GapEnv.step(). */
void policy_to_command(const float *act, float max_thrust, float max_rate,
                       float *T, float *wx, float *wy, float *wz)
{
    *T  = (act[0] * 0.5f + 0.5f) * max_thrust;
    *wx = act[1] * max_rate;
    *wy = act[2] * max_rate;
    *wz = act[3] * max_rate;
}
