/* Host benchmark of the exact C code that will run on the SG2002.
 * Build: gcc -O2 -march=native -o /tmp/polbench deploy/policy.c deploy/policy_bench.c -lm
 *
 * This measures the FORWARD PASS ONLY.  On the vehicle the wall-clock budget is
 * dominated by the vision front-end (4-8 ms blob + 3-6 ms quad fit), so treat
 * these numbers as "policy cost", not "total latency".
 */
#include <math.h>
#include <stdio.h>
#include <time.h>

#include "policy.h"

void policy_forward(const float *obs, float *act);

static double now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

int main(void)
{
    static float obs[POLICY_OBS_DIM], act[POLICY_OUT_DIM];
    for (int i = 0; i < POLICY_OBS_DIM; ++i)
        obs[i] = 0.1f * (float)(i % 7) - 0.3f;

    const int N = 2000000;
    /* warm up + stop the optimiser removing the call */
    for (int i = 0; i < 1000; ++i) policy_forward(obs, act);
    volatile float sink = act[0];
    (void)sink;

    double t0 = now_ms();
    for (int i = 0; i < N; ++i) {
        obs[0] = (float)(i & 7) * 0.01f;      /* defeat loop-invariant hoisting */
        policy_forward(obs, act);
        sink = sink + act[0];
    }
    double t1 = now_ms();

    double us = (t1 - t0) * 1e3 / N;
    printf("%s: %d -> %d -> %d -> %d\n",
           "policy_forward", POLICY_OBS_DIM, POLICY_HIDDEN, POLICY_HIDDEN,
           POLICY_OUT_DIM);
    printf("  host x86-64 gcc -O2 : %.3f us/frame\n", us);

    /* Scaled estimate for the target.  The C906 is a 1 GHz in-order scalar
     * core without a vector unit for float32; a conservative instruction-rate
     * ratio vs a modern OoO x86 core is 20-50x for a dense float MAC loop. */
    printf("  SG2002 C906 @1 GHz  : %.2f - %.2f ms/frame "
           "(20-50x slower, conservative)\n", us * 20 / 1e3, us * 50 / 1e3);
    printf("  control period      : 33.3 ms (30 Hz)\n");
    printf("  => %.1f%% - %.1f%% of the budget\n",
           100 * us * 20 / 1e3 / 33.3, 100 * us * 50 / 1e3 / 33.3);
    return 0;
}
