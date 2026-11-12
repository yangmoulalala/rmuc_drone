#include <math.h>
#include <stdio.h>

#include "policy.h"
#include "policy_runtime.h"

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : "golden.txt";
    FILE *f = fopen(path, "r");
    int n, odim, adim, sample, i;
    double max_error = 0.0, sum_error = 0.0;
    float obs[POLICY_OBS_DIM], expected[4], actual[4];
    if (!f) { perror(path); return 1; }
    if (fscanf(f, "%d %d %d", &n, &odim, &adim) != 3 ||
        odim != POLICY_OBS_DIM || adim != 4) return 1;
    for (sample = 0; sample < n; ++sample) {
        for (i = 0; i < odim; ++i) if (fscanf(f, "%f", &obs[i]) != 1) return 1;
        for (i = 0; i < adim; ++i) if (fscanf(f, "%f", &expected[i]) != 1) return 1;
        policy_forward(obs, actual);
        for (i = 0; i < adim; ++i) {
            double error = fabs((double)actual[i] - expected[i]);
            if (error > max_error) max_error = error;
            sum_error += error;
        }
    }
    fclose(f);
    printf("policy n=%d max_error=%.3e mean_error=%.3e %s\n", n, max_error,
           sum_error / (n * adim), max_error < 1e-5 ? "PASS" : "FAIL");
    return max_error < 1e-5 ? 0 : 2;
}
