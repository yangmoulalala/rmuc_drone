/* Host-side verification of deploy/policy.c against deploy/golden.npz.
 * Build+run: bash deploy/test_c.sh
 * Reads the golden vectors as a flat text file written by export_c.py. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "policy.h"

void policy_forward(const float *obs, float *act);

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : "deploy/golden.txt";
    FILE *f = fopen(path, "r");
    if (!f) { perror(path); return 1; }
    int n, odim, adim;
    if (fscanf(f, "%d %d %d", &n, &odim, &adim) != 3) return 1;
    if (odim != POLICY_OBS_DIM || adim != POLICY_OUT_DIM) {
        printf("dim mismatch: golden %dx%d vs header %dx%d\n",
               odim, adim, POLICY_OBS_DIM, POLICY_OUT_DIM);
        return 1;
    }
    float obs[POLICY_OBS_DIM], ref[POLICY_OUT_DIM], act[POLICY_OUT_DIM];
    double maxerr = 0.0, maxref = 0.0, sumerr = 0.0;
    for (int s = 0; s < n; ++s) {
        for (int i = 0; i < odim; ++i)
            if (fscanf(f, "%f", &obs[i]) != 1) return 1;
        for (int i = 0; i < adim; ++i)
            if (fscanf(f, "%f", &ref[i]) != 1) return 1;
        policy_forward(obs, act);
        for (int i = 0; i < adim; ++i) {
            double e = fabs((double)act[i] - ref[i]);
            if (e > maxerr) maxerr = e;
            sumerr += e;
            if (fabs(ref[i]) > maxref) maxref = fabs(ref[i]);
        }
    }
    fclose(f);
    printf("%-24s n=%d  max|err|=%.3e  mean|err|=%.3e  max|ref|=%.3f\n",
           argv[0], n, maxerr, sumerr / (n * adim), maxref);
    printf("%s (threshold 1e-5)\n", maxerr < 1e-5 ? "PASS" : "FAIL");
    return maxerr < 1e-5 ? 0 : 2;
}
