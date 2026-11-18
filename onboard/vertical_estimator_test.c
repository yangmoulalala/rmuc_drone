#include "vertical_estimator.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static MspClient input(uint64_t now, float accel)
{
    MspClient m = {0};
    m.accel_valid = 1;
    m.last_accel_ms = now;
    m.accel_up_m_s2 = accel;
    return m;
}

int main(void)
{
    VerticalEstimator e = {0};
    /* Raised object then lower ground, with no aircraft motion: preserve
     * altitude/velocity and move only the terrain reference. */
    for (unsigned i = 0; i < 200; ++i) {
        uint64_t t = 1000 + i * 20;
        MspClient m = input(t, 0.0f);
        float range = i < 30 ? 1.0f : i < 100 ? 0.3f : 1.4f;
        if (i == 150) range = 0.116f; /* isolated flight-like spurious return */
        assert(!vertical_estimator_update(&e, &m, t, range, t, 1));
        assert(fabsf(e.altitude_m - 1.0f) < 0.005f && fabsf(e.velocity_m_s) < 0.005f);
    }
    assert(e.terrain_changes == 2 && fabsf(e.ground_m + 0.4f) < 0.005f);
    assert(e.rejected_ranges >= 7);

    /* Flight 7 exact anomaly: ~150 ms dip to 116->114 mm (<20 cm occlusion)
     * followed by 331->342 mm transition and return to 885 mm: must NEVER
     * rebase ground_m onto 114 mm and must recover tracking at 885 mm. */
    e = (VerticalEstimator){0};
    static const float f7_mm[] = {
        824, 824, 824, 116, 115, 115, 114, 114, 114, 331, 342, 885, 882, 880
    };
    for (unsigned i = 0; i < sizeof(f7_mm) / sizeof(f7_mm[0]); ++i) {
        uint64_t t = 5000 + i * 20;
        MspClient m = input(t, -6.5f);
        assert(!vertical_estimator_update(&e, &m, t, f7_mm[i] * 0.001f, t, 1));
        assert(fabsf(e.altitude_m - 0.85f) < 0.08f);
    }
    assert(e.terrain_changes == 0 && e.mode == VERTICAL_TRACKING);

    /* Smooth real climb/descent must track z and vz cleanly even when a 30 cm
     * object appears mid-ascent AND RAW_IMU suffers -9.2 m/s^2 vibration clipping. */
    for (int terrain = 0; terrain < 2; ++terrain) {
        e = (VerticalEstimator){0};
        float z = 1.0f, v = 0.0f;
        for (unsigned i = 0; i < 250; ++i) {
            uint64_t t = 10000 + i * 20;
            float a = (i >= 50 && i < 100) ? 0.5f : (i >= 100 && i < 150) ? -0.5f : 0.0f;
            if (i) { z += v * 0.02f + 0.5f * a * 0.0004f; v += a * 0.02f; }
            /* Inject severe rectified MEMS vibration (-9.2 m/s^2) as seen in v3 flights. */
            MspClient m = input(t, -9.2f);
            float ground = (terrain && i >= 75) ? 0.3f : 0.0f;
            assert(!vertical_estimator_update(&e, &m, t, z - ground, t, 1));
            assert(fabsf(e.altitude_m - z) < 0.06f);
            if (!e.in_jump && i > 90) assert(fabsf(e.velocity_m_s - v) < 0.08f);
        }
        assert(e.terrain_changes == (unsigned)terrain && fabsf(e.altitude_m - 1.5f) < 0.02f);
    }

    /* v3 Flight #2 exact hover vibration offset (+0.50 m/s^2 at constant 993 mm)
     * and v3 Flight #1 climb (+1.0 m/s upward while acc_up = -9.2 m/s^2):
     * velocity must be exact zero in hover and strictly positive in climb. */
    e = (VerticalEstimator){0};
    for (unsigned i = 0; i < 200; ++i) {
        uint64_t t = 20000 + i * 20;
        MspClient m = input(t, 0.50f);
        assert(!vertical_estimator_update(&e, &m, t, 0.993f, t, 1));
    }
    assert(!e.terrain_changes && fabsf(e.altitude_m - 0.993f) < 1e-4f);
    assert(fabsf(e.velocity_m_s) < 1e-5f);

    for (unsigned i = 1; i <= 25; ++i) {
        uint64_t t = 24000 + i * 20;
        MspClient m = input(t, -9.20f);
        m.accel_valid = (i % 3 != 0); /* also immune to RAW_IMU packet drops */
        float climb_z = 0.993f + 0.020f * (float)i; /* +1.0 m/s true climb */
        assert(!vertical_estimator_update(&e, &m, t, climb_z, t, 1));
    }
    assert(e.mode == VERTICAL_TRACKING && e.velocity_m_s > 0.85f && e.altitude_m > 1.45f);

    e = (VerticalEstimator){0};
    uint64_t now = 50000;
    MspClient m = input(now, 0.0f);
    assert(!vertical_estimator_update(&e, &m, now, 1.0f, now, 1));
    for (unsigned i = 1; i < 65; ++i) {
        m = input(now + i * 20, 0.0f);
        assert(!vertical_estimator_update(&e, &m, now + i * 20, 0.0f, 0, 0));
    }
    assert(e.mode == VERTICAL_UNCERTAIN);
    /* Recovery after >1s uncertain outage once 3 coherent valid ranges arrive. */
    for (unsigned i = 65; i <= 68; ++i) {
        uint64_t t = now + i * 20;
        m = input(t, 0.0f);
        m.accel_valid = 0; /* recovery works even without RAW_IMU */
        assert(!vertical_estimator_update(&e, &m, t, 0.95f, t, 1));
    }
    assert(e.mode == VERTICAL_TRACKING);
    puts("vertical estimator PASS: pure-ToF vibration immunity (-9.2 m/s^2), terrain rebase, Flight-7 spike, outages and recovery");
    return 0;
}
