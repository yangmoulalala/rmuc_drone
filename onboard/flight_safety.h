#ifndef DRONE_FLIGHT_SAFETY_H
#define DRONE_FLIGHT_SAFETY_H
#include "msp.h"
#define SAFETY_RATE_LIMIT 1.2f
#define SAFETY_TILT_LIMIT 0.34906585f
#define SAFETY_STARTUP_MS 600
#define ALIGNMENT_HISTORY MSP_GYRO_HISTORY

typedef enum {
    FLIGHT_SAFETY_VISION = 0,
    FLIGHT_SAFETY_LEVEL_RECOVERY = 1,
    FLIGHT_SAFETY_POSITION_HOLD = 2
} FlightSafetyMode;

typedef struct {
    uint64_t times[ALIGNMENT_HISTORY];
    float rates[ALIGNMENT_HISTORY][3];
    unsigned count;
} FlightAlignment;

typedef struct {
    int active, limited;
    uint64_t engaged_ms, last_ms;
    float previous_rates[3];
} FlightSafety;

/* All times use monotonic receipt clocks. This compensates sampled rotation,
 * not unmeasured MSP transport/exposure latency or translational motion. */
int flight_align(FlightAlignment *state, const MspClient *m, uint64_t now_ms,
                 uint64_t image_ms, const float sensor_uv[2], float gravity[3],
                 float aligned_uv[2]);
void flight_safety_reset(FlightSafety *state);
/* Input/output actions use the unchanged policy Newton/rad/s convention.
 * Recovery is bounded by TargetGuard; this function cannot arm or change modes. */
int flight_safety_apply(FlightSafety *state, uint64_t now_ms,
                        const float gravity[3], const float rates[3],
                        const float uv[2], float lamp_px, FlightSafetyMode mode,
                        const float proposed[4], float output[4]);
#endif
