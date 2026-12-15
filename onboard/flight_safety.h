#ifndef DRONE_FLIGHT_SAFETY_H
#define DRONE_FLIGHT_SAFETY_H
#include "hardware_config.h"
#include "msp.h"
#define SAFETY_RATE_LIMIT 2.5f
#define SAFETY_VISION_RATE_LIMIT 1.2f
#define SAFETY_VISION_YAW_RATE_LIMIT 0.85f
#define SAFETY_TILT_LIMIT 0.52359878f
#define SAFETY_VISION_TILT_LIMIT 0.34906585f
#define SAFETY_STARTUP_MS 600
#define ALIGNMENT_HISTORY MSP_GYRO_HISTORY
#if DRONE_HW_VERSION == 2
/* SC3336 RAW10 full-FOV 1152x320 (HTS=1350, VTS=360 @ 92.5926 Hz with VBLANK=40)
 * has a 30.0000 us/row line period (1350 / 45 MHz); prepare_camera.sh sets exposure=70. */
#define CAMERA_RAW10_ROW_PERIOD_US 30.000000
#else
/* SC3336 RAW10 wide-VFOV 800x424 (HTS=1250, VTS=480 @ 75.000 Hz with VBLANK=56)
 * has a 27.7778 us/row line period (1250 / 45 MHz); prepare_camera.sh sets exposure=70. */
#define CAMERA_RAW10_ROW_PERIOD_US 27.777778
#endif
#define CAMERA_RAW10_EXPOSURE_LINES 70.0

typedef enum {
    FLIGHT_SAFETY_VISION = 0,
    FLIGHT_SAFETY_LEVEL_RECOVERY = 1,
    FLIGHT_SAFETY_POSITION_HOLD = 2,
    FLIGHT_SAFETY_CONTINUOUS_STRIKE = 3,
    FLIGHT_SAFETY_IMPACT_ARREST = 4
} FlightSafetyMode;

typedef struct {
    double times[ALIGNMENT_HISTORY];
    float rates[ALIGNMENT_HISTORY][3];
    unsigned count;
} FlightAlignment;

typedef struct {
    int active, limited;
    uint64_t engaged_ms, last_ms;
    float previous_rates[3];
} FlightSafety;

/* Sample spacing follows the FC clock, bounded in the host monotonic epoch.
 * Rolling-shutter row midpoint compensates SC3336 line readout phase; one-way
 * transport latency and translation remain separate from this helper. */
double flight_camera_exposure_midpoint_ms(uint64_t sof_us, float row_px,
                                          int image_height, double row_period_us,
                                          double exposure_lines, double now_ms);
int flight_align_ms(FlightAlignment *state, const MspClient *m, double now_ms,
                    double image_ms, const float sensor_uv[2], float gravity[3],
                    float aligned_uv[2]);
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
