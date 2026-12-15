#ifndef DRONE_MTF02_H
#define DRONE_MTF02_H

#include <stdint.h>

#define MSP2_SENSOR_RANGEFINDER 0x1F01
#define MSP2_SENSOR_OPTIC_FLOW 0x1F02
#define MICOLINK_HEAD 0xEF
#define MICOLINK_MSG_ID_RANGE_SENSOR 0x51
#define MTF02_PROTO_UNKNOWN 0u
#define MTF02_PROTO_MSPV2 1u
#define MTF02_PROTO_MICOLINK 2u
/* Scale imported from FC; downward-facing MTF-02P requires FLIP alignment:
 * CW270_DEG_FLIP (enum 8: X'=-Y, Y'=-X) verified across 5 flight boots. */
#define MTF02_CONFIGURED_FLOW_SCALE 4.0f
#define MTF02_CONFIGURED_ALIGNMENT 8u /* INAV CW270_DEG_FLIP: X'=-Y, Y'=-X */
#define MTF02_DEFAULT_FLOW_SCALE MTF02_CONFIGURED_FLOW_SCALE
#define MTF02_DEFAULT_FLOW_DELAY_MS 26.5f
#define MTF02_MAX_PAYLOAD_SIZE 64
#define MTF02_MAX_AGE_MS 100

typedef struct {
    int32_t distance_mm;
    uint8_t range_quality;
    int32_t flow_x;
    int32_t flow_y;
    uint8_t flow_quality;
    uint64_t flow_delta_ms;
    uint64_t flow_delta_us;
    float flow_rate_x_rad_s, flow_rate_y_rad_s;
    uint64_t range_received_ms;
    uint64_t received_ms;
    uint64_t received_us;
    float flow_delay_ms;
    int has_flow_delay;
    int range_valid;
    int valid;
} Mtf02Sample;

typedef struct {
    int fd;
    uint8_t frame[MTF02_MAX_PAYLOAD_SIZE + 9];
    unsigned frame_length;
    unsigned expected_length;
    uint8_t protocol;
    uint32_t last_micolink_time_ms;
    uint64_t last_flow_received_ms, last_flow_received_us;
    uint64_t last_range_received_ms, last_byte_ms;
    float flow_scale;
    float flow_scale_x;
    float flow_scale_y;
    float flow_delay_ms;
    int has_flow_delay;
    Mtf02Sample sample;
    unsigned frames, checksum_errors, malformed_frames;
    unsigned ignored_frames, io_errors, rx_bytes, range_frames, flow_frames;
} Mtf02;

int mtf02_open(Mtf02 *sensor, const char *device);
void mtf02_close(Mtf02 *sensor);
int mtf02_feed(Mtf02 *sensor, uint8_t byte, uint64_t now_ms);
int mtf02_feed_us(Mtf02 *sensor, uint8_t byte, uint64_t now_us);
int mtf02_poll(Mtf02 *sensor, uint64_t now_ms);
int mtf02_poll_us(Mtf02 *sensor, uint64_t now_us);
int mtf02_read(const Mtf02 *sensor, uint64_t now_ms,
               uint64_t max_age_ms, Mtf02Sample *sample);

#endif
