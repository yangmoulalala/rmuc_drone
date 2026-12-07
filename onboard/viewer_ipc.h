#ifndef VIEWER_IPC_H
#define VIEWER_IPC_H
#include <stddef.h>
#include <stdint.h>
#include "vision.h"

#define VIEWER_HEADER_BYTES 4096
#define VIEWER_FRAME_BYTES (VISION_WIDTH * VISION_HEIGHT * 3 / 2)
typedef struct {
    volatile uint32_t sequence;
    uint32_t owner_pid, frame_number, header_bytes, frame_bytes;
    char header[VIEWER_HEADER_BYTES];
    unsigned char frame[VIEWER_FRAME_BYTES];
} ViewerShared;
typedef struct { int fd; ViewerShared *shared; } ViewerPublisher;

int viewer_publisher_open(ViewerPublisher *p, const char *path);
void viewer_publisher_close(ViewerPublisher *p);
int viewer_frame_header(char *header, size_t size, unsigned frame_number,
                        const VisionDetection *d, const char *debug_json);
/* RAM-only latest-frame overwrite; never waits for readers or the network. */
void viewer_publish(ViewerPublisher *p, const unsigned char *data,
                    unsigned frame_number, const VisionDetection *d, const char *debug_json);

#define FLOW_SHM_MAGIC 0x464C4F57U
#define FLOW_SHM_VERSION 1U
#define FLOW_SHM_RING_SIZE 256U

#define FLOW_FLAG_MTF_OPEN    (1U << 0)
#define FLOW_FLAG_MTF_VALID   (1U << 1)
#define FLOW_FLAG_RANGE_VALID (1U << 2)
#define FLOW_FLAG_ATT_VALID   (1U << 3)
#define FLOW_FLAG_IMU_VALID   (1U << 4)

typedef struct {
    volatile uint32_t seq;
    uint32_t flags;
    uint64_t t_us;
    uint64_t flow_rx_us;
    uint64_t flow_delta_us;
    uint64_t range_rx_ms;
    double gyro_sample_ms;
    int32_t flow_x;
    int32_t flow_y;
    int32_t distance_mm;
    uint8_t flow_quality;
    uint8_t range_quality;
    uint8_t reserved[2];
    float gyro_rad_s[3];
    float att_deg[3];
} FlowCalibSample;

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t owner_pid;
    volatile uint32_t write_seq;
    uint32_t configured_alignment;
    float configured_flow_scale;
    float configured_rotation_deg;
    float configured_delay_ms;
    FlowCalibSample ring[FLOW_SHM_RING_SIZE];
} FlowCalibShared;

typedef struct {
    int fd;
    FlowCalibShared *shared;
} FlowCalibPublisher;

int flow_calib_publisher_open(FlowCalibPublisher *p, const char *path,
                              uint32_t alignment, float flow_scale,
                              float rotation_deg, float delay_ms);
void flow_calib_publisher_close(FlowCalibPublisher *p);
void flow_calib_publish(FlowCalibPublisher *p, const FlowCalibSample *sample);
#endif
