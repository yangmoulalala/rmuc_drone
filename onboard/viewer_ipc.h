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
#endif
