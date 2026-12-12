#ifndef DRONE_CAMERA_WORKER_H
#define DRONE_CAMERA_WORKER_H
#include "vision.h"
#include <pthread.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    VisionDetection detection;
    uint64_t timestamp_us;
    int timestamp_monotonic;
    unsigned sequence, dropped, number;
    int skip_preview_nv12;
    float conversion_ms, detection_ms, processing_ms;
} CameraResult;

/* The producer exclusively owns capture, conversion and detection. It writes
 * one complete NV12 image/result; publication never holds a lock during IO or
 * image processing. A single latest slot bounds memory and queue latency. */
typedef int (*CameraProduce)(void *context, uint8_t *image, CameraResult *result);
typedef struct {
    pthread_t thread;
    pthread_mutex_t mutex;
    uint8_t *scratch, *latest;
    size_t bytes;
    CameraResult result;
    CameraProduce produce;
    void *context;
    int stop, started, error, error_errno;
} CameraWorker;

int camera_worker_start(CameraWorker *worker, size_t bytes, CameraProduce produce, void *context);
/* 1=new coherent image/result, 0=no new result (never wait for the producer),
 * -1=capture/processing failed. The caller retains its previous image on 0. */
int camera_worker_read(CameraWorker *worker, unsigned previous, uint8_t *image,
                       CameraResult *result);
void camera_worker_stop(CameraWorker *worker);

typedef struct {
    uint64_t next_us, last_us, ticks, missed, gap_us, max_gap_us, max_lateness_us;
} ControlClock;
/* Fixed phase, skip missed slots, never send catch-up bursts. */
int control_clock_wait(ControlClock *clock, float hz, const volatile sig_atomic_t *running);
#endif
