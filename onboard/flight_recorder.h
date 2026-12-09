#ifndef FLIGHT_RECORDER_H
#define FLIGHT_RECORDER_H

#include <stddef.h>
#include <sys/types.h>

#define FLIGHT_RECORD_BYTES 1536
#define FLIGHT_LOG_BYTES (384 * 1024)
#define HOLD_TRACE_BYTES (1024 * 1024)
#define FLIGHT_LOG_MAX_BYTES (32 * 1024 * 1024)

typedef struct {
    int fd;
    pid_t pid;
    unsigned submitted, dropped;
} FlightRecorder;

/* Start before opening the camera/UART; the child must not inherit them. */
int flight_recorder_start(FlightRecorder *r, const char *path);
/* Separate bounded tmpfs trace; the persistent flight log keeps its own cap. */
int flight_recorder_start_bounded(FlightRecorder *r, const char *path, size_t limit);
/* Single nonblocking datagram: slow/full/failed storage drops diagnostics only. */
void flight_recorder_submit(FlightRecorder *r, const char *line);
void flight_recorder_check(FlightRecorder *r);
void flight_recorder_stop(FlightRecorder *r);

#endif
