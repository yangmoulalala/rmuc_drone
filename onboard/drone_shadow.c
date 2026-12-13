#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "msp.h"
#include "fc_link.h"
#include "obs.h"
#include "policy_runtime.h"
#include "vision.h"
#include "control_guard.h"
#include "raw10.h"
#include "flight_control.h"
#include "flight_policy.h"
#include "flight_safety.h"
#include "camera_model.h"
#include "thrust_map.h"
#include "flight_recorder.h"
#include "viewer_ipc.h"
#include "mtf02.h"
#include "mtf_link.h"
#include "position_hold.h"
#include "autopilot_core.h"
#include "camera_worker.h"
#include "led_status.h"

#define BUFFER_COUNT 3
#define FRAME_BYTES (VISION_WIDTH * VISION_HEIGHT * 3 / 2)
#define MAX_LOG_BYTES (1024 * 1024)

typedef struct {
    void *data;
    size_t length;
} CaptureBuffer;

typedef struct {
    int fd;
    CaptureBuffer buffers[BUFFER_COUNT];
    int count;
    unsigned stride;
    unsigned sequence, dropped;
    int have_sequence;
    int raw10;
    uint64_t timestamp_us;
    int timestamp_monotonic;
} Capture;

typedef struct {
    const char *device;
    const char *uart;
    const char *mtf_device;
    float mtf_rotation_deg;
    float mtf_flow_scale;
    float mtf_flow_scale_x;
    float mtf_flow_scale_y;
    float mtf_flow_delay_ms;
    int has_mtf_flow_delay;
    unsigned mtf_alignment;
    const char *log_path;
    const char *flight_log_path;
    size_t flight_log_bytes;
    const char *viewer_shm_path;
    int viewer_every;
    const char *status_path;
    const char *input_path;
    const char *dump_invalid_path;
    int frames;
    int log_every;
    int stream_every;
    float target_width_m;
    float target_height_m;
    float lamp_length_m;
    int output_mode;
    int raw10;
    float policy_hz, rc_hz;
    unsigned intrinsics_mask;
    float fx,fy,cx,cy;
    const char *camera_model_path;
    int mission_mode;
    float hold_altitude_m;
    float mission_takeoff_alt_m;
    float mission_aim_alt_m;
    int has_mission_aim_alt;
    int mission_route_mode;
    int mission_profile;
    int has_mission_profile;
    float mission_speed_m_s;
    float strike_speed_m_s;
    float cruise_speed_m_s;
    MissionWaypoint custom_waypoints[AUTOPILOT_MAX_WAYPOINTS];
    unsigned custom_waypoint_count;
    float mission_search_yaw_deg_s;
    int has_mission_search_yaw;
    float mission_retreat_dist_m;
    float mission_retreat_speed_m_s;
    float mission_low_battery_v;
    float mission_impact_g;
    int mission_max_turtle;
    int has_mission_max_turtle;
    int mission_use_s55;
    int flight_test_level;
    int restrike_style;
    int target_color;
} Options;

enum { OUTPUT_SHADOW = 0, OUTPUT_NEUTRAL = 1, OUTPUT_POLICY = 2 };

static volatile sig_atomic_t running = 1;

static void on_signal(int sig)
{
    (void)sig;
    running = 0;
}

static uint64_t monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static uint64_t monotonic_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000;
}

/* One update at most per fresh frame; missed deadlines never cause a burst. */
static int rate_due(uint64_t now, double *next, float hz)
{
    double period = 1000000.0 / hz;
    if (hz >= 120.0f) return 1;
    if (*next && now + 250.0 < *next) return 0;
    if (!*next || now > *next + period) *next = now;
    *next += period;
    return 1;
}

static int xioctl(int fd, unsigned long request, void *arg)
{
    int rc;
    do rc = ioctl(fd, request, arg); while (rc < 0 && errno == EINTR);
    return rc;
}

static int capture_open(Capture *cap, const char *device, int raw10)
{
    struct v4l2_format fmt;
    struct v4l2_requestbuffers req;
    enum v4l2_buf_type type;
    int i;

    memset(cap, 0, sizeof(*cap));
    cap->raw10=raw10;
    cap->fd = open(device, O_RDWR | O_NONBLOCK);
    if (cap->fd < 0) return -1;

    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width = VISION_WIDTH;
    fmt.fmt.pix_mp.height = VISION_HEIGHT;
    fmt.fmt.pix_mp.pixelformat = raw10?V4L2_PIX_FMT_SRGGB10:V4L2_PIX_FMT_NV12;
    fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes = 1;
    if (xioctl(cap->fd, VIDIOC_S_FMT, &fmt) < 0) goto fail;
    if (fmt.fmt.pix_mp.width != VISION_WIDTH || fmt.fmt.pix_mp.height != VISION_HEIGHT ||
        fmt.fmt.pix_mp.pixelformat != (raw10?V4L2_PIX_FMT_SRGGB10:V4L2_PIX_FMT_NV12)) {
        errno = EINVAL;
        goto fail;
    }

    cap->stride=fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    if((raw10 && cap->stride<VISION_WIDTH*5/4) ||
       (!raw10 && cap->stride!=VISION_WIDTH)){errno=EINVAL;goto fail;}

    memset(&req, 0, sizeof(req));
    req.count = BUFFER_COUNT;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(cap->fd, VIDIOC_REQBUFS, &req) < 0 || req.count < BUFFER_COUNT) goto fail;
    cap->count = req.count < BUFFER_COUNT ? (int)req.count : BUFFER_COUNT;

    for (i = 0; i < cap->count; ++i) {
        struct v4l2_buffer buf;
        struct v4l2_plane plane;
        memset(&buf, 0, sizeof(buf));
        memset(&plane, 0, sizeof(plane));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        buf.length = 1;
        buf.m.planes = &plane;
        if (xioctl(cap->fd, VIDIOC_QUERYBUF, &buf) < 0) goto fail;
        cap->buffers[i].length = plane.length;
        cap->buffers[i].data = mmap(NULL, plane.length, PROT_READ | PROT_WRITE,
                                    MAP_SHARED, cap->fd, plane.m.mem_offset);
        if (cap->buffers[i].data == MAP_FAILED) goto fail;
        if (xioctl(cap->fd, VIDIOC_QBUF, &buf) < 0) goto fail;
    }
    type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(cap->fd, VIDIOC_STREAMON, &type) < 0) goto fail;
    return 0;

fail:
    for(i=0;i<cap->count;++i)
        if(cap->buffers[i].data && cap->buffers[i].data!=MAP_FAILED)
            munmap(cap->buffers[i].data,cap->buffers[i].length);
    if (cap->fd >= 0) close(cap->fd);
    cap->fd = -1;
    return -1;
}

static void capture_close(Capture *cap)
{
    int i;
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (cap->fd < 0) return;
    xioctl(cap->fd, VIDIOC_STREAMOFF, &type);
    for (i = 0; i < cap->count; ++i)
        if (cap->buffers[i].data && cap->buffers[i].data != MAP_FAILED)
            munmap(cap->buffers[i].data, cap->buffers[i].length);
    close(cap->fd);
    cap->fd = -1;
}

static int capture_frame(Capture *cap, uint8_t **data, size_t *bytes, unsigned *index)
{
    fd_set readfds;
    struct timeval timeout;
    struct v4l2_buffer buf;
    struct v4l2_plane plane;
    int rc;

    FD_ZERO(&readfds);
    FD_SET(cap->fd, &readfds);
    timeout.tv_sec = 1;
    timeout.tv_usec = 0;
    rc = select(cap->fd + 1, &readfds, NULL, NULL, &timeout);
    if (rc <= 0) return rc == 0 ? -2 : -1;

    memset(&buf, 0, sizeof(buf));
    memset(&plane, 0, sizeof(plane));
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.length = 1;
    buf.m.planes = &plane;
    if (xioctl(cap->fd, VIDIOC_DQBUF, &buf) < 0) return -1;
    /* Processing can be slower than capture. Discard queued older images
     * before conversion, rather than walking a permanently stale DMA queue.
     * This loop is bounded even while the sensor keeps producing frames. */
    for(int pending=1;pending<BUFFER_COUNT;++pending) {
        struct v4l2_buffer newer={0};struct v4l2_plane newer_plane={0};
        newer.type=buf.type;newer.memory=buf.memory;newer.length=1;newer.m.planes=&newer_plane;
        if(xioctl(cap->fd,VIDIOC_DQBUF,&newer)<0) {
            if(errno==EAGAIN)break;
            return -1;
        }
        if(xioctl(cap->fd,VIDIOC_QBUF,&buf)<0)return -1;
        buf=newer;plane=newer_plane;buf.m.planes=&plane;
    }
    if (buf.index >= (unsigned)cap->count) return -1;
    if(plane.bytesused>cap->buffers[buf.index].length ||
       (buf.flags&V4L2_BUF_FLAG_ERROR)) {errno=EIO;return -1;}
    if(cap->have_sequence)cap->dropped+=buf.sequence-cap->sequence-1;
    cap->sequence=buf.sequence;cap->have_sequence=1;
    cap->timestamp_monotonic=(buf.flags&V4L2_BUF_FLAG_TIMESTAMP_MASK)==V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
    cap->timestamp_us=(uint64_t)buf.timestamp.tv_sec*1000000ULL+buf.timestamp.tv_usec;
    *data = (uint8_t *)cap->buffers[buf.index].data;
    *bytes = plane.bytesused;
    *index = buf.index;
    return 0;
}

static int capture_release(Capture *cap, unsigned index)
{
    struct v4l2_buffer buf;
    struct v4l2_plane plane;
    memset(&buf, 0, sizeof(buf));
    memset(&plane, 0, sizeof(plane));
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = index;
    buf.length = 1;
    buf.m.planes = &plane;
    return xioctl(cap->fd, VIDIOC_QBUF, &buf);
}

typedef struct {
    Capture *capture;
    const VisionConfig *config;
    unsigned preview_div;
    unsigned frame_counter;
} CameraContext;

static int produce_camera(void *context,uint8_t *image,CameraResult *result)
{
    CameraContext *ctx=context;
    Capture *cap=ctx->capture;
    uint8_t *data;size_t bytes;unsigned index;
    int rc=capture_frame(cap,&data,&bytes,&index);
    if(rc)return rc;
    uint64_t start=monotonic_us();
    if(bytes<(cap->raw10?(size_t)cap->stride*VISION_HEIGHT:FRAME_BYTES)) {
        capture_release(cap,index);errno=EIO;return -1;
    }
    uint64_t converted=start;
    if(cap->raw10) {
        /* Hot path: single-pass NEON RAW10 detection; on preview frames write NV12
         * directly into image in the SAME pass (zero duplicate raw10_to_nv12!). */
        uint8_t *preview_nv12 = (ctx->preview_div>0 && (ctx->frame_counter % ctx->preview_div)==0)
                                    ? image : NULL;
        rc=vision_detect_raw10_into(data,bytes,cap->stride,VISION_WIDTH,VISION_HEIGHT,
                                    ctx->config,preview_nv12,&result->detection);
        result->skip_preview_nv12 = (preview_nv12 == NULL || rc != 0);
        converted=monotonic_us();
        ++ctx->frame_counter;
        int released=capture_release(cap,index);
        if(rc<0 || released<0)return -1;
    } else {
        memcpy(image,data,FRAME_BYTES);
        int released=capture_release(cap,index);
        if(released<0)return -1;
        converted=monotonic_us();
        if(vision_detect_nv12(image,VISION_WIDTH,VISION_HEIGHT,ctx->config,&result->detection)<0)return -1;
        result->skip_preview_nv12 = 0;
    }
    uint64_t end=monotonic_us();
    result->timestamp_us=cap->timestamp_us;result->timestamp_monotonic=cap->timestamp_monotonic;
    result->sequence=cap->sequence;result->dropped=cap->dropped;
    result->conversion_ms=(converted-start)*.001f;
    result->detection_ms=(end-converted)*.001f;result->processing_ms=(end-start)*.001f;
    return 0;
}

/* A stalled image producer must not withdraw an otherwise controllable hold.
 * Once faulted, images remain excluded until a disarmed/manual restart. */
static int camera_progress(int *fault,int rc,uint64_t now_us,uint64_t *last_us)
{
    if(rc==1)*last_us=now_us;
    if(rc<0 || now_us<*last_us || now_us-*last_us>1000000)*fault=1;
    return rc==1 && !*fault;
}

static FILE *open_log(const char *path)
{
    if (!path || !*path) return stdout;
    return fopen(path, "a");
}

static FILE *rotate_log(FILE *log, const char *path)
{
    long size;
    char backup[256];
    if (!path || !*path || log == stdout) return log;
    size = ftell(log);
    if (size < 0 || size < MAX_LOG_BYTES) return log;
    fclose(log);
    snprintf(backup, sizeof(backup), "%s.1", path);
    unlink(backup);
    rename(path, backup);
    return fopen(path, "w");
}

static FILE *write_status(const char *path, uint64_t uptime_ms, unsigned frame,
                         float fps, const VisionDetection *d, const MspClient *msp,
                         const char *output_name, int output_enabled)
{
    FILE *f;
    if (!path || !*path) return NULL;
    f = fopen(path, "w");
    if (!f) return NULL;
    fprintf(f, "mode=%s\noutput_enabled=%d\npid=%ld\nuptime_ms=%llu\nframe=%u\nfps=%.2f\n"
               "target_valid=%d\ntarget_x=%.2f\ntarget_y=%.2f\n"
               "lamp_pair=%d\nlamp_length_px=%.3f\n"
               "msp_replies=%u\nmsp_errors=%u\nattitude_valid=%d\n"
               "msp_api=%d.%d\nfc_variant=%s\nfc_version=%d.%d.%d\nboard=%s\n"
               "rc=%u,%u,%u,%u,%u,%u,%u,%u\n",
            output_name, output_enabled, (long)getpid(),
            (unsigned long long)uptime_ms, frame, fps,
            d->valid, d->cx, d->cy, d->lamp_pair, d->lamp_length_px,
            msp->replies, msp->errors, msp->attitude_valid,
            msp->api_major, msp->api_minor, msp->fc_variant,
            msp->fc_major, msp->fc_minor, msp->fc_patch, msp->board,
            msp->rc[0], msp->rc[1], msp->rc[2], msp->rc[3],
            msp->rc[4], msp->rc[5], msp->rc[6], msp->rc[7]);
    return f;
}

static void defaults(Options *opt)
{
    opt->device = "/dev/video12";
    opt->uart = "/dev/ttyS4";
    opt->mtf_device = "/dev/ttyS3";
    opt->mtf_rotation_deg = 0.0f;
    opt->mtf_flow_scale = MTF02_CONFIGURED_FLOW_SCALE;
    opt->mtf_flow_delay_ms = POSITION_HOLD_FLOW_DELAY_MS;
    opt->mtf_alignment = MTF02_CONFIGURED_ALIGNMENT;
    opt->log_path = "/tmp/drone-shadow.log";
    opt->flight_log_path = NULL;
    opt->flight_log_bytes = FLIGHT_LOG_BYTES;
    opt->viewer_shm_path = NULL;
    opt->viewer_every = 4;
    opt->status_path = "/tmp/drone-shadow.status";
    opt->input_path = NULL;
    opt->dump_invalid_path = NULL;
    opt->frames = 0;
    opt->log_every = 3;
    opt->stream_every = 0;
    opt->target_width_m = CAMERA_TARGET_WIDTH_M;
    opt->target_height_m = CAMERA_TARGET_HEIGHT_M;
    opt->lamp_length_m = CAMERA_LAMP_LENGTH_M;
    opt->output_mode = OUTPUT_SHADOW;
    opt->raw10=0;opt->intrinsics_mask=0;
    opt->camera_model_path=NULL;
    opt->policy_hz=70;opt->rc_hz=70;
    /* Derived from 640x480 bench calibration for 800x424 (2x H-skip X_OFF=178,
     * 3x V-skip Y_START=10) as defaults until bench-calibrated. */
    opt->fx=819.718415f;
    opt->fy=548.974081f;
    opt->cx=369.090489f;opt->cy=210.340000f;
}

static int parse_camera_number(const char *text,float *value)
{
    char *end;errno=0;*value=strtof(text,&end);
    return text==end || *end || errno || !isfinite(*value)?-1:0;
}

static int parse_options(int argc, char **argv, Options *opt)
{
    int i;
    defaults(opt);
    for (i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--device") && i + 1 < argc) opt->device = argv[++i];
        else if (!strcmp(argv[i], "--pixel-format") && i+1<argc) {
            const char *format=argv[++i];
            if(!strcmp(format,"raw10"))opt->raw10=1;
            else if(!strcmp(format,"nv12"))opt->raw10=0;
            else return -1;
        }
        else if (!strcmp(argv[i], "--policy-hz") && i+1<argc) {
            if(parse_camera_number(argv[++i],&opt->policy_hz) || opt->policy_hz<30 || opt->policy_hz>120)return -1;
        }
        else if (!strcmp(argv[i], "--rc-hz") && i+1<argc) {
            if(parse_camera_number(argv[++i],&opt->rc_hz) || opt->rc_hz<1 || opt->rc_hz>120)return -1;
        }
        else if (!strcmp(argv[i], "--fx") && i+1<argc) {if(parse_camera_number(argv[++i],&opt->fx))return -1;opt->intrinsics_mask|=1;}
        else if (!strcmp(argv[i], "--fy") && i+1<argc) {if(parse_camera_number(argv[++i],&opt->fy))return -1;opt->intrinsics_mask|=2;}
        else if (!strcmp(argv[i], "--cx") && i+1<argc) {if(parse_camera_number(argv[++i],&opt->cx))return -1;opt->intrinsics_mask|=4;}
        else if (!strcmp(argv[i], "--cy") && i+1<argc) {if(parse_camera_number(argv[++i],&opt->cy))return -1;opt->intrinsics_mask|=8;}
        else if (!strcmp(argv[i], "--camera-model") && i+1<argc) opt->camera_model_path=argv[++i];
        else if (!strcmp(argv[i], "--uart") && i + 1 < argc) opt->uart = argv[++i];
        else if (!strcmp(argv[i], "--mtf-device") && i + 1 < argc) opt->mtf_device = argv[++i];
        else if (!strcmp(argv[i], "--mtf-flow-scale") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mtf_flow_scale) ||
                opt->mtf_flow_scale <= 0.01f || opt->mtf_flow_scale > 10000.0f) return -1;
        }
        else if (!strcmp(argv[i], "--mtf-flow-scale-x") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mtf_flow_scale_x) ||
                opt->mtf_flow_scale_x <= 0.01f || opt->mtf_flow_scale_x > 10000.0f) return -1;
        }
        else if (!strcmp(argv[i], "--mtf-flow-scale-y") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mtf_flow_scale_y) ||
                opt->mtf_flow_scale_y <= 0.01f || opt->mtf_flow_scale_y > 10000.0f) return -1;
        }
        else if (!strcmp(argv[i], "--mtf-alignment") && i + 1 < argc) {
            char *end;unsigned long value=strtoul(argv[++i],&end,10);
            if (*argv[i]=='-' || *end || value>8) return -1;
            opt->mtf_alignment=(unsigned)value;
        }
        else if (!strcmp(argv[i], "--mtf-rotation-deg") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mtf_rotation_deg) ||
                fabsf(opt->mtf_rotation_deg) > 360.0f) return -1;
        }
        else if (!strcmp(argv[i], "--mtf-flow-delay-ms") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mtf_flow_delay_ms) ||
                opt->mtf_flow_delay_ms < 0.0f || opt->mtf_flow_delay_ms > 120.0f) return -1;
            opt->has_mtf_flow_delay = 1;
        }
        else if (!strcmp(argv[i], "--log") && i + 1 < argc) opt->log_path = argv[++i];
        else if (!strcmp(argv[i], "--flight-log") && i + 1 < argc) opt->flight_log_path = argv[++i];
        else if (!strcmp(argv[i], "--flight-log-bytes") && i + 1 < argc) {
            unsigned long v = strtoul(argv[++i], NULL, 10);
            if (v < FLIGHT_RECORD_BYTES || v > FLIGHT_LOG_MAX_BYTES) return -1;
            opt->flight_log_bytes = (size_t)v;
        }
        else if (!strcmp(argv[i], "--viewer-shm") && i + 1 < argc) opt->viewer_shm_path = argv[++i];
        else if (!strcmp(argv[i], "--viewer-every") && i + 1 < argc) opt->viewer_every = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--status") && i + 1 < argc) opt->status_path = argv[++i];
        else if (!strcmp(argv[i], "--input") && i + 1 < argc) opt->input_path = argv[++i];
        else if (!strcmp(argv[i], "--dump-invalid") && i + 1 < argc) opt->dump_invalid_path = argv[++i];
        else if (!strcmp(argv[i], "--frames") && i + 1 < argc) opt->frames = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--log-every") && i + 1 < argc) opt->log_every = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--stream-every") && i + 1 < argc) opt->stream_every = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--target-width") && i + 1 < argc) opt->target_width_m = strtof(argv[++i], NULL);
        else if (!strcmp(argv[i], "--target-height") && i + 1 < argc) opt->target_height_m = strtof(argv[++i], NULL);
        else if (!strcmp(argv[i], "--lamp-length") && i + 1 < argc) opt->lamp_length_m = strtof(argv[++i], NULL);
        else if (!strcmp(argv[i], "--mission")) opt->mission_mode = 1;
        else if (!strcmp(argv[i], "--hold-altitude") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->hold_altitude_m) ||
                opt->hold_altitude_m < 0.0f ||
                (opt->hold_altitude_m > 0.0f && opt->hold_altitude_m < 0.25f) ||
                opt->hold_altitude_m > 3.0f) return -1;
        }
        else if (!strcmp(argv[i], "--mission-takeoff-alt") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mission_takeoff_alt_m) ||
                opt->mission_takeoff_alt_m < 0.25f || opt->mission_takeoff_alt_m > 3.0f) return -1;
        }
        else if (!strcmp(argv[i], "--mission-aim-alt") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mission_aim_alt_m) ||
                opt->mission_aim_alt_m < 0.0f ||
                (opt->mission_aim_alt_m > 0.0f && opt->mission_aim_alt_m < 0.30f) ||
                opt->mission_aim_alt_m > 3.0f) return -1;
            opt->has_mission_aim_alt = 1;
        }
        else if (!strcmp(argv[i], "--mission-route") && i + 1 < argc) {
            const char *rm = argv[++i];
            if (!strcmp(rm, "auto") || !strcmp(rm, "0")) opt->mission_route_mode = 0;
            else if (!strcmp(rm, "corridor") || !strcmp(rm, "1")) opt->mission_route_mode = 1;
            else if (!strcmp(rm, "floor") || !strcmp(rm, "2")) opt->mission_route_mode = 2;
            else { fprintf(stderr, "invalid mission route: %s\n", rm); return -1; }
        }
        else if (!strcmp(argv[i], "--mission-profile") && i + 1 < argc) {
            const char *pr = argv[++i];
            if (!strcmp(pr, "local_floor") || !strcmp(pr, "floor") || !strcmp(pr, "0"))
                opt->mission_profile = AP_PROFILE_LOCAL_FLOOR;
            else if (!strcmp(pr, "same_side_pad1") || !strcmp(pr, "pad1") || !strcmp(pr, "1"))
                opt->mission_profile = AP_PROFILE_SAME_SIDE_PAD1;
            else if (!strcmp(pr, "cross_arena_pad2") || !strcmp(pr, "pad2") || !strcmp(pr, "2"))
                opt->mission_profile = AP_PROFILE_CROSS_ARENA_PAD2;
            else if (!strcmp(pr, "cross_arena_20m") || !strcmp(pr, "20m") || !strcmp(pr, "3"))
                opt->mission_profile = AP_PROFILE_CROSS_ARENA_20M;
            else { fprintf(stderr, "invalid mission profile: %s\n", pr); return -1; }
            opt->has_mission_profile = 1;
        }
        else if (!strcmp(argv[i], "--strike-speed") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->strike_speed_m_s) ||
                opt->strike_speed_m_s < 1.0f || opt->strike_speed_m_s > 3.2f) return -1;
        }
        else if (!strcmp(argv[i], "--cruise-speed") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->cruise_speed_m_s) ||
                opt->cruise_speed_m_s < 1.2f || opt->cruise_speed_m_s > 3.5f) return -1;
        }
        else if (!strcmp(argv[i], "--flight-test-level") && i + 1 < argc) {
            const char *lvl = argv[++i];
            if (!strcmp(lvl, "full") || !strcmp(lvl, "0") || !strcmp(lvl, "4") || !strcmp(lvl, "5"))
                opt->flight_test_level = AP_TEST_FULL;
            else if (!strcmp(lvl, "level1_hover") || !strcmp(lvl, "level1") || !strcmp(lvl, "1"))
                opt->flight_test_level = AP_TEST_LEVEL1_HOVER;
            else if (!strcmp(lvl, "level2_standoff") || !strcmp(lvl, "level2") || !strcmp(lvl, "2"))
                opt->flight_test_level = AP_TEST_LEVEL2_STANDOFF;
            else if (!strcmp(lvl, "level3_single") || !strcmp(lvl, "level3") || !strcmp(lvl, "3"))
                opt->flight_test_level = AP_TEST_LEVEL3_SINGLE;
            else { fprintf(stderr, "invalid flight test level: %s\n", lvl); return -1; }
        }
        else if (!strcmp(argv[i], "--restrike-style") && i + 1 < argc) {
            const char *rs = argv[++i];
            if (!strcmp(rs, "pendulum") || !strcmp(rs, "1"))
                opt->restrike_style = AP_RESTRIKE_PENDULUM;
            else if (!strcmp(rs, "conservative") || !strcmp(rs, "standoff") || !strcmp(rs, "0"))
                opt->restrike_style = AP_RESTRIKE_CONSERVATIVE;
            else { fprintf(stderr, "invalid restrike style: %s\n", rs); return -1; }
        }
        else if (!strcmp(argv[i], "--waypoints") && i + 1 < argc) {
            const char *p = argv[++i];
            opt->custom_waypoint_count = 0;
            while (*p && opt->custom_waypoint_count < AUTOPILOT_MAX_WAYPOINTS) {
                float wx = 0.0f, wy = 0.0f, wz = 1.06f, wtol = 0.75f;
                int n = sscanf(p, "%f,%f,%f,%f", &wx, &wy, &wz, &wtol);
                if (n >= 3 && isfinite(wx) && isfinite(wy) && isfinite(wz) && isfinite(wtol)) {
                    if (n < 4 || wtol < 0.25f) wtol = 0.75f;
                    opt->custom_waypoints[opt->custom_waypoint_count++] =
                        (MissionWaypoint){wx, wy, wz, wtol};
                }
                const char *semi = strchr(p, ';');
                if (!semi) break;
                p = semi + 1;
            }
        }
        else if (!strcmp(argv[i], "--mission-speed") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mission_speed_m_s) ||
                opt->mission_speed_m_s < 0.8f || opt->mission_speed_m_s > 3.5f) return -1;
        }
        else if (!strcmp(argv[i], "--mission-search-yaw") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mission_search_yaw_deg_s) ||
                opt->mission_search_yaw_deg_s < 0.0f || opt->mission_search_yaw_deg_s > 160.0f) return -1;
            opt->has_mission_search_yaw = 1;
        }
        else if (!strcmp(argv[i], "--mission-retreat-dist") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mission_retreat_dist_m) ||
                opt->mission_retreat_dist_m < 0.5f || opt->mission_retreat_dist_m > 3.5f) return -1;
        }
        else if (!strcmp(argv[i], "--mission-retreat-speed") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mission_retreat_speed_m_s) ||
                opt->mission_retreat_speed_m_s < 0.3f || opt->mission_retreat_speed_m_s > 2.2f) return -1;
        }
        else if (!strcmp(argv[i], "--mission-low-battery") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mission_low_battery_v) ||
                opt->mission_low_battery_v < 2.4f || opt->mission_low_battery_v > 4.2f) return -1;
        }
        else if (!strcmp(argv[i], "--mission-impact-g") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->mission_impact_g) ||
                opt->mission_impact_g < 0.8f || opt->mission_impact_g > 8.0f) return -1;
        }
        else if (!strcmp(argv[i], "--mission-max-turtle") && i + 1 < argc) {
            char *end; unsigned long val = strtoul(argv[++i], &end, 10);
            if (*argv[i] == '-' || *end || val > 6) return -1;
            opt->mission_max_turtle = (int)val;
            opt->has_mission_max_turtle = 1;
        }
        else if (!strcmp(argv[i], "--mission-use-s55")) opt->mission_use_s55 = 1;
        else if (!strcmp(argv[i], "--target-color") && i + 1 < argc) {
            const char *col = argv[++i];
            if (!strcmp(col, "red") || !strcmp(col, "RED") || !strcmp(col, "0"))
                opt->target_color = VISION_COLOR_RED;
            else if (!strcmp(col, "blue") || !strcmp(col, "BLUE") || !strcmp(col, "1"))
                opt->target_color = VISION_COLOR_BLUE;
            else { fprintf(stderr, "invalid target color: %s\n", col); return -1; }
        }
        else if (!strcmp(argv[i], "--output") && i + 1 < argc) {
            const char *mode = argv[++i];
            if (!strcmp(mode, "shadow")) opt->output_mode = OUTPUT_SHADOW;
            else if (!strcmp(mode, "neutral")) opt->output_mode = OUTPUT_NEUTRAL;
            else if (!strcmp(mode, "policy")) opt->output_mode = OUTPUT_POLICY;
            else { fprintf(stderr, "invalid output mode: %s\n", mode); return -1; }
        }
        else {
            fprintf(stderr, "unknown or incomplete option: %s\n", argv[i]);
            return -1;
        }
    }
    if (opt->log_every < 1) opt->log_every = 1;
    if (opt->stream_every < 0) opt->stream_every = 0;
    if (opt->viewer_every<1 || opt->viewer_every>1000) return -1;
    return 0;
}

static int stream_frame(const uint8_t *data, unsigned frame_number,
                        int stream_every, const VisionDetection *d)
{
    if (stream_every <= 0 || frame_number % (unsigned)stream_every != 0)
        return 0;
    if (fprintf(stdout,
                "FRAME %u %d %d %d %d %d %.3f %.3f %d %.4f %.4f %.3f %d",
                frame_number, d->valid, d->x0, d->y0, d->x1, d->y1,
                d->cx, d->cy, d->area, d->fill, d->yellow_ratio,
                d->contrast, FRAME_BYTES) < 0)
        return -1;
    if (fprintf(stdout, " %d %.3f %.3f %.3f %.3f %.3f %d %d %d %d %d %d %d %d",
                d->lamp_pair, d->lamp_length_px,
                d->lamp_centers[0],d->lamp_centers[1],d->lamp_centers[2],d->lamp_centers[3],
                d->lamp_boxes[0],d->lamp_boxes[1],d->lamp_boxes[2],d->lamp_boxes[3],
                d->lamp_boxes[4],d->lamp_boxes[5],d->lamp_boxes[6],d->lamp_boxes[7]) < 0)
        return -1;
    {
        int k;
        if (fprintf(stdout," GEOM2")<0)return -1;
        for(k=0;k<16;++k)
            if(fprintf(stdout," %.3f",d->lamp_quads[k])<0)return -1;
        for(k=0;k<8;++k)
            if(fprintf(stdout," %.3f",d->board_quad[k])<0)return -1;
        if(fputc('\n',stdout)==EOF)return -1;
    }
    if (fwrite(data, 1, FRAME_BYTES, stdout) != FRAME_BYTES)
        return -1;
    return fflush(stdout) == 0 ? 0 : -1;
}

static int read_input(const char *path, uint8_t *frame)
{
    FILE *f = fopen(path, "rb");
    size_t n;
    if (!f) return -1;
    n = fread(frame, 1, FRAME_BYTES, f);
    fclose(f);
    return n == FRAME_BYTES ? 0 : -1;
}

static int valid_primary_map(const MspClient *msp)
{
    unsigned seen = 0;
    int i;
    if (msp->rc_map_count < 4) return 0;
    for (i = 0; i < 4; ++i) {
        unsigned raw = msp->rc_map[i];
        if (raw >= 4 || (seen & (1U << raw))) return 0;
        seen |= 1U << raw;
    }
    return seen == 0x0fU;
}

static void map_primary_channels(const MspClient *msp,
                                 const uint16_t semantic[4],
                                 uint16_t raw[8])
{
    int i;
    for (i = 0; i < 4; ++i)
        raw[msp->rc_map[i]] = semantic[i];
}

/* Visual navigation has its own fresh/stable observation guards. Poor ground
 * flow must not strand a healthy target behind the earlier visual-loss latch. */
static void hold_rearm_visual_target(const PositionHold *hold, TargetGuard *guard,
                                     uint64_t now, int eligible, int target_stable,
                                     unsigned stable_ms)
{
    if (!eligible || !hold->active || hold->range_fault || hold->landing_active || !target_stable)
        return;
    target_guard_rearm(guard);
    target_guard_observe(guard,now,1,stable_ms);
}

int main(int argc, char **argv)
{
    Options opt;
    Capture capture;
    MspClient msp;
    FcLink link;
    FcLinkStats link_stats={0};
    Mtf02 mtf={.fd=-1};
    MtfLink mtf_link={0};
    Mtf02Sample mtf_sample={0};
    int have_link=0;
    int camera_fault_latched=0;
    VisionConfig vision_cfg;
    VisionDetection detection={0};
    CameraWorker camera_worker={0};
    CameraResult camera_result={0};
    CameraContext camera_context={.capture=&capture,.config=&vision_cfg};
    ControlClock control_clock={0};
    FlightPolicy flight_policy;
    FlightAlignment alignment={0};
    FlightSafety safety={0};
    PositionHold position_hold={0};
    AutopilotCore ap_core={0};
    AutopilotOutput ap_out={0};
    LedStatus led_status={0};
    int mission_command=0;
    HoldPrefilter hold_prefilter={0};
    HoldSwitch hold_switch={0};
    ControlHandoff handoff={0};
    int rc_output_active=0;
    int hold_sensor_ready=0;
    int position_hold_failed=0;
    int position_hold_command=0;
    int have_mtf=0;
    float aligned_uv[2]={0,0},aligned_gravity[3]={0,0,-1},safe_action[4]={-1,0,0,0};
    int alignment_valid=0;
    float last_vision_range_m=30.0f;
    float last_valid_uv[2]={0,0};
    int s55_retreat_active=0;
    uint64_t s55_retreat_start_ms=0,s55_last_impact_ms=0,s55_last_hold_ms=0;
    float s55_retreat_traveled_m=0.0f,s55_retreat_yaw_deg=0.0f;
    float s55_attack_yaw_deg=0.0f,s55_retreat_height_m=0.96f;
    int s55_attack_yaw_valid=0;
    TargetGuard target_guard;
    int last_control_session=-1;
    CameraModel camera_model;
    int camera_model_loaded=0,camera_geometry_valid=0;
    FILE *log;
    uint64_t started, last_status_ms;
    double next_policy_us=0,next_rc_us=0;
    unsigned policy_count=0;
    int policy_valid=0;
    uint64_t last_rc_tx_us=0;
    float frame_processing_ms=0,frame_processing_max_ms=0;
    float raw_conversion_ms=0,vision_detection_ms=0,vision_detection_max_ms=0;
    float control_processing_ms=0;
    float proposal_applied[4]={-1,0,0,0};
    uint16_t proposal_rc[4]={1500,1500,1500,1000};
    int proposal_valid=0,proposal_thrust_support=0;
    float action[4]={-1,0,0,0},command[4]={0,0,0,0};
    float sent_action[4]={-1,0,0,0};
    int camera_calibrated;
    unsigned frame_number = 0;
    unsigned viewer_rx_count = 0;
    float fps = 0.0f;
    int have_capture = 0, have_msp = 0;
    int output_enabled = 0, output_recovered = 0;
    int rt_sched_active = 0, rt_sched_prio = 0;
    int dumped_invalid = 0;
    const char *block_reason="starting";
    const char *last_logged_state=NULL;
    const char *control_state="starting";
    FlightRecorder recorder, hold_trace;
    ViewerPublisher viewer;
    FlowCalibPublisher flow_pub;
    memset(&flow_pub, 0, sizeof(flow_pub));
    flow_pub.fd = -1;
    uint64_t last_flight_record_ms=0,last_hold_trace_ms=0;
    int previous_flight=-1,previous_valid=-1,previous_geometry=-1;
    const char *previous_flight_state=NULL;
    char boot_id[64]="unknown";
    unsigned rc_tx_count=0,rc_tx_errors=0;
    uint16_t last_sent_rc[8]={1500,1500,1000,1500,1000,1000,1000,1000};
    uint16_t baseline_aux[4] = {1000, 1000, 1000, 1000};
    const char *output_name;
    uint8_t input_frame[FRAME_BYTES],converted_frame[FRAME_BYTES];

    if (parse_options(argc, argv, &opt) != 0) return 2;
    {
        AutopilotConfig acfg;
        autopilot_config_default(&acfg);
        AutopilotMissionProfile prof = AP_PROFILE_LOCAL_FLOOR;
        if (opt.has_mission_profile) {
            prof = (AutopilotMissionProfile)opt.mission_profile;
        } else if (opt.mission_route_mode == 1) {
            prof = AP_PROFILE_CROSS_ARENA_PAD2;
        } else if (opt.mission_route_mode == 0) {
            prof = AP_PROFILE_CROSS_ARENA_PAD2;
        }
        autopilot_apply_profile_defaults(&acfg, prof);
        if (opt.mission_takeoff_alt_m > 0.0f)
            acfg.takeoff_altitude_m = opt.mission_takeoff_alt_m;
        if (opt.has_mission_aim_alt)
            acfg.aim_altitude_m = opt.mission_aim_alt_m;
        if (opt.strike_speed_m_s > 0.0f)
            acfg.strike_speed_m_s = opt.strike_speed_m_s;
        else if (opt.mission_speed_m_s > 0.0f)
            acfg.strike_speed_m_s = fminf(3.2f, fmaxf(1.0f, opt.mission_speed_m_s));
        if (opt.cruise_speed_m_s > 0.0f)
            acfg.cruise_speed_m_s = opt.cruise_speed_m_s;
        if (opt.mission_retreat_speed_m_s > 0.0f)
            acfg.retreat_speed_m_s = opt.mission_retreat_speed_m_s;
        if (opt.mission_low_battery_v > 0.0f)
            acfg.low_battery_volts = opt.mission_low_battery_v;
        if (opt.mission_impact_g > 0.0f)
            acfg.impact_fwd_decel_g = opt.mission_impact_g;
        if (opt.has_mission_max_turtle)
            acfg.max_turtle_attempts = (unsigned)opt.mission_max_turtle;
        acfg.flight_test_level = (AutopilotFlightTestLevel)opt.flight_test_level;
        acfg.restrike_style = (AutopilotRestrikeStyle)opt.restrike_style;
        acfg.hover_altitude_m = opt.hold_altitude_m;
        acfg.target_color = opt.target_color;
        if (opt.custom_waypoint_count > 0) {
            acfg.waypoint_count = opt.custom_waypoint_count;
            memcpy(acfg.waypoints, opt.custom_waypoints,
                   opt.custom_waypoint_count * sizeof(MissionWaypoint));
        }
        autopilot_core_reset(&ap_core, &acfg);
    }
    if (policy_observation_dim() != TEMPORAL_ENCODED_DIM) {
        fprintf(stderr,"policy input mismatch: model=%d, frontend=%d\n",
                policy_observation_dim(),TEMPORAL_ENCODED_DIM);
        return 2;
    }
    if((opt.intrinsics_mask && opt.intrinsics_mask!=15) || !isfinite(opt.fx) ||
       !isfinite(opt.fy) || !isfinite(opt.cx) || !isfinite(opt.cy) ||
       opt.fx<=0 || opt.fy<=0 || opt.cx<0 || opt.cx>=VISION_WIDTH ||
       opt.cy<0 || opt.cy>=VISION_HEIGHT || (opt.raw10 && opt.input_path)) {
        fprintf(stderr,"provide all four valid --fx/--fy/--cx/--cy values; --input is NV12 only\n");return 2;
    }
    if(fabsf(opt.target_width_m-CAMERA_TARGET_WIDTH_M)>1e-6f ||
       fabsf(opt.target_height_m-CAMERA_TARGET_HEIGHT_M)>1e-6f ||
       fabsf(opt.lamp_length_m-CAMERA_LAMP_LENGTH_M)>1e-6f) {
        fprintf(stderr,"target/lamp geometry differs from the trained hardware contract\n");return 2;
    }
    if(opt.camera_model_path) {
        if(opt.intrinsics_mask || camera_model_load(&camera_model,opt.camera_model_path,
                opt.raw10?"raw10":"nv12",VISION_WIDTH,VISION_HEIGHT)) {
            fprintf(stderr,"invalid camera model; do not mix --camera-model with --fx/--fy/--cx/--cy\n");return 2;
        }
        camera_model_loaded=1;
        target_eskf_set_camera(&ap_core.eskf, camera_model.fx, camera_model.fy,
                               opt.target_width_m, opt.lamp_length_m);
    } else {
        memset(&camera_model, 0, sizeof(camera_model));
        camera_model.width = VISION_WIDTH;
        camera_model.height = VISION_HEIGHT;
        camera_model.fx = opt.fx;
        camera_model.fy = opt.fy;
        camera_model.cx = opt.cx;
        camera_model.cy = opt.cy;
        target_eskf_set_camera(&ap_core.eskf, camera_model.fx, camera_model.fy,
                               opt.target_width_m, opt.lamp_length_m);
    }
    raw10_init();
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    if (!opt.input_path) led_status_init(&led_status);
    vision_default_config(&vision_cfg);
    vision_cfg.board_width_m = opt.target_width_m;
    vision_cfg.board_height_m = opt.target_height_m;
    vision_cfg.lamp_length_m = opt.lamp_length_m;
    vision_cfg.target_color = opt.target_color;
    /* Do not block output on missing calibration/approval files. */
    camera_calibrated = 1;
    flight_policy_reset(&flight_policy);
    target_guard_reset(&target_guard);
    memset(&msp, 0, sizeof(msp));
    msp.fd = -1;
    memset(&mtf, 0, sizeof(mtf));
    mtf.fd = -1;
    output_name = opt.output_mode == OUTPUT_POLICY ? "policy" :
                  (opt.output_mode == OUTPUT_NEUTRAL ? "neutral" : "shadow");

    /* Fork before opening hardware: the recorder owns only its socket/file. */
    if (flight_recorder_start_bounded(&recorder,opt.flight_log_path,opt.flight_log_bytes))
        perror("flight recorder start");
    if (flight_recorder_start_bounded(&hold_trace,
            opt.flight_log_path && !opt.input_path ? "/tmp/drone-hold.jsonl" : NULL,HOLD_TRACE_BYTES))
        perror("hold trace start");
    if (viewer_publisher_open(&viewer,opt.viewer_shm_path))
        perror("viewer publisher start");
    if (!opt.input_path) {
        if (flow_calib_publisher_open(&flow_pub, "/tmp/drone-flow.shm",
                                      opt.mtf_alignment, opt.mtf_flow_scale,
                                      opt.mtf_rotation_deg, opt.mtf_flow_delay_ms))
            perror("flow calib publisher start");
    }
    /* Always keep nice -10 (expected by deploy_onboard.py and fallback CFS),
     * and also upgrade the 70 Hz control loop to SCHED_FIFO prio=18 (below UART
     * workers at 21/22 and strictly above the SCHED_OTHER nice-0 camera thread). */
    if (opt.output_mode==OUTPUT_POLICY) {
        struct sched_param sp={.sched_priority=18};
        if (setpriority(PRIO_PROCESS,0,-10)) perror("policy scheduling priority");
        if (pthread_setschedparam(pthread_self(),SCHED_FIFO,&sp)==0) {
            rt_sched_active=1;rt_sched_prio=sp.sched_priority;
        }
    }
    {
        FILE *boot=fopen("/proc/sys/kernel/random/boot_id","r");
        if (boot) { if (!fgets(boot_id,sizeof(boot_id),boot)) strcpy(boot_id,"unknown"); fclose(boot); }
        boot_id[strcspn(boot_id,"\r\n")]=0;
    }
    log = open_log(opt.log_path);
    if (!log) { perror(opt.log_path); return 1; }
    setvbuf(log, NULL, _IOLBF, 0);
    if (opt.stream_every > 0)
        setvbuf(stdout, NULL, _IONBF, 0);

    if (opt.input_path) {
        if (read_input(opt.input_path, input_frame) != 0) {
            fprintf(stderr, "cannot read NV12 frame: %s\n", opt.input_path);
            return 1;
        }
    } else {
        if (capture_open(&capture, opt.device,opt.raw10) != 0) {
            perror(opt.device);
            return 1;
        }
        have_capture = 1;
        if (msp_open(&msp, opt.uart) == 0) {
            have_msp = 1;
            msp_request_identity(&msp);
            usleep(30000);
            msp_poll(&msp);
            msp_request_rx_map(&msp);
            msp_request_modes(&msp);
            msp_request_rc(&msp);
            {
                int attempt;
                for (attempt = 0;
                     attempt < 40 &&
                     (msp.rc_count < 8 || !valid_primary_map(&msp));
                     ++attempt) {
                    usleep(5000);
                    msp_poll(&msp);
                    if (attempt == 19) {
                        msp_request_rx_map(&msp);
                        msp_request_rc(&msp);
                    }
                }
            }
            msp_probe_bf_snapshot(&msp);
            if(fc_link_start(&link,&msp)==0) {
                have_link=1;
                for(int attempt=0;attempt<50 && (!msp.snapshot_count || (!msp_is_betaflight(&msp) && !msp.accel_count));++attempt) {
                    usleep(10000);fc_link_read(&link,&msp,&link_stats);
                }
            }
            if (opt.output_mode != OUTPUT_SHADOW && have_link && msp.snapshot_count &&
                msp.attitude_valid && msp.imu_valid && msp.rc_count >= 8 && valid_primary_map(&msp)) {
                int i;
                output_enabled = 1;
                for (i = 0; i < 4; ++i) baseline_aux[i] = msp.rc[4 + i];
            }
            if(msp_is_betaflight(&msp) && !msp.bf_custom_snapshot)
                fprintf(log,"{\"event\":\"fc_snapshot_unavailable\",\"required_protocol\":2,\"output_enabled\":0}\n");
        }
    }

    if (!opt.input_path && mtf_link_start(&mtf_link,opt.mtf_device,opt.mtf_flow_scale)==0) {
        if (opt.mtf_flow_scale_x > 0.01f || opt.mtf_flow_scale_y > 0.01f)
            mtf_link_set_flow_scales(&mtf_link, opt.mtf_flow_scale_x, opt.mtf_flow_scale_y);
        if (opt.has_mtf_flow_delay)
            mtf_link_set_flow_delay(&mtf_link, opt.mtf_flow_delay_ms);
        mtf_link_read(&mtf_link,&mtf);
        have_mtf=1;
    }

    started = last_status_ms = monotonic_ms();
    fprintf(log, "{\"event\":\"start\",\"mode\":\"%s\",\"pid\":%ld,"
                 "\"camera\":\"%s\",\"uart\":\"%s\",\"msp_open\":%d,"
                 "\"mtf_device\":\"%s\",\"mtf_open\":%d,\"mtf_flow_scale\":%.4f,\"mtf_alignment\":%u,\"mtf_rotation_deg\":%.1f,\"mtf_flow_delay_ms\":%.1f,"
                 "\"msp_api\":\"%d.%d\",\"fc_variant\":\"%s\","
                 "\"fc_version\":\"%d.%d.%d\",\"board\":\"%s\","
                 "\"target_width_m\":%.4f,\"target_height_m\":%.4f,"
                 "\"rx_map\":[%u,%u,%u,%u],\"output_enabled\":%d,\"output_initialization_version\":2,"
                 "\"position_hold_version\":14}\n",
            output_name, (long)getpid(), opt.device, opt.uart, have_msp,
            opt.mtf_device, have_mtf, opt.mtf_flow_scale, opt.mtf_alignment, opt.mtf_rotation_deg, opt.mtf_flow_delay_ms,
            msp.api_major, msp.api_minor, msp.fc_variant,
            msp.fc_major, msp.fc_minor, msp.fc_patch, msp.board,
            opt.target_width_m, opt.target_height_m,
            msp.rc_map[0], msp.rc_map[1], msp.rc_map[2], msp.rc_map[3],
            output_enabled);
    /* Keep the viewer available through FC warmup. A failed startup probe may
     * establish output permission later, only in a verified disarmed/manual
     * state; never turn delayed telemetry into mid-flight takeover. */

    uint64_t last_camera_result_us=monotonic_us();
    camera_context.preview_div = (opt.viewer_shm_path || opt.stream_every > 0 || opt.dump_invalid_path)
                                     ? (opt.viewer_every > 0 ? (unsigned)opt.viewer_every : 7u)
                                     : 0u;
    if(have_capture && camera_worker_start(&camera_worker,FRAME_BYTES,produce_camera,&camera_context)) {
        fprintf(log,"{\"event\":\"camera_worker_start_failed\"}\n");running=0;
    }
    memset(converted_frame,0,sizeof(converted_frame));
    while (running) {
        uint8_t *data;
        uint64_t now;
        float uv[2] = {0.0f, 0.0f};
        float sensor_uv[2] = {0.0f, 0.0f};
        float gravity[3] = {0.0f, 0.0f, -1.0f};
        float rates[3] = {0.0f, 0.0f, 0.0f};
        uint64_t frame_started_us=0;
        int policy_due;
        uint16_t rc_sent[8];
        float z_est = 30.0f;
        float target_scale = sqrtf(opt.target_width_m * opt.target_height_m);
        int rc;
        int new_frame=1;
        int copied_pixels=1;

        if (opt.input_path) {
            data = input_frame;
            frame_started_us=monotonic_us();
            uint64_t vision_started_us=monotonic_us();
            vision_detect_nv12(data,VISION_WIDTH,VISION_HEIGHT,&vision_cfg,&detection);
            vision_detection_ms=(monotonic_us()-vision_started_us)*.001f;
        } else {
            if(!control_clock_wait(&control_clock,fmaxf(opt.rc_hz,opt.policy_hz),&running))break;
            frame_started_us=monotonic_us();
            data=converted_frame;
            /* Always pass data buffer when preview/stream/dump is enabled; camera_worker_read
             * only copies the 508 KB NV12 frame on frames where produce_camera actually converted it! */
            copied_pixels=(viewer.shared != NULL) ||
                          opt.stream_every>0 || (opt.dump_invalid_path && !dumped_invalid);
            rc=camera_worker_read(&camera_worker,camera_result.number,
                                  copied_pixels?data:NULL,&camera_result);
            copied_pixels = copied_pixels && !camera_result.skip_preview_nv12;
            int was_faulted=camera_fault_latched;
            new_frame=camera_progress(&camera_fault_latched,rc,monotonic_us(),&last_camera_result_us);
            if(camera_fault_latched && !was_faulted)
                fprintf(log,"{\"event\":\"camera_fault\",\"code\":%d,\"errno\":%d}\n",rc,errno);
            if(camera_fault_latched) {memset(&detection,0,sizeof(detection));policy_valid=0;}
            if(new_frame) {
                detection=camera_result.detection;
                raw_conversion_ms=camera_result.conversion_ms;
                vision_detection_ms=camera_result.detection_ms;
            }
        }
        if(vision_detection_ms>vision_detection_max_ms)vision_detection_max_ms=vision_detection_ms;
        if (new_frame && !detection.valid && opt.dump_invalid_path && !dumped_invalid) {
            FILE *dump = fopen(opt.dump_invalid_path, "wb");
            if (dump) {
                dumped_invalid = fwrite(data, 1, FRAME_BYTES, dump) == FRAME_BYTES;
                fclose(dump);
            }
        }
        camera_geometry_valid=detection.valid;
        if(camera_model_loaded && detection.valid) {
            CameraMeasurement measured;
            camera_geometry_valid=camera_measure_target(&camera_model,&detection,opt.lamp_length_m,
                                                        opt.target_width_m,&measured)==0;
            if(camera_geometry_valid) {
                uv[0]=measured.uv[0];uv[1]=measured.uv[1];z_est=measured.range_m;
            }
        }
        else if(detection.valid && detection.lamp_pair==VISION_POINT_PAIR) {
            CameraModel model={.width=VISION_WIDTH,.height=VISION_HEIGHT,
                .fx=opt.fx,.fy=opt.fy,.cx=opt.cx,.cy=opt.cy};
            CameraMeasurement measured;
            camera_geometry_valid=(opt.raw10 || opt.intrinsics_mask==15) &&
                camera_measure_target(&model,&detection,opt.lamp_length_m,opt.target_width_m,&measured)==0;
            if(camera_geometry_valid) {
                uv[0]=measured.uv[0];uv[1]=measured.uv[1];z_est=measured.range_m;
            }
        }
        else if (detection.valid) {
            float apparent_area = (float)detection.area;
            uv[0] = 2.0f * detection.cx / (float)VISION_WIDTH - 1.0f;
            uv[1] = 1.0f - 2.0f * detection.cy / (float)VISION_HEIGHT;
            z_est = (1498.6873719f * (float)VISION_WIDTH / 2560.0f) *
                    target_scale / sqrtf(apparent_area);
            if(opt.raw10 || opt.intrinsics_mask) {
                uv[0]=(detection.cx-opt.cx)/(opt.fx*0.8540813798f);
                uv[1]=(opt.cy-detection.cy)/(opt.fy*0.4804207761f);
                z_est=sqrtf(opt.fx*opt.fy)*target_scale/sqrtf(apparent_area);
            }
            if (detection.lamp_pair==VISION_LAMP_PAIR) {
                z_est = (1498.6873719f * (float)VISION_WIDTH / 2560.0f) *
                        opt.lamp_length_m / detection.lamp_length_px;
                if(opt.raw10 || opt.intrinsics_mask) {
                    float dx=detection.lamp_quads[2]-detection.lamp_quads[0];
                    float dy=detection.lamp_quads[3]-detection.lamp_quads[1];
                    float px=sqrtf(dx*dx+dy*dy);
                    float focal=px>0?px/sqrtf(dx*dx/(opt.fx*opt.fx)+dy*dy/(opt.fy*opt.fy)):opt.fy;
                    z_est=focal*opt.lamp_length_m/detection.lamp_length_px;
                }
            }
        }
        if(detection.valid && detection.lamp_pair!=VISION_POINT_PAIR && !camera_model_loaded && opt.intrinsics_mask==15) {
            float rx=(detection.cx-opt.cx)/opt.fx,ry=(detection.cy-opt.cy)/opt.fy;
            z_est*=sqrtf(1.0f+rx*rx+ry*ry);
        }
        /* K/D and detector geometry remain in raw pixel coordinates. Apply the
         * configured sensor roll once; the current upright sensor uses 0 deg.
         * Viewer display rotation never enters policy observations. */
        sensor_uv[0]=uv[0]; sensor_uv[1]=uv[1];
        camera_sensor_to_policy_uv(sensor_uv,uv);
        if (new_frame && stream_frame(data, have_capture?camera_result.number:frame_number+1,
                                     opt.stream_every, &detection) != 0) {
            fprintf(log, "{\"event\":\"stream_error\"}\n");
            break;
        }
        if (have_link) {
            fc_link_read(&link,&msp,&link_stats);
            if (msp.attitude_valid) {
                flight_gravity(msp.roll_deg,msp.pitch_deg,gravity);
                memcpy(rates, msp.rates_rad_s, sizeof(rates));
            }
        }
        if(camera_fault_latched && (opt.output_mode==OUTPUT_SHADOW ||
           (msp.last_modes_ms && monotonic_ms()>=msp.last_modes_ms &&
            monotonic_ms()-msp.last_modes_ms<=750 &&
            !msp_mode_active(&msp,0) && !msp_mode_active(&msp,50))))break;
        if (!output_enabled && opt.output_mode!=OUTPUT_SHADOW && have_link &&
            msp.snapshot_count && msp.attitude_valid && msp.imu_valid &&
            valid_primary_map(&msp)) {
            output_enabled=1;output_recovered=1;
            if(msp.rc_count>=8)for(int i=0;i<4;++i)baseline_aux[i]=msp.rc[4+i];
            fprintf(log,"{\"event\":\"output_ready\",\"t_ms\":%llu,"
                        "\"reason\":\"fc_snapshot_ready\",\"output_enabled\":1}\n",
                    (unsigned long long)(monotonic_ms()-started));
        }
        if (have_mtf) {
            mtf_link_read(&mtf_link,&mtf);
            /* Timestamp after copying: the worker may publish while we wait
             * for its lock. A pre-copy clock can misclassify fresh data as future. */
            uint64_t sensor_now=monotonic_ms();
            if (mtf.fd<0 || mtf02_read(&mtf,sensor_now,MTF02_MAX_AGE_MS,&mtf_sample))
                mtf_sample.valid=0;
        }
        if (flow_pub.shared) {
            FlowCalibSample fs;
            memset(&fs, 0, sizeof(fs));
            fs.t_us = monotonic_us();
            if (have_mtf && mtf.fd >= 0) fs.flags |= FLOW_FLAG_MTF_OPEN;
            if (mtf_sample.valid) fs.flags |= FLOW_FLAG_MTF_VALID;
            if (mtf_sample.range_valid) fs.flags |= FLOW_FLAG_RANGE_VALID;
            if (msp.attitude_valid) fs.flags |= FLOW_FLAG_ATT_VALID;
            if (msp.imu_valid) fs.flags |= FLOW_FLAG_IMU_VALID;
            fs.flow_rx_us = mtf_sample.received_us;
            fs.flow_delta_us = mtf_sample.flow_delta_us;
            fs.range_rx_ms = mtf_sample.range_received_ms;
            fs.gyro_sample_ms = msp_gyro_sample_ms(&msp);
            fs.flow_x = mtf_sample.flow_x;
            fs.flow_y = mtf_sample.flow_y;
            fs.distance_mm = mtf_sample.distance_mm;
            fs.flow_quality = mtf_sample.flow_quality;
            fs.range_quality = mtf_sample.range_quality;
            memcpy(fs.gyro_rad_s, msp.rates_rad_s, sizeof(fs.gyro_rad_s));
            fs.att_deg[0] = msp.roll_deg;
            fs.att_deg[1] = msp.pitch_deg;
            fs.att_deg[2] = msp.yaw_deg;
            flow_calib_publish(&flow_pub, &fs);
        }

        {
            uint64_t clock_us=monotonic_us();
            uint64_t clock_ms=clock_us/1000ULL;
            double clock_ms_f=(double)clock_us*0.001;
            double image_ms_f=clock_ms_f;
            if (have_capture && camera_result.timestamp_monotonic) {
                image_ms_f=opt.raw10 ?
                    flight_camera_exposure_midpoint_ms(
                        camera_result.timestamp_us,
                        detection.valid ? detection.cy : 0.5f*(float)VISION_HEIGHT,
                        VISION_HEIGHT, CAMERA_RAW10_ROW_PERIOD_US,
                        CAMERA_RAW10_EXPOSURE_LINES, clock_ms_f) :
                    (double)camera_result.timestamp_us*0.001;
            }
            alignment_valid=have_msp && flight_align_ms(&alignment,&msp,clock_ms_f,image_ms_f,uv,aligned_gravity,aligned_uv)==0;
            if(!alignment_valid) {memcpy(aligned_gravity,gravity,sizeof(gravity));memcpy(aligned_uv,uv,sizeof(uv));}
            int visual_sample_valid=camera_geometry_valid && alignment_valid &&
                !(have_capture && camera_result.timestamp_monotonic &&
                  clock_us>camera_result.timestamp_us+120000);
            target_guard_observe_frame(&target_guard,clock_ms,new_frame,visual_sample_valid,opt.raw10?160:0);
        }
        /* Avoid 70 Hz dual-clock phase beating (38 Hz half-rate drop) when camera
         * worker already paces fresh frames at ~70 Hz, matching the RC scheduler. */
        policy_due=new_frame && ((camera_worker.started && opt.policy_hz>=opt.rc_hz) ||
                                 rate_due(monotonic_us(),&next_policy_us,opt.policy_hz));
        if(policy_due) {
            policy_valid=flight_policy_step(&flight_policy,&msp,monotonic_us()*1e-6,
                                           aligned_gravity,rates,aligned_uv,camera_geometry_valid,z_est,action)==0;
            policy_to_command(action, FLIGHT_MAX_THRUST_N, FLIGHT_MAX_RATE_RAD_S, command);
            proposal_valid=policy_valid && !flight_mapping_block_reason(&msp,monotonic_ms()) &&
                !flight_map_action(&msp,action,proposal_rc,proposal_applied);
            proposal_thrust_support=proposal_valid && candidate_thrust_in_support(proposal_rc[3],msp.battery_volts);
            ++policy_count;
        }

        {
            int i;
            const float stopped[4]={-1.0f,0.0f,0.0f,0.0f};
            const float *requested_action;
            float mapped_action[4];
            float hold_rates[3];
            float hold_action[4];
            uint16_t semantic[4] = {1500, 1500, 1500, 1000};
            position_hold_command=0;
            mission_command=0;
            if (opt.mission_mode) {
                uint64_t mission_now_ms = monotonic_ms();
                const int mission_holding_disarm =
                    ap_core.state == AP_GROUND_TURTLE ||
                    ap_core.state == AP_LANDED_DONE ||
                    ap_core.state == AP_FAULT_DISARM;
                const uint8_t safe_fallback_mode = mission_holding_disarm ?
                    DRONE_FC_MODE_HOLD_DISARM : DRONE_FC_MODE_NORMAL;
                const char *mblock = control_block_reason(&msp, 5, mission_now_ms, camera_calibrated);
                if (!mblock && opt.output_mode != OUTPUT_SHADOW && !output_enabled)
                    mblock = "output_disabled_at_startup";
                if (!mblock && have_capture && !camera_result.number) mblock = "camera_starting";
                if (!mblock) {
                    const char *map_block = flight_mapping_block_reason(&msp, mission_now_ms);
                    /* Never cut RC mid-air on momentary <2.5 V 1S sag during active flight;
                     * clamp voltage at mapping time and let the OCV-compensated battery monitor land. */
                    const int mission_active = ap_core.state != AP_IDLE;
                    if (map_block && !(strcmp(map_block, "battery_invalid") == 0 &&
                                       (mission_active || mission_holding_disarm))) {
                        mblock = map_block;
                    }
                }
                if (!mblock && opt.output_mode == OUTPUT_POLICY) {
                    const int cap_fresh = !camera_fault_latched && !(have_capture && camera_result.timestamp_monotonic &&
                        monotonic_us() > camera_result.timestamp_us + 120000);
                    TargetMeasurement tmeas;
                    memset(&tmeas, 0, sizeof(tmeas));
                    if (new_frame && cap_fresh &&
                        ((detection.valid && camera_geometry_valid) || detection.green_valid)) {
                        float gn = sqrtf(msp.rates_rad_s[0] * msp.rates_rad_s[0] +
                                         msp.rates_rad_s[1] * msp.rates_rad_s[1] +
                                         msp.rates_rad_s[2] * msp.rates_rad_s[2]);
                        float row_y = detection.valid ? detection.cy :
                                      (detection.green_valid ? detection.green_cy : 0.5f * (float)VISION_HEIGHT);
                        double t_exp_ms = (have_capture && camera_result.timestamp_monotonic)
                                              ? (opt.raw10
                                                     ? flight_camera_exposure_midpoint_ms(
                                                           camera_result.timestamp_us,
                                                           row_y, VISION_HEIGHT,
                                                           CAMERA_RAW10_ROW_PERIOD_US,
                                                           CAMERA_RAW10_EXPOSURE_LINES,
                                                           (double)mission_now_ms)
                                                     : ((double)camera_result.timestamp_us * 0.001))
                                              : (double)mission_now_ms;
                        camera_build_target_measurement(&camera_model, &detection,
                                                        opt.lamp_length_m, opt.target_width_m,
                                                        t_exp_ms, gn, &tmeas);
                    }
                    AutopilotInput ap_in;
                    memset(&ap_in, 0, sizeof(ap_in));
                    ap_in.human_arm = msp_mode_active(&msp, 0);
                    ap_in.human_override = msp_mode_active(&msp, 50);
                    ap_in.fc_armed = msp_mode_active(&msp, 0);
                    ap_in.fc_crashflip = (msp.mission_fc_flags & 0x04u) != 0;
                    ap_in.interlock_ok = !msp_failsafe_active(&msp);
                    ap_in.camera_fault = camera_fault_latched;
                    ap_in.mtf_alignment = opt.mtf_alignment;
                    ap_in.mtf_rotation_deg = opt.mtf_rotation_deg;
                    ap_in.msp = &msp;
                    ap_in.mtf = have_mtf ? &mtf_sample : NULL;
                    ap_in.vision = (tmeas.valid || tmeas.green_valid) ? &tmeas : NULL;
                    if (autopilot_core_step(&ap_core, mission_now_ms, &ap_in, &ap_out) == 0 &&
                        ap_out.rc_valid) {
                        if (have_link) fc_link_set_mission_mode(&link, 1, ap_out.fc_mode);
                        if (ap_out.use_raw_sticks) {
                            memcpy(semantic, ap_out.raw_semantic_rc, sizeof(semantic));
                            memcpy(mapped_action, stopped, sizeof(mapped_action));
                            mission_command = 1;
                            block_reason = NULL;
                        } else {
                            /* Clamp effective battery voltage during active mission so a
                             * momentary sag below 2.5 V never cuts RC mid-air. */
                            MspClient msp_map = msp;
                            if (!isfinite(msp_map.battery_volts) || msp_map.battery_volts < 2.55f)
                                msp_map.battery_volts = 2.55f;
                            if (flight_map_action(&msp_map, ap_out.action, semantic, mapped_action) == 0) {
                                memcpy(safe_action, ap_out.action, sizeof(safe_action));
                                mission_command = 1;
                                block_reason = NULL;
                            } else {
                                block_reason = "mission_mapping_invalid";
                            }
                        }
                    } else {
                        if (have_link) fc_link_set_mission_mode(&link, 1, safe_fallback_mode);
                        block_reason = ap_out.reason ? ap_out.reason : "mission_idle";
                    }
                } else {
                    /* Ensure disarmed / override-off always cleanly resets session_active
                     * even when a pre-flight blocker (e.g. battery_invalid) prevents stepping. */
                    if (!msp_mode_active(&msp, 0) || !msp_mode_active(&msp, 50)) {
                        ap_core.session_active = 0;
                        ap_core.state = AP_IDLE;
                        ap_core.reason = !msp_mode_active(&msp, 0) ? "disarmed_switch" : "override_off";
                    }
                    if (have_link) fc_link_set_mission_mode(&link, opt.mission_mode, safe_fallback_mode);
                    block_reason = mblock;
                }
                if (msp.rc_count >= 8)
                    for (i = 0; i < 4; ++i) baseline_aux[i] = msp.rc[4 + i];
                for (i = 0; i < 4; ++i) rc_sent[4 + i] = baseline_aux[i];
                rc_sent[0] = 1500; rc_sent[1] = 1500; rc_sent[2] = 1500; rc_sent[3] = 1000;
                if (output_enabled) map_primary_channels(&msp, semantic, rc_sent);
                requested_action = mission_command ? mapped_action : stopped;
                rc_output_active = output_enabled && mission_command;
                if (!rc_output_active) memcpy(sent_action, stopped, sizeof(sent_action));
                if (rc_output_active && ((camera_worker.started && opt.rc_hz >= opt.policy_hz) ||
                                         rate_due(monotonic_us(), &next_rc_us, opt.rc_hz))) {
                    if (fc_link_send_rc(&link, rc_sent) == 0) {
                        ++rc_tx_count;
                        memcpy(last_sent_rc, rc_sent, sizeof(last_sent_rc));
                        memcpy(sent_action, requested_action, sizeof(sent_action));
                        last_rc_tx_us = monotonic_us();
                    } else ++rc_tx_errors;
                }
                if (policy_due) flight_policy_sent(&flight_policy, sent_action);
                memcpy(rc_sent, last_sent_rc, sizeof(rc_sent));
            } else {
            int session=msp_mode_active(&msp,0) | (msp_mode_active(&msp,50)<<1) |
                        (msp_failsafe_active(&msp)<<2);
            if(!msp_mode_active(&msp,0))
                position_hold_prefilter_reset(&hold_prefilter);
            if(session!=last_control_session) {
                target_guard_rearm(&target_guard);
                flight_safety_reset(&safety);
                position_hold_reset(&position_hold);
                position_hold_failed=0;
                last_vision_range_m=30.0f;
                s55_retreat_active=0;s55_retreat_start_ms=0;s55_last_impact_ms=0;
                s55_last_hold_ms=0;s55_retreat_traveled_m=0.0f;s55_attack_yaw_valid=0;
                memset(&hold_switch,0,sizeof(hold_switch));
            }
            if((session&3)!=(last_control_session&3))memset(&handoff,0,sizeof(handoff));
            last_control_session=session;
            uint64_t hold_now_ms=monotonic_ms();
            if(have_mtf && mtf.fd>=0)
                position_hold_prefilter_observe(&hold_prefilter,&mtf_sample,hold_now_ms,
                                                &msp,opt.mtf_alignment,opt.mtf_rotation_deg);
            /* Evaluate every non-visual guard during grace as well. */
            block_reason=control_block_reason(&msp,5,hold_now_ms,camera_calibrated);
            if(!block_reason && opt.output_mode!=OUTPUT_SHADOW && !output_enabled)
                block_reason="output_disabled_at_startup";
            if(!block_reason && have_capture && !camera_result.number)block_reason="camera_starting";
            if(!block_reason && !msp_mode_active(&msp,0))block_reason="disarmed";
            if(!block_reason) {
                const char *map_block=flight_mapping_block_reason(&msp,hold_now_ms);
                /* Do not drop mid-air hold/vision RC on momentary <2.5 V 1S sag; clamp at map time. */
                if(map_block && !(strcmp(map_block,"battery_invalid")==0 &&
                                  (position_hold.active || msp_mode_active(&msp,0)) &&
                                  msp.battery_cells==1 && msp.battery_volts>=1.8f))
                    block_reason=map_block;
            }
            MspClient msp_map = msp;
            if(msp_mode_active(&msp,0) && (!isfinite(msp_map.battery_volts) || msp_map.battery_volts<2.65f))
                msp_map.battery_volts=2.65f;
            const int hold_eligible=opt.output_mode==OUTPUT_POLICY && output_enabled && !block_reason;
            const int capture_fresh=!camera_fault_latched && !(have_capture && camera_result.timestamp_monotonic &&
                monotonic_us()>camera_result.timestamp_us+120000);
            const char *visual_reason=control_visual_block_reason(
                detection.valid && !camera_geometry_valid,policy_valid,alignment_valid,capture_fresh);
            const int target_present=!visual_reason && target_guard.current_valid;
            if(target_present && camera_geometry_valid && isfinite(z_est) && z_est>0.05f && z_est<10.0f) {
                last_vision_range_m=z_est;
                last_valid_uv[0]=aligned_uv[0];last_valid_uv[1]=aligned_uv[1];
                if(!s55_attack_yaw_valid && z_est>=1.20f) {
                    float bearing_deg=atanf(aligned_uv[0]*0.85408138f)*57.2957795f;
                    s55_attack_yaw_deg=msp.yaw_deg+bearing_deg;
                    while(s55_attack_yaw_deg>180.0f)s55_attack_yaw_deg-=360.0f;
                    while(s55_attack_yaw_deg<-180.0f)s55_attack_yaw_deg+=360.0f;
                    s55_attack_yaw_valid=1;
                }
            }
            const int target_stable=new_frame && target_present && target_guard.valid_streak>=5 &&
                hold_now_ms-target_guard.valid_since_ms>=(opt.raw10?160:0) &&
                !position_hold.range_fault;
            hold_sensor_ready=have_mtf && mtf.fd>=0 &&
                position_hold_ready(&hold_prefilter.matched_flow,hold_now_ms,&msp,
                                    opt.mtf_alignment,opt.mtf_rotation_deg);
            const int hold_height_ready=have_mtf && mtf.fd>=0 &&
                position_hold_height_ready(&mtf_sample,hold_now_ms,&msp);
            if(hold_eligible && !hold_switch.ready && hold_height_ready &&
               hold_prefilter.height_ready_since_ms &&
               hold_now_ms>=hold_prefilter.height_ready_since_ms) {
                hold_switch.ready=1;
                hold_switch.ready_since_ms=hold_prefilter.height_ready_since_ms;
            }
            hold_rearm_visual_target(&position_hold,&target_guard,hold_now_ms,
                                     hold_eligible,target_stable,opt.raw10?160:0);
            /* When actively tracking via s55 and target briefly drops out (blur or
             * exiting bottom edge right before impact), hold off position_hold's
             * 100 ms takeover for 350 ms so it does not slam reverse pitch brakes
             * 30-50 cm in front of the armor plate (350+100=450 ms < 500 ms grace). */
            const long long vision_loss_ms=target_guard_loss_ms(&target_guard,hold_now_ms);
            const int close_coast_ms=(last_vision_range_m<=1.25f)?450:350;
            /* Continuous-strike supervisor for s55_hold (matches full_sim_bridge.c). */
            if(hold_eligible && !s55_retreat_active &&
               (target_guard.acquired || target_guard_coasting(&target_guard)) &&
               hold_now_ms>=s55_last_impact_ms+650) {
                float lin_mag_g=0.0f,fwd_dec_g=0.0f;
                if(msp.mission_supported) {
                    lin_mag_g=msp.mission_impact_peak_g;
                    fwd_dec_g=msp.mission_forward_decel_peak_g;
                } else if(msp.accel_valid) {
                    float lx=msp.accel_body_g[0]+gravity[0];
                    float ly=msp.accel_body_g[1]+gravity[1];
                    float lz=msp.accel_body_g[2]+gravity[2];
                    lin_mag_g=sqrtf(lx*lx+ly*ly+lz*lz);
                    fwd_dec_g=fmaxf(0.0f,-lx);
                }
                const float impact_thresh=fminf(1.05f,fmaxf(0.85f,ap_core.cfg.impact_fwd_decel_g*0.55f));
                const float g_tilt_cos=-gravity[2];
                const float g_gyro_norm=sqrtf(rates[0]*rates[0]+rates[1]*rates[1]+rates[2]*rates[2]);
                const int impact_kick=(g_tilt_cos<0.78f || g_gyro_norm>5.5f);
                const int impact_hit=(fwd_dec_g>=impact_thresh || lin_mag_g>=1.75f || impact_kick);
                const int close_miss=(last_vision_range_m<=1.25f &&
                                      target_guard_coasting(&target_guard) &&
                                      vision_loss_ms>=380);
                if(impact_hit || close_miss) {
                    s55_retreat_active=1;
                    s55_retreat_start_ms=hold_now_ms;
                    s55_last_impact_ms=hold_now_ms;
                    s55_retreat_traveled_m=0.0f;
                    s55_retreat_yaw_deg=s55_attack_yaw_valid?s55_attack_yaw_deg:msp.yaw_deg;
                    float z_aim=(ap_core.cfg.aim_altitude_m>=0.30f)?ap_core.cfg.aim_altitude_m:
                                ((opt.hold_altitude_m>=0.25f)?opt.hold_altitude_m:1.00f);
                    s55_retreat_height_m=fminf(2.0f,fmaxf(0.45f,z_aim-0.04f));
                    target_guard_disengage(&target_guard);
                    flight_policy_reset(&flight_policy);
                }
            }
            if(s55_retreat_active) {
                const uint64_t ret_elapsed=(hold_now_ms>=s55_retreat_start_ms)?(hold_now_ms-s55_retreat_start_ms):0;
                const float ret_target=fminf(1.60f,fmaxf(0.92f,ap_core.d_standoff_m));
                const int dist_reached=(target_present && camera_geometry_valid && isfinite(z_est) && z_est>=ret_target) ||
                                       (s55_retreat_traveled_m>=ret_target*1.15f);
                if(!hold_eligible ||
                   (ret_elapsed>=320 && dist_reached && target_present && fabsf(aligned_uv[0])<=0.16f) ||
                   ret_elapsed>=3400) {
                    s55_retreat_active=0;
                    if(hold_eligible) {
                        target_guard_rearm(&target_guard);
                        flight_policy_reset(&flight_policy);
                    }
                }
            }
            const int hold_target_present=!s55_retreat_active && (target_present ||
                (target_guard_coasting(&target_guard) && vision_loss_ms>=0 && vision_loss_ms<close_coast_ms));
            int hold_request=s55_retreat_active?1:position_hold_select(&hold_switch,hold_now_ms,hold_eligible,
                hold_target_present,target_stable,
                hold_height_ready,position_hold.active);
            if((!hold_eligible || (target_stable && !s55_retreat_active)) && !handoff.released) {
                position_hold_reset(&position_hold);
                position_hold_failed=0;
            }
            if(camera_fault_latched && hold_eligible && position_hold.active)
                position_hold_request_landing(&position_hold,hold_now_ms,"camera_fault_landing");
            if(!block_reason)block_reason=visual_reason;
            if(block_reason)target_guard_disengage(&target_guard);
            else block_reason=target_guard_block_reason(&target_guard);
            if(msp.rc_count>=8)
                for(i=0;i<4;++i)baseline_aux[i]=msp.rc[4+i];
            for (i = 0; i < 4; ++i) rc_sent[4 + i] = baseline_aux[i];
            rc_sent[0] = 1500; rc_sent[1] = 1500; rc_sent[2] = 1500; rc_sent[3] = 1000;
            /* Only reset the safety state on hard-failure or mode-change blocks.
             * Visual-only interruptions (not_stable, loss_latched, angle_mode_conflict)
             * must NOT reset: they fire on nearly every other frame during a typical
             * approach (target_recovery occupies ~40 % of override time), so resetting
             * on each one keeps the 600 ms startup ramp from ever completing and
             * permanently clamps the pitch forward rate to 0.25 rad/s -- the drone
             * can back up but cannot advance. */
            if(!hold_eligible && block_reason &&
               strcmp(block_reason,"target_not_stable") &&
               strcmp(block_reason,"target_loss_latched") &&
               strcmp(block_reason,"angle_mode_conflict"))
                flight_safety_reset(&safety);
            int visual_wait_leveling=0;
            if (hold_eligible && hold_request==1) {
                float hold_dt=(s55_last_hold_ms && hold_now_ms>s55_last_hold_ms && hold_now_ms-s55_last_hold_ms<=100)?
                              (hold_now_ms-s55_last_hold_ms)*0.001f:0.0142857f;
                s55_last_hold_ms=hold_now_ms;
                const uint64_t ret_elapsed_ms=(s55_retreat_active && hold_now_ms>=s55_retreat_start_ms)?
                                              (hold_now_ms-s55_retreat_start_ms):0;
                const float tilt_cos=fminf(1.0f,fmaxf(-1.0f,-gravity[2]));
                const float gyro_norm=sqrtf(rates[0]*rates[0]+rates[1]*rates[1]+rates[2]*rates[2]);
                const int retreat_stabilizing=s55_retreat_active &&
                    (ret_elapsed_ms<220 || tilt_cos<0.90f || gyro_norm>2.8f || !hold_height_ready);
                if(retreat_stabilizing) {
                    float pitch_now=asinf(fminf(0.95f,fmaxf(-0.95f,gravity[0])));
                    float roll_now=asinf(fminf(0.95f,fmaxf(-0.95f,-gravity[1])));
                    float tp=(tilt_cos>=0.88f)?-0.24f:0.0f;
                    float r_rate=fminf(2.4f,fmaxf(-2.4f,4.2f*(0.0f-roll_now)-0.18f*rates[0]));
                    float p_rate=fminf(2.4f,fmaxf(-2.4f,4.2f*(tp-pitch_now)-0.18f*rates[1]));
                    float y_err=s55_retreat_yaw_deg-msp.yaw_deg;
                    while(y_err>180.0f)y_err-=360.0f;
                    while(y_err<-180.0f)y_err+=360.0f;
                    float y_rate=fminf(1.8f,fmaxf(-1.8f,-2.2f*y_err*0.0174532925f-0.25f*rates[2]));
                    float f_hov=0.97f*FLIGHT_MASS_KG*9.81f/fmaxf(0.65f,tilt_cos);
                    s55_retreat_traveled_m+=0.90f*hold_dt;
                    float rec_action[4]={
                        fminf(1.0f,fmaxf(-1.0f,2.0f*f_hov/FLIGHT_MAX_THRUST_N-1.0f)),
                        r_rate/FLIGHT_MAX_RATE_RAD_S,
                        p_rate/FLIGHT_MAX_RATE_RAD_S,
                        y_rate/FLIGHT_MAX_RATE_RAD_S
                    };
                    const float no_target[2]={0,0};
                    if(tilt_cos>0.50f &&
                       !flight_safety_apply(&safety,hold_now_ms,gravity,rates,no_target,0,
                                            FLIGHT_SAFETY_POSITION_HOLD,rec_action,safe_action) &&
                       !flight_map_action(&msp_map,safe_action,semantic,mapped_action)) {
                        position_hold_command=1;
                    } else if(!flight_map_action(&msp_map,rec_action,semantic,mapped_action)) {
                        memcpy(safe_action,rec_action,sizeof(safe_action));
                        position_hold_command=1;
                    }
                    position_hold_reset(&position_hold);
                } else {
                    if(s55_retreat_active && position_hold.active && !position_hold.landing_active && !position_hold.range_fault) {
                        const float base_yaw=s55_attack_yaw_valid?s55_attack_yaw_deg:s55_retreat_yaw_deg;
                        float lateral_bias=0.0f;
                        if(target_present) {
                            float bearing_deg=atanf(aligned_uv[0]*0.85408138f)*57.2957795f;
                            float diff=(msp.yaw_deg+bearing_deg)-base_yaw;
                            while(diff>180.0f)diff-=360.0f;
                            while(diff<-180.0f)diff+=360.0f;
                            lateral_bias=fminf(0.75f,fmaxf(-0.75f,diff*0.0174532925f*2.4f));
                            diff=fminf(26.0f,fmaxf(-26.0f,diff));
                            position_hold.yaw_hold_deg=base_yaw+diff;
                        } else if(ret_elapsed_ms>=420) {
                            float dir=(last_valid_uv[0]>=0.0f)?1.0f:-1.0f;
                            float phase=(float)(ret_elapsed_ms-420)*0.0052f;
                            position_hold.yaw_hold_deg=base_yaw+dir*42.0f*sinf(phase);
                        } else {
                            position_hold.yaw_hold_deg=base_yaw;
                        }
                        while(position_hold.yaw_hold_deg>180.0f)position_hold.yaw_hold_deg-=360.0f;
                        while(position_hold.yaw_hold_deg<-180.0f)position_hold.yaw_hold_deg+=360.0f;
                        position_hold.height_target_m=s55_retreat_height_m;
                        const float ret_target=fminf(1.60f,fmaxf(0.92f,ap_core.d_standoff_m));
                        const float ret_spd=fminf(1.80f,fmaxf(1.20f,ap_core.cfg.retreat_speed_m_s));
                        if(s55_retreat_traveled_m<ret_target*1.35f &&
                           (position_hold.horizontal_mode==HOLD_HORIZONTAL_POSITION ||
                            position_hold.horizontal_mode==HOLD_HORIZONTAL_VELOCITY)) {
                            float yr=base_yaw*0.0174532925f;
                            float step_back=ret_spd*hold_dt;
                            float step_right=lateral_bias*ret_spd*hold_dt;
                            position_hold.position_north_m+=step_back*cosf(yr)+step_right*sinf(yr);
                            position_hold.position_east_m+=step_back*sinf(yr)-step_right*cosf(yr);
                            s55_retreat_traveled_m+=step_back;
                        }
                    }
                    int was_hold_active = position_hold.active;
                    if (!position_hold_step_prefiltered(&position_hold,&hold_prefilter,&mtf_sample,
                                                        monotonic_ms(),&msp,opt.mtf_alignment,
                                                        opt.mtf_rotation_deg,hold_rates)) {
                        if (!was_hold_active && position_hold.active && !position_hold.landing_active) {
                            if (s55_retreat_active)
                                position_hold.height_target_m = s55_retreat_height_m;
                            else if (opt.hold_altitude_m >= 0.25f)
                                position_hold.height_target_m = opt.hold_altitude_m;
                        }
                        if(camera_fault_latched)
                            position_hold_request_landing(&position_hold,hold_now_ms,"camera_fault_landing");
                        else if(s55_retreat_active && position_hold.landing_active)
                            position_hold_reset(&position_hold);
                        hold_action[0]=2.0f*position_hold.thrust_n/FLIGHT_MAX_THRUST_N-1.0f;
                        for(int axis=0;axis<3;++axis)
                            hold_action[axis+1]=hold_rates[axis]/FLIGHT_MAX_RATE_RAD_S;
                        const float no_target[2]={0,0};
                        if (!flight_safety_apply(&safety,monotonic_ms(),gravity,rates,
                                no_target,0,FLIGHT_SAFETY_POSITION_HOLD,
                                hold_action,safe_action) &&
                            !flight_map_action(&msp_map,safe_action,semantic,mapped_action)) {
                            position_hold_command=1;
                        } else {hold_switch.failed=1;position_hold.reason="safety_or_mapping";}
                    } else if(s55_retreat_active) {
                        float f_hov=0.97f*FLIGHT_MASS_KG*9.81f/fmaxf(0.65f,tilt_cos);
                        float rec_action[4]={
                            fminf(1.0f,fmaxf(-1.0f,2.0f*f_hov/FLIGHT_MAX_THRUST_N-1.0f)),
                            0.0f,-0.05f,0.0f
                        };
                        if(!flight_map_action(&msp_map,rec_action,semantic,mapped_action)) {
                            memcpy(safe_action,rec_action,sizeof(safe_action));
                            position_hold_command=1;
                        }
                    } else hold_switch.failed=1;
                }
            }
            if(hold_eligible && (hold_request<0 || hold_switch.failed)) {
                const char *hold_reason=position_hold.reason;
                /* Retain the failed state/reason for logs until session reset. */
                position_hold.active=0;position_hold.reason=hold_reason;
                position_hold_failed=1;
                block_reason="position_hold_sensor_or_command_invalid";
                target_guard_disengage(&target_guard);
                semantic[0]=semantic[1]=semantic[2]=1500;semantic[3]=1000;
            }
            if(hold_eligible && !position_hold_command && !position_hold_failed &&
               hold_switch.missing && monotonic_ms()-hold_switch.missing_since_ms>=TARGET_LOSS_RECOVERY_MS) {
                block_reason="position_hold_not_ready";
                target_guard_disengage(&target_guard);
                semantic[0]=semantic[1]=semantic[2]=1500;semantic[3]=1000;
            }

            if (opt.output_mode == OUTPUT_POLICY && !block_reason && !position_hold_command) {
                const int coasting = target_guard_coasting(&target_guard);
                const int terminal_coast = coasting && last_vision_range_m <= 1.25f &&
                                           vision_loss_ms >= 0 && vision_loss_ms < 450;
                float cmd_action[4];
                FlightSafetyMode smode;
                if (terminal_coast) {
                    /* Continuous-impact s55 policy uses its 1.07s temporal history through
                     * close-range impact & rebound dropouts; pass s55 action directly with
                     * continuous-strike safety envelope (no stale-uv FoV clamp). */
                    memcpy(cmd_action, action, sizeof(cmd_action));
                    smode = FLIGHT_SAFETY_CONTINUOUS_STRIKE;
                } else {
                    memcpy(cmd_action, action, sizeof(cmd_action));
                    smode = coasting ? FLIGHT_SAFETY_LEVEL_RECOVERY : FLIGHT_SAFETY_CONTINUOUS_STRIKE;
                }
                if(flight_safety_apply(&safety,monotonic_ms(),aligned_gravity,rates,aligned_uv,
                       detection.lamp_length_px,smode,cmd_action,safe_action) ||
                   flight_map_action(&msp_map,safe_action,semantic,mapped_action)) {
                    block_reason="command_invalid";
                    target_guard_disengage(&target_guard);
                    semantic[0]=semantic[1]=semantic[2]=1500;semantic[3]=1000;
                }
            } else if (!position_hold_command && !position_hold_failed &&
                       block_reason && hold_eligible &&
                       (target_guard_coasting(&target_guard) || hold_height_ready) &&
                       -gravity[2] > 0.5f &&
                       msp_map.battery_volts > 2.5f && isfinite(msp_map.battery_volts) &&
                       (!strcmp(block_reason,"target_not_stable") ||
                        !strcmp(block_reason,"target_loss_latched") ||
                        block_reason==visual_reason)) {
                /* During visual-only pre-entry blocks (before position_hold engages),
                 * actively self-level roll/pitch, damp yaw, and command tilt- and
                 * session-bias-compensated hover thrust rather than open-loop ACRO
                 * zero rate. Never invoke before position_hold on the same frame,
                 * or safety.last_ms zeroes dt and clamps out horizontal rates. */
                const float wait_action[4]={-1.0f,0.0f,0.0f,0.0f};
                const float no_target[2]={0,0};
                uint16_t level_rc[4];
                if(!flight_safety_apply(&safety,monotonic_ms(),gravity,rates,
                        no_target,0,FLIGHT_SAFETY_LEVEL_RECOVERY,
                        wait_action,safe_action)) {
                    if(hold_prefilter.hover_bias_valid) {
                        float biased_n=FLIGHT_MASS_KG*(9.81f+hold_prefilter.learned_hover_bias_m_s2)/
                                       fminf(1.0f,fmaxf(0.65f,-gravity[2]));
                        float biased_a0=fminf(1.0f,fmaxf(-1.0f,2.0f*biased_n/FLIGHT_MAX_THRUST_N-1.0f));
                        if(biased_a0>safe_action[0])safe_action[0]=biased_a0;
                    }
                    if(!flight_map_action(&msp_map,safe_action,level_rc,mapped_action)) {
                        memcpy(semantic,level_rc,sizeof(semantic));
                        visual_wait_leveling=1;
                    }
                }
            }
            if (output_enabled) map_primary_channels(&msp, semantic, rc_sent);
            requested_action=opt.output_mode==OUTPUT_POLICY &&
                (!block_reason || position_hold_command || visual_wait_leveling) ?
                mapped_action : stopped;
            const int command_valid=!block_reason || position_hold_command || visual_wait_leveling;
            /* No permanent mid-air handoff latch: transient post-impact tilts
             * recover via active leveling instead of bricking autonomous RC. */
            rc_output_active=output_enabled && command_valid;
            if(!rc_output_active)memcpy(sent_action,stopped,sizeof(sent_action));
            if(rc_output_active && ((camera_worker.started && opt.rc_hz>=opt.policy_hz) ||
                                    rate_due(monotonic_us(),&next_rc_us,opt.rc_hz))) {
                if(fc_link_send_rc(&link,rc_sent)==0) {
                    ++rc_tx_count;
                    memcpy(last_sent_rc,rc_sent,sizeof(last_sent_rc));
                    memcpy(sent_action,requested_action,sizeof(sent_action));
                    last_rc_tx_us=monotonic_us();
                    handoff.commanded=1;
                    if(opt.output_mode==OUTPUT_POLICY && !block_reason)target_guard_sent(&target_guard);

                } else ++rc_tx_errors;
            }
            if(policy_due)flight_policy_sent(&flight_policy,sent_action);
            memcpy(rc_sent,last_sent_rc,sizeof(last_sent_rc));
        }
        }
        control_state=opt.mission_mode ? autopilot_state_name(ap_core.state) :
            position_hold_command?position_hold_mode_name(&position_hold):
            block_reason?block_reason:
            position_hold_failed && !target_guard.current_valid ? "position_hold_unavailable" :
            (target_guard_coasting(&target_guard)?"target_recovery":"policy_active");
        control_processing_ms=(monotonic_us()-frame_started_us)/1000.0f;
        frame_processing_ms=control_processing_ms+(have_capture?camera_result.processing_ms:0);
        if(frame_processing_ms>frame_processing_max_ms)frame_processing_max_ms=frame_processing_ms;

        now = monotonic_ms();
        if (led_status.initialized) {
            LedStatusMode lm = LED_MODE_NOT_READY;
            if (camera_fault_latched || handoff.released ||
                (opt.mission_mode && ap_core.state == AP_FAULT_DISARM)) {
                lm = LED_MODE_FAULT;
            } else if (opt.mission_mode &&
                       (ap_core.state == AP_LOW_BAT_LAND || ap_core.state == AP_GROUND_TURTLE)) {
                lm = LED_MODE_WARNING_LAND;
            } else if (opt.mission_mode && ap_core.state == AP_PREFLIGHT_CALIB) {
                lm = LED_MODE_PREFLIGHT_CALIB;
            } else if (rc_output_active) {
                int locked = opt.mission_mode
                    ? (ap_core.eskf.target_locked ||
                       ap_core.state == AP_STANDOFF_ALIGN ||
                       ap_core.state == AP_COMMIT_STRIKE ||
                       ap_core.state == AP_TERMINAL_BALLISTIC ||
                       ap_core.state == AP_IMPACT_ARREST)
                    : target_guard.current_valid;
                lm = locked ? LED_MODE_ACTIVE_LOCKED : LED_MODE_ACTIVE_HOVER;
            } else {
                int fc_ok = have_msp && msp.attitude_valid && msp.imu_valid &&
                            !flight_mapping_block_reason(&msp, now) &&
                            !msp_failsafe_active(&msp);
                int mtf_ok = !have_mtf ||
                             (mtf_sample.range_received_ms && now >= mtf_sample.range_received_ms &&
                              now - mtf_sample.range_received_ms <= 500 &&
                              mtf_sample.range_quality > 0);
                int cam_ok = !have_capture || !camera_fault_latched;
                lm = (fc_ok && mtf_ok && cam_ok) ? LED_MODE_READY_IDLE : LED_MODE_NOT_READY;
            }
            led_status_update(&led_status, lm, now);
        }
        if(new_frame)frame_number=have_capture?camera_result.number:frame_number+1;
        if(now>started)fps=1000.0f*frame_number/(now-started);

        if (new_frame && viewer.shared && copied_pixels) {
            char debug[2304];
            int length=snprintf(debug,sizeof(debug),
                "{\"mode\":\"%s\",\"policy_id\":\"%s\",\"t_ms\":%llu,\"fps\":%.2f,"
                "\"control_state\":\"%s\",\"output_enabled\":%d,\"geometry_valid\":%d,"
                "\"rc_output_active\":%d,\"rc_release_latched\":%d,"
                "\"armed\":%d,\"override\":%d,\"angle\":%d,\"failsafe\":%d,"
                "\"uv\":[%.5f,%.5f],\"sensor_uv\":[%.5f,%.5f],\"sensor_roll_deg\":%d,"
                "\"sensor_size\":[%d,%d],\"sensor_xy\":[%.3f,%.3f],"
                "\"range_m\":%.4f,\"range_source\":\"%s\",\"loss_ms\":%lld,\"coasting\":%d,\"grace_ms\":%d,"
                "\"att\":[%.1f,%.1f,%.1f],\"sent_rc\":[%u,%u,%u,%u],"
                "\"proposal_rc\":[%u,%u,%u,%u],\"proposal_valid\":%d,\"battery\":%.3f,"
                "\"capture_age_ms\":%.2f,\"attitude_age_ms\":%llu,\"gyro_age_ms\":%llu,"
                "\"rc_tx_count\":%u,\"rc_tx_errors\":%u,\"rc_ack_count\":%u,\"recorder_dropped\":%u,"
                "\"safety_limited\":%d,\"loss_latched\":%d,\"snapshot_active\":%d,\"snapshot_count\":%u,"
                "\"mtf_open\":%d,\"mtf_valid\":%d,\"mtf_age_ms\":%llu,\"mtf_distance_m\":%.3f,"
                "\"mtf_flow\":[%d,%d],\"mtf_quality\":%u,\"position_hold\":[%d,%d,%.2f,%.2f,%.2f,%.2f],"
                "\"hold_z\":[%.2f,%.2f,%.2f],\"hold_reason\":\"%s\","
                "\"grn\":[%d,%.1f,%.1f,%d,%d,%d,%d,%d]}",
                output_name,policy_identity(),(unsigned long long)(now-started),fps,control_state,
                output_enabled,camera_geometry_valid,rc_output_active,handoff.released,
                msp_mode_active(&msp,0),msp_mode_active(&msp,50),
                msp_mode_active(&msp,1),msp_failsafe_active(&msp),uv[0],uv[1],sensor_uv[0],sensor_uv[1],
                CAMERA_SENSOR_ROLL_DEG,VISION_WIDTH,VISION_HEIGHT,detection.cx,detection.cy,
                z_est,!camera_geometry_valid?"unavailable":detection.lamp_pair==VISION_POINT_PAIR?
                    "board_width_coarse":"lamp_length",target_guard_loss_ms(&target_guard,now),
                target_guard_coasting(&target_guard),TARGET_LOSS_GRACE_MS,msp.roll_deg,msp.pitch_deg,msp.yaw_deg,
                rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],proposal_rc[0],proposal_rc[1],proposal_rc[2],proposal_rc[3],
                proposal_valid,msp.battery_volts,have_capture && camera_result.timestamp_monotonic ?
                ((double)monotonic_us()-(double)camera_result.timestamp_us)/1000.0 : -1.0,
                (unsigned long long)(msp.last_attitude_ms?now-msp.last_attitude_ms:0),
                (unsigned long long)(msp.last_imu_ms?now-msp.last_imu_ms:0),
                rc_tx_count,rc_tx_errors,msp.rc_ack_count,recorder.dropped,
                safety.limited,target_guard.loss_latched,msp.last_snapshot_ms && now-msp.last_snapshot_ms<200,msp.snapshot_count,
                have_mtf,mtf_sample.valid,(unsigned long long)(mtf_sample.received_ms && now>=mtf_sample.received_ms?
                    now-mtf_sample.received_ms:0),mtf_sample.distance_mm*0.001f,mtf_sample.flow_x,mtf_sample.flow_y,
                mtf_sample.flow_quality,position_hold_command,position_hold_failed,position_hold.position_north_m,
                position_hold.position_east_m,position_hold.velocity_north_m_s,position_hold.velocity_east_m_s,
                position_hold.height_target_m,position_hold.height_m,position_hold.vertical_speed_m_s,
                position_hold.reason?position_hold.reason:"none",
                detection.green_valid,detection.green_cx,detection.green_cy,detection.green_area,
                detection.green_x0,detection.green_y0,detection.green_x1,detection.green_y1);
            if(length>0 && length<(int)sizeof(debug))viewer_publish(&viewer,data,frame_number,&detection,debug);
        }
        if (new_frame) ++viewer_rx_count;
        if (opt.flight_log_path) {
            int in_flight=msp_mode_active(&msp,0) || (opt.mission_mode && ap_core.state != AP_IDLE);
            int take_over=msp_mode_active(&msp,50) && in_flight;
            int state_changed=!previous_flight_state || strcmp(previous_flight_state,control_state) ||
                              previous_flight!=in_flight;
            int vision_changed=take_over && (previous_valid!=detection.valid ||
                               previous_geometry!=camera_geometry_valid);
            /* Baseline, flight at 10 Hz, every control/arm state change, and
             * override vision transitions. Manual vision flicker never rotates logs. */
            if (previous_flight<0 || ((in_flight || previous_flight) &&
                (state_changed || vision_changed || now-last_flight_record_ms>=100))) {
                char record[FLIGHT_RECORD_BYTES];
                int length=snprintf(record,sizeof(record),
                    "{\"boot_id\":\"%s\",\"pid\":%ld,\"t_ms\":%llu,\"frame\":%u,"
                    "\"control_state\":\"%s\",\"valid\":%d,\"geometry\":%d,\"xy\":[%.1f,%.1f],"
                    "\"box\":[%d,%d,%d,%d],\"lamp_px\":%.2f,\"z\":%.3f,"
                    "\"att\":[%.1f,%.1f,%.1f],\"armed\":%d,\"override\":%d,\"failsafe\":%d,"
                    "\"loss_ms\":%lld,\"coasting\":%d,\"sent_rc\":[%u,%u,%u,%u],"
                    "\"proposal_rc\":[%u,%u,%u,%u],\"battery\":%.3f,\"capture_age_ms\":%.2f,"
                    "\"uv\":[%.4f,%.4f],\"sensor_roll_deg\":%d,\"recorder_dropped\":%u,"
                    "\"gyro\":[%.3f,%.3f,%.3f],\"attitude_age_ms\":%llu,\"gyro_age_ms\":%llu,"
                    "\"aligned_uv\":[%.4f,%.4f],\"alignment_valid\":%d,\"safety_limited\":%d,\"loss_latched\":%d,"
                    "\"snapshot_n\":%u,\"snapshot_rtt_ms\":%u,\"rc_tx_us\":%llu,"
                    "\"mtf\":[%d,%d,%llu,%d,%d,%d,%u],\"position_hold\":[%d,%.2f,%.2f,%.2f,%.2f],"
                    "\"hold_reason\":\"%s\",\"hold_vertical\":[%.3f,%.3f,%.3f,%.3f,%.3f],"
                    "\"hold_height_guard\":%d,\"hold_limited\":%d,\"hold_landing\":%d,\"hold_landed\":%d,"
                    "\"mtf_dt_ms\":%llu,\"mtf_range_age_ms\":%llu,"
                    "\"rc_output_active\":%d,\"rc_release_latched\":%d,"
                    "\"control_ticks\":%llu,\"control_dt_ms\":%.3f,\"control_work_ms\":%.3f,"
                    "\"camera_work_ms\":%.3f,\"new_image\":%d,\"rc_tx_n\":%u,"
                    "\"accel_up\":%.2f,\"hold_ground\":%.3f,\"hold_rej\":%u}\n",
                    boot_id,(long)getpid(),(unsigned long long)(now-started),frame_number,
                    control_state,detection.valid,camera_geometry_valid,detection.cx,detection.cy,
                    detection.x0,detection.y0,detection.x1,detection.y1,detection.lamp_length_px,z_est,
                    msp.roll_deg,msp.pitch_deg,msp.yaw_deg,msp_mode_active(&msp,0),msp_mode_active(&msp,50),
                    msp_failsafe_active(&msp),target_guard_loss_ms(&target_guard,now),target_guard_coasting(&target_guard),
                    rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],proposal_rc[0],proposal_rc[1],proposal_rc[2],proposal_rc[3],
                    msp.battery_volts,have_capture && camera_result.timestamp_monotonic ?
                    ((double)monotonic_us()-(double)camera_result.timestamp_us)/1000.0 : -1.0,
                    uv[0],uv[1],CAMERA_SENSOR_ROLL_DEG,recorder.dropped,
                    rates[0],rates[1],rates[2],(unsigned long long)(now-msp.last_attitude_ms),
                    (unsigned long long)(now-msp.last_imu_ms),aligned_uv[0],aligned_uv[1],alignment_valid,safety.limited,target_guard.loss_latched,
                    msp.snapshot_count,msp.snapshot_rtt_ms,(unsigned long long)last_rc_tx_us,
                    have_mtf,mtf_sample.valid,(unsigned long long)(mtf_sample.received_ms && now>=mtf_sample.received_ms?
                        now-mtf_sample.received_ms:0),mtf_sample.distance_mm,mtf_sample.flow_x,mtf_sample.flow_y,
                    mtf_sample.flow_quality,position_hold_command,
                    position_hold.position_north_m,position_hold.position_east_m,
                    position_hold.velocity_north_m_s,position_hold.velocity_east_m_s,
                    position_hold.reason?position_hold.reason:"none",
                    position_hold.height_target_m,position_hold.height_m,position_hold.vertical_speed_m_s,
                    position_hold.vertical_integral,position_hold.thrust_n,
                    position_hold.range_bad_since_ms!=0 || position_hold.range_fault,position_hold.thrust_limited,
                    position_hold.landing_active,position_hold.landed,
                    (unsigned long long)mtf_sample.flow_delta_ms,
                    (unsigned long long)(mtf_sample.range_received_ms && now>=mtf_sample.range_received_ms?
                        now-mtf_sample.range_received_ms:0),
                    rc_output_active,handoff.released,
                    (unsigned long long)control_clock.ticks,control_clock.gap_us*.001,
                    control_processing_ms,camera_result.processing_ms,new_frame,rc_tx_count,
                    msp.accel_up_m_s2,position_hold.vertical.ground_m,position_hold.vertical.rejected_ranges);
                if (length>0 && length<(int)sizeof(record)) flight_recorder_submit(&recorder,record);
                else ++recorder.dropped;
                last_flight_record_ms=now;
            }
            previous_flight=in_flight; previous_valid=detection.valid;
            previous_geometry=camera_geometry_valid; previous_flight_state=control_state;
            /* Compact 70 Hz trace avoids aliasing the roll/pitch oscillation.
             * Only record while armed or in an active mission state so leaving
             * OVERRIDE switched on after disarming never wipes flight logs! */
            if (opt.mission_mode && (msp_mode_active(&msp,0) || ap_core.state != AP_IDLE)) {
                char record[FLIGHT_RECORD_BYTES];
                int length=snprintf(record,sizeof(record),
                    "{\"event\":\"mission_diag\",\"boot_id\":\"%s\",\"pid\":%ld,\"t_ms\":%llu,"
                    "\"state\":\"%s\",\"reason\":\"%s\",\"fc_mode\":%u,\"fc_flags\":%u,"
                    "\"att\":[%.1f,%.1f,%.1f],\"gyro\":[%.3f,%.3f,%.3f],"
                    "\"h\":%.3f,\"ht\":%.3f,\"vz\":%.3f,\"T\":%.3f,\"bat\":%.3f,\"bat_f\":%.3f,"
                    "\"tof\":%u,\"fq\":%u,\"flow_ok\":%d,\"vf\":%.3f,\"vl\":%.3f,"
                    "\"pos\":[%.2f,%.2f],\"tgt\":[%.2f,%.2f,%.2f],"
                    "\"ba\":[%.2f,%.2f],\"k_hat\":%.3f,\"dso\":%.2f,\"cap\":%d,"
                    "\"sig\":[%.3f,%.3f],\"imp_g\":%.2f,\"fwd_g\":%.2f,\"v_imp\":%.2f,"
                    "\"hits\":%u,\"miss\":%u,\"turt\":%u,\"test_lvl\":%u,\"vis\":[%d,%.3f,%.3f,%.2f],"
                    "\"grn\":[%d,%.0f,%.0f],"
                    "\"rc\":[%u,%u,%u,%u],\"out\":%d}\n",
                    boot_id,(long)getpid(),(unsigned long long)(now-started),
                    autopilot_state_name(ap_core.state),
                    ap_core.reason?ap_core.reason:"none",
                    (unsigned)ap_out.fc_mode,(unsigned)msp.mission_fc_flags,
                    msp.roll_deg,msp.pitch_deg,msp.yaw_deg,
                    msp.rates_rad_s[0],msp.rates_rad_s[1],msp.rates_rad_s[2],
                    ap_core.eskf.z_arena_m,
                    (ap_core.state == AP_TEST_HOVER_HOLD) ? ap_core.test_hover_z_m :
                    ((ap_core.state == AP_TAKEOFF_CLIMB) ? ap_core.takeoff_target_z_m : ap_core.cfg.aim_altitude_m),
                    ap_core.eskf.x[5],ap_out.thrust_n,
                    msp.battery_volts,ap_core.battery_filtered_v,
                    (unsigned)(have_mtf?mtf_sample.distance_mm:0),
                    (unsigned)(have_mtf?mtf_sample.flow_quality:0),
                    ap_core.eskf.flow_valid,ap_core.eskf.vel_body_fwd,ap_core.eskf.vel_body_left,
                    ap_core.eskf.ego_pos[0],ap_core.eskf.ego_pos[1],
                    ap_core.eskf.x[0],ap_core.eskf.x[1],ap_core.eskf.x[2],
                    ap_core.eskf.x[6],ap_core.eskf.x[7],
                    ap_out.k_hat,ap_out.d_standoff_m,ap_out.speed_capped_by_tw,
                    ap_out.sigma_lat_m,ap_out.sigma_z_m,
                    msp.mission_impact_peak_g,msp.mission_forward_decel_peak_g,
                    ap_out.impact_speed_est_m_s,
                    ap_core.impact_count,ap_core.miss_count,ap_core.total_turtle_flips,
                    (unsigned)ap_core.cfg.flight_test_level,
                    detection.valid,aligned_uv[0],aligned_uv[1],z_est,
                    detection.green_valid,detection.green_cx,detection.green_cy,
                    rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],rc_output_active);
                if (length>0 && length<(int)sizeof(record)) {
                    flight_recorder_submit(&recorder,record);
                    if (now-last_hold_trace_ms>=28) {
                        flight_recorder_submit(&hold_trace,record);
                        last_hold_trace_ms=now;
                    }
                } else ++recorder.dropped;
            } else if (in_flight) {
                const Mtf02Sample *flow=&hold_prefilter.matched_flow;
                char record[FLIGHT_RECORD_BYTES];
                int length=snprintf(record,sizeof(record),
                    "{\"event\":\"hold_diag\",\"boot_id\":\"%s\",\"pid\":%ld,"
                    "\"t_ms\":%llu,\"active\":%d,\"output\":%d,"
                    "\"flow_t_ms\":%lld,\"flow_dt_us\":%llu,\"flow_delay_ms\":%u,"
                    "\"gyro_end_ms\":%.3f,\"raw\":[%d,%d],"
                    "\"flow_rad\":[%.4f,%.4f],\"gyro_avg\":[%.4f,%.4f],"
                    "\"gyro_t_ms\":%lld,\"gyro\":[%.4f,%.4f,%.4f],\"att\":[%.1f,%.1f,%.1f],"
                    "\"flow_v\":[%.4f,%.4f],\"hold_v\":[%.4f,%.4f],"
                    "\"used_t_ms\":%lld,\"used_gyro\":[%.4f,%.4f],"
                    "\"target_deg\":[%.3f,%.3f],\"rate_cmd\":[%.4f,%.4f,%.4f],"
                    "\"rc\":[%u,%u,%u,%u],\"limited\":%d,\"pair_rejected\":%u,\"rp_damping\":%.3f,"
                    "\"gyro_sample_t_ms\":%.3f,\"att_sample_t_ms\":%.3f,"
                    "\"snapshot_fc_us\":%u,\"snapshot_rtt_ms\":%u,"
                    "\"sent_rates\":[%.4f,%.4f,%.4f],\"horizontal\":%d,"
                    "\"pos\":[%.4f,%.4f],\"trim\":[%.4f,%.4f],"
                    "\"control_att\":[%.3f,%.3f],\"att_predict_ms\":%.3f}\n",
                    boot_id,(long)getpid(),(unsigned long long)(now-started),position_hold_command,rc_output_active,
                    flow->received_ms?(long long)flow->received_ms-(long long)started:-1LL,
                    (unsigned long long)flow->flow_delta_us,(unsigned)POSITION_HOLD_FLOW_DELAY_MS,
                    flow->received_ms?(flow->received_us?flow->received_us*.001:(double)flow->received_ms)-
                        (double)started-POSITION_HOLD_FLOW_DELAY_MS:-1.0,
                    flow->flow_x,flow->flow_y,
                    flow->flow_rate_x_rad_s,flow->flow_rate_y_rad_s,
                    hold_prefilter.matched_gyro_rad_s[0],hold_prefilter.matched_gyro_rad_s[1],
                    msp.last_imu_ms?(long long)msp.last_imu_ms-(long long)started:-1LL,
                    msp.rates_rad_s[0],msp.rates_rad_s[1],msp.rates_rad_s[2],
                    msp.roll_deg,msp.pitch_deg,msp.yaw_deg,
                    hold_prefilter.matched_velocity_m_s[0],hold_prefilter.matched_velocity_m_s[1],
                    position_hold.velocity_north_m_s,position_hold.velocity_east_m_s,
                    position_hold.flow_used_ms?(long long)position_hold.flow_used_ms-(long long)started:-1LL,
                    position_hold.flow_gyro_rad_s[0],position_hold.flow_gyro_rad_s[1],
                    position_hold.target_tilt_rad[0]*57.2957795f,position_hold.target_tilt_rad[1]*57.2957795f,
                    position_hold.requested_rates_rad_s[0],position_hold.requested_rates_rad_s[1],
                    position_hold.requested_rates_rad_s[2],rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],
                    safety.limited,hold_prefilter.flow_pair_rejected,position_hold.rp_gyro_damping,
                    msp_gyro_sample_ms(&msp)-(double)started,msp_attitude_sample_ms(&msp)-(double)started,
                    msp.snapshot_fc_us,msp.snapshot_rtt_ms,
                    sent_action[1]*FLIGHT_MAX_RATE_RAD_S,sent_action[2]*FLIGHT_MAX_RATE_RAD_S,
                    sent_action[3]*FLIGHT_MAX_RATE_RAD_S,(int)position_hold.horizontal_mode,
                    position_hold.position_north_m,position_hold.position_east_m,
                    position_hold.integral_north_m_s2,position_hold.integral_east_m_s2,
                    position_hold.control_attitude_deg[0],position_hold.control_attitude_deg[1],
                    position_hold.attitude_prediction_ms);
                if (length>0 && length<(int)sizeof(record)) flight_recorder_submit(&recorder,record);
                else ++recorder.dropped;
            }
        }

        /* A separate nonblocking tmpfs trace preserves earlier short flights
         * without increasing the tiny /userdata partition or doing control-
         * thread file I/O. Storage failure only drops diagnostic records. */
        if (position_hold.active && msp_mode_active(&msp,0) && now-last_hold_trace_ms>=28) {
            const Mtf02Sample *flow=&hold_prefilter.matched_flow;
            char record[FLIGHT_RECORD_BYTES];
            int length=snprintf(record,sizeof(record),
                "{\"event\":\"hold_control\",\"boot_id\":\"%s\",\"pid\":%ld,\"t_ms\":%llu,"
                "\"mode\":%d,\"horizontal\":%d,\"reason\":\"%s\",\"h_reason\":\"%s\","
                "\"range\":%u,\"quality\":[%u,%u],\"raw\":[%d,%d],\"dt_us\":%llu,"
                "\"flow_t\":%lld,\"range_t\":%lld,\"gyro_t\":%.3f,\"att_t\":%.3f,"
                "\"sensor\":[%d,%u,%u,%d,%d],\"sensor_valid\":[%d,%d],"
                "\"sensor_t\":[%lld,%lld],"
                "\"pos\":[%.4f,%.4f],\"vel\":[%.4f,%.4f],\"trim\":[%.4f,%.4f],"
                "\"target\":[%.3f,%.3f],\"att\":[%.3f,%.3f],\"predict_ms\":%.2f,"
                "\"tx\":%u,\"output\":%d,\"limited\":%d}\n",
                boot_id,(long)getpid(),(unsigned long long)(now-started),(int)position_hold.mode,
                (int)position_hold.horizontal_mode,position_hold.reason?position_hold.reason:"none",
                position_hold.horizontal_reason?position_hold.horizontal_reason:"none",
                (unsigned)flow->distance_mm,(unsigned)flow->range_quality,(unsigned)flow->flow_quality,
                flow->flow_x,flow->flow_y,(unsigned long long)flow->flow_delta_us,
                flow->received_ms?(long long)flow->received_ms-(long long)started:-1LL,
                flow->range_received_ms?(long long)flow->range_received_ms-(long long)started:-1LL,
                msp_gyro_sample_ms(&msp)-(double)started,msp_attitude_sample_ms(&msp)-(double)started,
                mtf_sample.distance_mm,(unsigned)mtf_sample.range_quality,(unsigned)mtf_sample.flow_quality,
                mtf_sample.flow_x,mtf_sample.flow_y,mtf_sample.range_valid,mtf_sample.valid,
                mtf_sample.range_received_ms?(long long)mtf_sample.range_received_ms-(long long)started:-1LL,
                mtf_sample.received_ms?(long long)mtf_sample.received_ms-(long long)started:-1LL,
                position_hold.position_north_m,position_hold.position_east_m,
                position_hold.velocity_north_m_s,position_hold.velocity_east_m_s,
                position_hold.integral_north_m_s2,position_hold.integral_east_m_s2,
                position_hold.target_tilt_rad[0]*57.2957795f,position_hold.target_tilt_rad[1]*57.2957795f,
                position_hold.control_attitude_deg[0],position_hold.control_attitude_deg[1],
                position_hold.attitude_prediction_ms,rc_tx_count,rc_output_active,safety.limited);
            if (length>0 && length<(int)sizeof(record)) flight_recorder_submit(&hold_trace,record);
            else ++hold_trace.dropped;
            last_hold_trace_ms=now;
        }

        if ((new_frame && frame_number % (unsigned)opt.log_every == 0) || opt.input_path ||
            !last_logged_state || strcmp(last_logged_state,control_state)) {
            log = rotate_log(log, opt.log_path);
            if (!log) break;
            fprintf(log,
                "{\"t_ms\":%llu,\"frame\":%u,\"fps\":%.2f,\"shadow\":%s,"
                "\"control_state\":\"%s\",\"rc_tx_count\":%u,\"rc_tx_errors\":%u,"
                "\"valid\":%d,\"quad\":%d,\"cx\":%.2f,\"cy\":%.2f,"
                "\"box\":[%d,%d,%d,%d],\"area\":%d,\"fill\":%.3f,"
                "\"yellow\":%.3f,\"contrast\":%.1f,\"uv\":[%.4f,%.4f],"
                "\"sensor_uv\":[%.4f,%.4f],\"camera_sensor_roll_deg\":%d,"
                "\"lamp_pair\":%d,\"lamp_px\":%.2f,"
                "\"z\":%.3f,\"camera_geometry_valid\":%d,\"camera_model_loaded\":%d,\"camera_calibrated\":%d,"
                "\"att\":[%.1f,%.1f,%.1f],\"msp_age_ms\":%llu,"
                "\"action\":[%.5f,%.5f,%.5f,%.5f],"
                 "\"proposed\":[%.4f,%.4f,%.4f,%.4f],"
                 "\"frame_processing_ms\":%.3f,\"capture_timestamp_us\":%llu,"
                 "\"capture_timestamp_monotonic\":%d,\"rc_tx_us\":%llu,"
                 "\"battery_volts\":%.3f,\"proposal_valid\":%d,"
                "\"proposal_rc\":[%u,%u,%u,%u],\"proposal_thrust_in_support\":%d,"
                "\"target_loss_ms\":%lld,\"target_coasting\":%d,"
                "\"armed\":%d,\"override_active\":%d,\"angle_active\":%d,\"fc_failsafe\":%d,"
                "\"sent_rc\":[%u,%u,%u,%u,%u,%u,%u,%u],"
                "\"safety_version\":1,\"safety_limited\":%d,\"alignment_valid\":%d,"
                "\"aligned_uv\":[%.5f,%.5f],\"aligned_gravity\":[%.5f,%.5f,%.5f],"
                "\"gyro\":[%.4f,%.4f,%.4f],\"gyro_age_ms\":%llu,"
                "\"rc_output_active\":%d,\"rc_release_latched\":%d,"
                "\"safe_action\":[%.5f,%.5f,%.5f,%.5f],\"loss_latched\":%d,"
                "\"hold_reason\":\"%s\",\"horizontal\":%d,\"h_reason\":\"%s\","
                "\"hold_pos\":[%.4f,%.4f],\"hold_v\":[%.4f,%.4f],\"hold_trim\":[%.4f,%.4f]}\n",
                (unsigned long long)(now - started), frame_number, fps,
                opt.output_mode==OUTPUT_SHADOW?"true":"false",
                control_state,rc_tx_count,rc_tx_errors,
                detection.valid, detection.quad_ok, detection.cx, detection.cy,
                detection.x0, detection.y0, detection.x1, detection.y1,
                detection.area, detection.fill, detection.yellow_ratio,
                detection.contrast, uv[0], uv[1],sensor_uv[0],sensor_uv[1],CAMERA_SENSOR_ROLL_DEG,
                detection.lamp_pair, detection.lamp_length_px, z_est,
                camera_geometry_valid,camera_model_loaded,camera_calibrated,
                msp.roll_deg, msp.pitch_deg, msp.yaw_deg,
                (unsigned long long)(msp.last_attitude_ms ? now - msp.last_attitude_ms : 0),
                action[0], action[1], action[2], action[3],
                command[0], command[1], command[2], command[3],frame_processing_ms,
                (unsigned long long)(have_capture?camera_result.timestamp_us:0),
                have_capture?camera_result.timestamp_monotonic:0,(unsigned long long)last_rc_tx_us,
                msp.battery_volts,proposal_valid,proposal_rc[0],proposal_rc[1],proposal_rc[2],proposal_rc[3],
                proposal_thrust_support,target_guard_loss_ms(&target_guard,now),
                target_guard_coasting(&target_guard),msp_mode_active(&msp,0),msp_mode_active(&msp,50),
                msp_mode_active(&msp,1),msp_failsafe_active(&msp),
                rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],rc_sent[4],rc_sent[5],rc_sent[6],rc_sent[7],
                safety.limited,alignment_valid,aligned_uv[0],aligned_uv[1],aligned_gravity[0],aligned_gravity[1],aligned_gravity[2],
                rates[0],rates[1],rates[2],(unsigned long long)(now-msp.last_imu_ms),
                rc_output_active,handoff.released,
                safe_action[0],safe_action[1],safe_action[2],safe_action[3],target_guard.loss_latched,
                position_hold.reason?position_hold.reason:"none",(int)position_hold.horizontal_mode,
                position_hold.horizontal_reason?position_hold.horizontal_reason:"none",
                position_hold.position_north_m,position_hold.position_east_m,
                position_hold.velocity_north_m_s,position_hold.velocity_east_m_s,
                position_hold.integral_north_m_s2,position_hold.integral_east_m_s2);
            last_logged_state=control_state;
        }

        if (now - last_status_ms >= 1000) {
            flight_recorder_check(&recorder);
            flight_recorder_check(&hold_trace);
            now=monotonic_ms();
            char status_temp[512];
            FILE *health=NULL;
            if(opt.status_path && *opt.status_path &&
               snprintf(status_temp,sizeof(status_temp),"%s.new",opt.status_path)<(int)sizeof(status_temp))
                health=write_status(status_temp, now - started, frame_number, fps, &detection,
                         &msp, output_name, output_enabled);
            if (health) fprintf(health,"flight_recorder_active=%d\nflight_recorder_submitted=%u\nflight_recorder_dropped=%u\n"
                                "camera_sensor_roll_deg=%d\npolicy_u=%.6f\npolicy_v=%.6f\nviewer_publisher_active=%d\n"
                                "policy_nice=%d\nrt_sched_active=%d\nrt_sched_prio=%d\n",
                                recorder.fd>=0,recorder.submitted,recorder.dropped,CAMERA_SENSOR_ROLL_DEG,uv[0],uv[1],viewer.shared!=NULL,
                                getpriority(PRIO_PROCESS,0),rt_sched_active,rt_sched_prio);
            if(health){
                fprintf(health,"rc_output_active=%d\nrc_release_latched=%d\n",rc_output_active,handoff.released);
                fprintf(health,"output_initialization_version=2\noutput_recovered=%d\nrc_sent_valid=%d\n",
                        output_recovered,rc_tx_count>0);
                fprintf(health,"control_state=%s\ngyro_valid=%d\ngyro_age_ms=%llu\n"
                        "override_active=%d\nangle_active=%d\nfc_failsafe=%d\n"
                        "rc_tx_count=%u\nrc_tx_errors=%u\nrc_tx_hz=%.1f\n"
                        "rc_ack_count=%u\nrc_ack_hz=%.1f\nmodes_age_ms=%llu\nattitude_age_ms=%llu\n"
                        "sent_rc=%u,%u,%u,%u,%u,%u,%u,%u\n",
                        control_state,msp.imu_valid,
                        (unsigned long long)(msp.last_imu_ms?now-msp.last_imu_ms:0),
                        msp_mode_active(&msp,50),msp_mode_active(&msp,1),msp_failsafe_active(&msp),
                        rc_tx_count,rc_tx_errors,now>started?1000.0f*rc_tx_count/(now-started):0.0f,
                        msp.rc_ack_count,now>started?1000.0f*msp.rc_ack_count/(now-started):0.0f,
                        (unsigned long long)(msp.last_modes_ms?now-msp.last_modes_ms:0),
                        (unsigned long long)(msp.last_attitude_ms?now-msp.last_attitude_ms:0),
                        rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],rc_sent[4],rc_sent[5],rc_sent[6],rc_sent[7]);
                fprintf(health,"camera_width=%d\ncamera_height=%d\n",VISION_WIDTH,VISION_HEIGHT);
                fprintf(health,"attitude_rx_count=%u\ngyro_rx_count=%u\nattitude_rx_hz=%.2f\ngyro_rx_hz=%.2f\n",
                        msp.attitude_count,msp.imu_count,now>started?1000.0f*msp.attitude_count/(now-started):0,
                        now>started?1000.0f*msp.imu_count/(now-started):0);
                fprintf(health,"fc_telemetry_interface=%s\nfc_atomic_snapshot=%d\n"
                        "bf_attitude_timeouts=%u\nbf_imu_timeouts=%u\nbf_rejected=%u\n"
                        "bf_multiple_timeouts=%u\n"
                        "arming_disabled_flags=%u\nbf_rates_type=%u\n",
                        msp_is_betaflight(&msp)?(msp.bf_custom_snapshot?"betaflight_snapshot_v2":"betaflight_snapshot_v2_unavailable"):"inav_snapshot_v2",
                        (!msp_is_betaflight(&msp) || msp.bf_custom_snapshot),msp.bf_att_timeouts,msp.bf_imu_timeouts,
                        msp.bf_rejected,msp.bf_multi_timeouts,msp.arming_disabled_flags,msp.bf_rates_type);
                fprintf(health,"snapshot_active=%d\nsnapshot_count=%u\nsnapshot_rejected=%u\nsnapshot_resets=%u\nsnapshot_rtt_ms=%u\n"
                        "snapshot_fc_us=%u\nsnapshot_attitude_age_us=%u\nsnapshot_gyro_age_us=%u\n",
                        msp.last_snapshot_ms && now-msp.last_snapshot_ms<200,msp.snapshot_count,msp.snapshot_rejected,
                        msp.snapshot_resets,msp.snapshot_rtt_ms,msp.snapshot_fc_us,msp.snapshot_attitude_age_us,msp.snapshot_gyro_age_us);
                fprintf(health,"telemetry_timing_version=1\nsnapshot_sample_ms=%.3f\nattitude_sample_ms=%.3f\ngyro_sample_ms=%.3f\n"
                        "snapshot_clock_adjustments=%u\nsnapshot_clock_shift_ms=%.3f\n",
                        msp.snapshot_sample_ms,msp.attitude_sample_ms,msp.gyro_sample_ms,
                        msp.snapshot_clock_adjustments,msp.snapshot_clock_shift_ms);
                fprintf(health,"feedback_requested_hz=%d\nsnapshot_protocol_version=%d\nsnapshot_required=1\n"
                        "snapshot_requests=%u\nsnapshot_timeouts=%u\nfeedback_missed_deadlines=%u\n"
                        "feedback_max_lateness_us=%u\nfeedback_tx_errors=%u\nfeedback_io_errors=%u\n",
                        FC_FEEDBACK_HZ,msp_is_betaflight(&msp) && !msp.bf_custom_snapshot?0:2,msp.snapshot_requests,msp.snapshot_timeouts,link_stats.missed_deadlines,
                        link_stats.max_lateness_us,link_stats.tx_errors,link_stats.io_errors);
                fprintf(health,"safety_version=1\nsafety_limited=%d\nalignment_valid=%d\ntarget_loss_recovery_ms=%d\ntarget_loss_latched=%d\n"
                        "aligned_u=%.6f\naligned_v=%.6f\nsafe_action=%.6f,%.6f,%.6f,%.6f\n",
                        safety.limited,alignment_valid,TARGET_LOSS_RECOVERY_MS,target_guard.loss_latched,
                        aligned_uv[0],aligned_uv[1],safe_action[0],safe_action[1],safe_action[2],safe_action[3]);
                fprintf(health,"target_loss_ms=%lld\ntarget_coasting=%d\ntarget_loss_grace_ms=%d\n",
                        target_guard_loss_ms(&target_guard,now),target_guard_coasting(&target_guard),TARGET_LOSS_GRACE_MS);
                fprintf(health,"mtf_device=%s\nmtf_protocol=MSPv2-0x1F01-0x1F02\nmtf_open=%d\n"
                        "mtf_frames=%u\nmtf_checksum_errors=%u\nmtf_malformed_frames=%u\n"
                        "mtf_ignored_frames=%u\nmtf_rx_bytes=%u\nmtf_io_errors=%u\n"
                        "mtf_valid=%d\nmtf_age_ms=%llu\nmtf_distance_mm=%d\n"
                        "mtf_flow_x=%d\nmtf_flow_y=%d\nmtf_flow_quality=%u\nmtf_range_quality=%u\n"
                        "position_hold_active=%d\nposition_hold_failed=%d\nposition_hold_loss_delay_ms=%d\n"
                        "position_hold_alignment=%u\nposition_hold_rotation_deg=%.1f\nposition_hold_position_m=%.3f,%.3f\n"
                        "position_hold_velocity_m_s=%.3f,%.3f\nposition_hold_throttle_rc=%u\n",
                        opt.mtf_device,have_mtf && mtf.fd>=0,mtf.frames,mtf.checksum_errors,mtf.malformed_frames,
                        mtf.ignored_frames,mtf.rx_bytes,mtf.io_errors,mtf_sample.valid,
                        (unsigned long long)(mtf_sample.received_ms && now>=mtf_sample.received_ms?
                            now-mtf_sample.received_ms:0),mtf_sample.distance_mm,mtf_sample.flow_x,
                        mtf_sample.flow_y,mtf_sample.flow_quality,mtf_sample.range_quality,
                        position_hold_command,position_hold_failed,POSITION_HOLD_ENGAGE_DELAY_MS,
                        opt.mtf_alignment,opt.mtf_rotation_deg,position_hold.position_north_m,position_hold.position_east_m,
                        position_hold.velocity_north_m_s,position_hold.velocity_east_m_s,
                        last_sent_rc[valid_primary_map(&msp)?msp.rc_map[3]:3]);
                fprintf(health,"position_hold_ready=%d\nposition_hold_height_target_m=%.3f\n"
                        "position_hold_height_m=%.3f\nposition_hold_vertical_speed_m_s=%.3f\n"
                        "position_hold_thrust_n=%.3f\nposition_hold_yaw_target_deg=%.2f\n",
                        hold_sensor_ready,position_hold.height_target_m,position_hold.height_m,
                        position_hold.vertical_speed_m_s,position_hold.thrust_n,position_hold.yaw_hold_deg);
                fprintf(health,"position_hold_version=14\nposition_hold_mode=%s\nposition_hold_reason=%s\n"
                        "position_hold_hover_bias_m_s2=%.3f\nposition_hold_learned_hover_bias_m_s2=%.3f\n"
                        "position_hold_trim_m_s2=%.3f,%.3f\n"
                        "position_hold_thrust_limited=%d\nposition_hold_horizontal_latched=%d\n"
                        "position_hold_awaiting_flow=%d\nposition_hold_range_fault=%d\n"
                        "position_hold_ground_m=%.3f\nposition_hold_accel_bias_m_s2=%.3f\n"
                        "position_hold_rejected_ranges=%u\nposition_hold_terrain_changes=%u\n"
                        "accel_valid=%d\naccel_count=%u\naccel_rejected=%u\naccel_timeouts=%u\n"
                        "accel_age_ms=%llu\naccel_up_m_s2=%.3f\n",
                        position_hold_mode_name(&position_hold),position_hold.reason?position_hold.reason:"none",
                        position_hold.vertical_integral,hold_prefilter.learned_hover_bias_m_s2,
                        position_hold.integral_north_m_s2,position_hold.integral_east_m_s2,
                        position_hold.thrust_limited,position_hold.horizontal_latched,
                        position_hold.awaiting_flow_entry,position_hold.range_fault,
                        position_hold.vertical.ground_m,position_hold.vertical.accel_bias_m_s2,
                        position_hold.vertical.rejected_ranges,position_hold.vertical.terrain_changes,
                        msp.accel_valid,msp.accel_count,msp.accel_rejected,msp.accel_timeouts,
                        (unsigned long long)(msp.last_accel_ms && now>=msp.last_accel_ms?now-msp.last_accel_ms:0),
                        msp.accel_up_m_s2);
                fprintf(health,"position_hold_horizontal_mode=%d\nposition_hold_horizontal_reason=%s\n"
                        "position_hold_control_attitude_deg=%.3f,%.3f\nposition_hold_attitude_prediction_ms=%.3f\n"
                        "hold_trace_active=%d\nhold_trace_submitted=%u\nhold_trace_dropped=%u\n"
                        "hold_trace_bytes=%u\nposition_hold_flow_failure_action=hover\nposition_hold_flow_failure_ms=0\n"
                        "position_hold_horizontal_unavailable_ms=%llu\n",
                        (int)position_hold.horizontal_mode,
                        position_hold.horizontal_reason?position_hold.horizontal_reason:"none",
                        position_hold.control_attitude_deg[0],position_hold.control_attitude_deg[1],
                        position_hold.attitude_prediction_ms,hold_trace.fd>=0,hold_trace.submitted,
                        hold_trace.dropped,(unsigned)HOLD_TRACE_BYTES,
                        (unsigned long long)(position_hold.horizontal_unavailable_since_ms &&
                            now>=position_hold.horizontal_unavailable_since_ms ?
                            now-position_hold.horizontal_unavailable_since_ms:0));
                fprintf(health,"position_hold_height_grace_ms=%u\n"
                        "position_hold_height_guard=%d\nposition_hold_guard_vertical_force_n=%.3f\n",
                        (unsigned)POSITION_HOLD_HEIGHT_GRACE_MS,
                        position_hold.range_bad_since_ms!=0 || position_hold.range_fault,
                        position_hold.recovery_thrust_n);
                fprintf(health,"position_hold_landing_active=%d\nposition_hold_landed=%d\n"
                        "position_hold_landing_elapsed_ms=%llu\n",
                        position_hold.landing_active,position_hold.landed,
                        (unsigned long long)(position_hold.landing_active && now>=position_hold.landing_started_ms ?
                            now-position_hold.landing_started_ms:0));
                if (opt.mission_mode) {
                    fprintf(health,"mission_mode=1\nmission_state=%s\nmission_reason=%s\n"
                            "mission_fc_mode=%u\nmission_fc_flags=%u\nmission_supported=%d\n"
                            "mission_impact_peak_g=%.3f\nmission_forward_decel_peak_g=%.3f\n"
                            "mission_hits=%u\nmission_misses=%u\nmission_turtles=%u\n"
                            "mission_height_m=%.3f\nmission_battery_filtered_v=%.3f\n"
                            "d_standoff_m=%.3f\nspeed_capped_by_tw=%d\nk_hat=%.3f\n"
                            "sigma_lat_m=%.4f\nsigma_z_m=%.4f\nflight_test_level=%s\n"
                            "restrike_style=%s\npendulum_commits=%u\n"
                            "green_valid=%d\ngreen_px=%.1f,%.1f\ngreen_area=%d\n",
                            autopilot_state_name(ap_core.state),
                            ap_core.reason ? ap_core.reason : "none",
                            (unsigned)ap_out.fc_mode, (unsigned)msp.mission_fc_flags,
                            msp.mission_supported, msp.mission_impact_peak_g,
                            msp.mission_forward_decel_peak_g, ap_core.impact_count,
                            ap_core.miss_count, ap_core.total_turtle_flips,
                            ap_core.eskf.z_arena_m, ap_core.battery_filtered_v,
                            ap_out.d_standoff_m, ap_out.speed_capped_by_tw, ap_out.k_hat,
                            ap_out.sigma_lat_m, ap_out.sigma_z_m,
                            autopilot_flight_test_level_name(ap_core.cfg.flight_test_level),
                            autopilot_restrike_style_name(ap_core.cfg.restrike_style),
                            ap_core.pendulum_commits,
                            detection.green_valid, detection.green_cx, detection.green_cy, detection.green_area);
                }
                fprintf(health,"hold_diag_hz=%.1f\nflight_log_path=%s\nflight_log_bytes=%u\n"
                        "position_hold_flow_delay_ms=%u\nposition_hold_flow_pair_rejected=%u\n"
                        "position_hold_flow_used_age_ms=%lld\nposition_hold_rp_gyro_damping=%.3f\n"
                        "position_hold_rp_gyro_damping_min=%.2f\nposition_hold_rp_gyro_damping_max=%.2f\n"
                        "position_hold_osc_lag_idx=%.3f\nposition_hold_leso_dist_m_s2=%.3f,%.3f\n",
                        opt.rc_hz,opt.flight_log_path?opt.flight_log_path:"none",
                        (unsigned)opt.flight_log_bytes,(unsigned)POSITION_HOLD_FLOW_DELAY_MS,
                        hold_prefilter.flow_pair_rejected,position_hold.flow_used_ms?
                        (long long)now-(long long)position_hold.flow_used_ms:-1LL,
                        position_hold.rp_gyro_damping,POSITION_HOLD_RP_GYRO_DAMPING_MIN,
                        POSITION_HOLD_RP_GYRO_DAMPING_MAX,
                        position_hold.osc_lag_idx,
                        position_hold.leso_dist_m_s2[0],position_hold.leso_dist_m_s2[1]);
                fprintf(health,"mtf_range_frames=%u\nmtf_flow_frames=%u\nmtf_flow_delta_ms=%llu\n"
                        "mtf_range_age_ms=%llu\n"
                        "mtf_flow_scale=%.4f\nmtf_flow_rate_rad_s=%.5f,%.5f\n",
                        mtf.range_frames,mtf.flow_frames,(unsigned long long)mtf_sample.flow_delta_ms,
                        (unsigned long long)(mtf_sample.range_received_ms && now>=mtf_sample.range_received_ms ?
                            now-mtf_sample.range_received_ms:0),
                        mtf.flow_scale,mtf_sample.flow_rate_x_rad_s,mtf_sample.flow_rate_y_rad_s);
                {
                    const char *mapping=flight_mapping_block_reason(&msp,now);
                    uint64_t clock_us=monotonic_us();
                    fprintf(health,"policy_id=%s\npolicy_input_dim=%d\n"
                            "mass_kg=%.3f\ncamera_tilt_deg=%.1f\npolicy_valid=%d\nhistory_resets=%u\n"
                            "battery_volts=%.3f\nbattery_cells=%d\nbattery_age_ms=%llu\n"
                            "mapping_state=%s\nrc_expo=%u\nyaw_expo=%u\n"
                            "rates=%u,%u,%u\ndeadband=%u\nyaw_deadband=%u\n"
                            "rate_dynamics=%u,%u,%u,%u,%u,%u\n"
                            "frame_processing_ms=%.3f\nframe_processing_max_ms=%.3f\n"
                            "capture_timestamp_monotonic=%d\ncapture_age_ms=%.3f\n"
                            "rc_tx_age_ms=%.3f\nrc_ack_age_ms=%llu\n",
                            policy_identity(),policy_observation_dim(),FLIGHT_MASS_KG,CAMERA_TILT_DEG,policy_valid,flight_policy.resets,
                            msp.battery_volts,msp.battery_cells,
                            (unsigned long long)(msp.battery_valid?now-msp.last_battery_ms:0),
                            mapping?mapping:"ready",msp.rc_expo,msp.yaw_expo,
                            msp.rates[0],msp.rates[1],msp.rates[2],msp.deadband,msp.yaw_deadband,
                            msp.rate_dynamics[0],msp.rate_dynamics[1],msp.rate_dynamics[2],
                            msp.rate_dynamics[3],msp.rate_dynamics[4],msp.rate_dynamics[5],
                            frame_processing_ms,frame_processing_max_ms,
                            have_capture?camera_result.timestamp_monotonic:0,
                            have_capture && camera_result.timestamp_monotonic && clock_us>=camera_result.timestamp_us?
                                (clock_us-camera_result.timestamp_us)/1000.0:-1.0,
                            last_rc_tx_us?(clock_us-last_rc_tx_us)/1000.0:-1.0,
                            (unsigned long long)(msp.last_rc_ack_ms?now-msp.last_rc_ack_ms:0));
                    fprintf(health,"raw_conversion_ms=%.3f\nvision_detection_ms=%.3f\nvision_detection_max_ms=%.3f\n",
                            raw_conversion_ms,vision_detection_ms,vision_detection_max_ms);
                    fprintf(health,"control_timing_version=2\ncamera_fault_latched=%d\ncamera_async=%d\ncontrol_ticks=%llu\n"
                            "control_hz=%.2f\ncontrol_processing_ms=%.3f\ncontrol_missed=%llu\n"
                            "control_max_gap_ms=%.3f\ncontrol_max_lateness_ms=%.3f\n",
                            camera_fault_latched,camera_worker.started,(unsigned long long)control_clock.ticks,
                            now>started?1000.0*control_clock.ticks/(now-started):0.0,control_processing_ms,
                            (unsigned long long)control_clock.missed,control_clock.max_gap_us*.001,
                            control_clock.max_lateness_us*.001);
                    fprintf(health,"armed=%d\nproposal_valid=%d\nproposal_rc=%u,%u,%u,%u\n"
                            "proposal_thrust_in_support=%d\n",
                            msp_mode_active(&msp,0),proposal_valid,proposal_rc[0],proposal_rc[1],
                            proposal_rc[2],proposal_rc[3],proposal_thrust_support);
                }
                fprintf(health,"pixel_format=%s\ncamera_calibrated=%d\npolicy_count=%u\npolicy_hz=%.1f\n"
                        "capture_sequence=%u\ncapture_dropped=%u\npolicy_requested_hz=%.1f\nrc_requested_hz=%.1f\n",
                        opt.raw10?"raw10":"nv12",camera_calibrated,policy_count,
                        now>started?1000.0f*policy_count/(now-started):0.0f,
                        have_capture?camera_result.sequence:0,have_capture?camera_result.dropped:0,
                        opt.policy_hz,opt.rc_hz);
                fprintf(health,"camera_model_loaded=%d\ncamera_model_stage=%s\ncamera_geometry_valid=%d\ncamera_range_m=%.6f\n",
                        camera_model_loaded,camera_model_loaded?"bench":"default",camera_geometry_valid,
                        camera_geometry_valid?z_est:0.0f);
                fprintf(health,"target_point_only=%d\ncamera_range_source=%s\n",
                        detection.lamp_pair==VISION_POINT_PAIR,!camera_geometry_valid?"unavailable":
                        detection.lamp_pair==VISION_POINT_PAIR?"board_width_coarse":"lamp_length");
                fprintf(health,"led_mode=%s\nled_act_ok=%d\nled_user_ok=%d\n",
                        led_status_mode_name(led_status.mode),
                        led_status.act_fd >= 0, led_status.user_fd >= 0);
                if(fclose(health)==0)rename(status_temp,opt.status_path);
            }
            last_status_ms = now;
        }
        if (opt.input_path) break;
        if (opt.frames > 0 && frame_number >= (unsigned)opt.frames) break;
    }

    camera_worker_stop(&camera_worker);
    if (have_mtf) mtf_link_stop(&mtf_link);
    if (have_capture) capture_close(&capture);
    if (have_link)fc_link_stop(&link,&msp);
    if (have_msp && output_enabled && !msp_is_betaflight(&msp)) {
        uint16_t semantic[4] = {1500, 1500, 1500, 1000};
        uint16_t raw[8];
        int i;
        for (i = 0; i < 4; ++i) raw[4 + i] = baseline_aux[i];
        raw[0] = raw[1] = raw[2] = raw[3] = 1500;
        map_primary_channels(&msp, semantic, raw);
        for (i = 0; i < 10; ++i) {
            msp_set_raw_rc(&msp, raw);
            usleep(4000);
        }
    }
    if (have_msp) msp_close(&msp);
    viewer_publisher_close(&viewer);
    flow_calib_publisher_close(&flow_pub);
    flight_recorder_stop(&recorder);
    flight_recorder_stop(&hold_trace);
    led_status_close(&led_status);
    if (log && log != stdout) fclose(log);
    return 0;
}
