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
#include "vision.h"
#include "control_guard.h"
#include "raw10.h"
#include "flight_control.h"
#include "flight_safety.h"
#include "camera_model.h"
#include "thrust_map.h"
#include "flight_recorder.h"
#include "viewer_ipc.h"
#include "mtf02.h"
#include "mtf_link.h"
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
    float takeoff_alt_m;
    float aim_alt_m;
    int has_aim_alt;
    int mission_profile;
    int has_mission_profile;
    float strike_speed_m_s;
    float cruise_speed_m_s;
    MissionWaypoint custom_waypoints[AUTOPILOT_MAX_WAYPOINTS];
    unsigned custom_waypoint_count;
    float retreat_speed_m_s;
    float low_battery_v;
    float impact_g;
    int max_turtle;
    int has_max_turtle;
    int target_color;
    int target_mode;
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
    memset(opt, 0, sizeof(*opt));
    opt->device = "/dev/video12";
    opt->uart = "/dev/ttyS4";
    opt->mtf_device = "/dev/ttyS3";
    opt->mtf_rotation_deg = 0.0f;
    opt->mtf_flow_scale = MTF02_CONFIGURED_FLOW_SCALE;
    opt->mtf_flow_delay_ms = MTF02_DEFAULT_FLOW_DELAY_MS;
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
    opt->fx=CAMERA_FX;
    opt->fy=CAMERA_FY;
    opt->cx=CAMERA_CX;
    opt->cy=CAMERA_CY;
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
        else if (!strcmp(argv[i], "--takeoff-alt") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->takeoff_alt_m) ||
                opt->takeoff_alt_m < 0.25f || opt->takeoff_alt_m > 3.0f) return -1;
        }
        else if (!strcmp(argv[i], "--aim-alt") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->aim_alt_m) ||
                opt->aim_alt_m < 0.0f ||
                (opt->aim_alt_m > 0.0f && opt->aim_alt_m < 0.30f) ||
                opt->aim_alt_m > 3.0f) return -1;
            opt->has_aim_alt = 1;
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
        else if (!strcmp(argv[i], "--waypoints") && i + 1 < argc) {
            const char *p = argv[++i];
            opt->custom_waypoint_count = 0;
            while (*p && opt->custom_waypoint_count < AUTOPILOT_MAX_WAYPOINTS) {
                float wx = 0.0f, wy = 0.0f, wz = 1.05f, wtol = 0.75f;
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
        else if (!strcmp(argv[i], "--retreat-speed") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->retreat_speed_m_s) ||
                opt->retreat_speed_m_s < 0.3f || opt->retreat_speed_m_s > 2.2f) return -1;
        }
        else if (!strcmp(argv[i], "--low-battery") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->low_battery_v) ||
                opt->low_battery_v < HARDWARE_LOW_BAT_ARG_MIN_V ||
                opt->low_battery_v > HARDWARE_LOW_BAT_ARG_MAX_V) return -1;
        }
        else if (!strcmp(argv[i], "--impact-g") && i + 1 < argc) {
            if (parse_camera_number(argv[++i], &opt->impact_g) ||
                opt->impact_g < 0.8f || opt->impact_g > 8.0f) return -1;
        }
        else if (!strcmp(argv[i], "--max-turtle") && i + 1 < argc) {
            char *end; unsigned long val = strtoul(argv[++i], &end, 10);
            if (*argv[i] == '-' || *end || val > 6) return -1;
            opt->max_turtle = (int)val;
            opt->has_max_turtle = 1;
        }
        else if (!strcmp(argv[i], "--target-color") && i + 1 < argc) {
            const char *col = argv[++i];
            if (!strcmp(col, "red") || !strcmp(col, "RED") || !strcmp(col, "0"))
                opt->target_color = VISION_COLOR_RED;
            else if (!strcmp(col, "blue") || !strcmp(col, "BLUE") || !strcmp(col, "1"))
                opt->target_color = VISION_COLOR_BLUE;
            else { fprintf(stderr, "invalid target color: %s\n", col); return -1; }
        }
        else if (!strcmp(argv[i], "--target-mode") && i + 1 < argc) {
            const char *tm = argv[++i];
            if (!strcmp(tm, "base") || !strcmp(tm, "BASE") || !strcmp(tm, "0"))
                opt->target_mode = AP_TARGET_BASE;
            else if (!strcmp(tm, "outpost") || !strcmp(tm, "OUTPOST") || !strcmp(tm, "1"))
                opt->target_mode = AP_TARGET_OUTPOST;
            else { fprintf(stderr, "invalid target mode: %s\n", tm); return -1; }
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
    FlightAlignment alignment={0};
    AutopilotCore ap_core={0};
    AutopilotOutput ap_out={0};
    LedStatus led_status={0};
    int mission_command=0;
    int rc_output_active=0;
    int have_mtf=0;
    float aligned_uv[2]={0,0},aligned_gravity[3]={0,0,-1},safe_action[4]={-1,0,0,0};
    int alignment_valid=0;
    CameraModel camera_model;
    int camera_model_loaded=0,camera_geometry_valid=0;
    FILE *log;
    uint64_t started, last_status_ms;
    double next_rc_us=0;
    uint64_t last_rc_tx_us=0;
    float frame_processing_ms=0,frame_processing_max_ms=0;
    float raw_conversion_ms=0,vision_detection_ms=0,vision_detection_max_ms=0;
    float control_processing_ms=0;
    float sent_action[4]={-1,0,0,0};
    int camera_calibrated;
    unsigned frame_number = 0;
    float fps = 0.0f;
    int have_capture = 0, have_msp = 0;
    int output_enabled = 0, output_recovered = 0;
    int rt_sched_active = 0, rt_sched_prio = 0;
    int dumped_invalid = 0;
    const char *block_reason="starting";
    const char *last_logged_state=NULL;
    const char *control_state="starting";
    FlightRecorder recorder;
    ViewerPublisher viewer;
    FlowCalibPublisher flow_pub;
    memset(&flow_pub, 0, sizeof(flow_pub));
    flow_pub.fd = -1;
    uint64_t last_flight_record_ms=0;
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
        AutopilotMissionProfile prof = opt.has_mission_profile
            ? (AutopilotMissionProfile)opt.mission_profile
            : AP_PROFILE_LOCAL_FLOOR;
        autopilot_apply_profile_defaults(&acfg, prof);
        if (opt.takeoff_alt_m > 0.0f)
            acfg.takeoff_altitude_m = opt.takeoff_alt_m;
        if (opt.has_aim_alt)
            acfg.aim_altitude_m = opt.aim_alt_m;
        if (opt.strike_speed_m_s > 0.0f)
            acfg.strike_speed_m_s = opt.strike_speed_m_s;
        if (opt.cruise_speed_m_s > 0.0f)
            acfg.cruise_speed_m_s = opt.cruise_speed_m_s;
        if (opt.retreat_speed_m_s > 0.0f)
            acfg.retreat_speed_m_s = opt.retreat_speed_m_s;
        if (opt.low_battery_v > 0.0f)
            acfg.low_battery_volts = opt.low_battery_v;
        if (opt.impact_g > 0.0f)
            acfg.impact_fwd_decel_g = opt.impact_g;
        if (opt.has_max_turtle)
            acfg.max_turtle_attempts = (unsigned)opt.max_turtle;
        acfg.target_color = opt.target_color;
        acfg.target_mode = opt.target_mode;
        if (opt.custom_waypoint_count > 0) {
            acfg.waypoint_count = opt.custom_waypoint_count;
            memcpy(acfg.waypoints, opt.custom_waypoints,
                   opt.custom_waypoint_count * sizeof(MissionWaypoint));
        }
        autopilot_core_reset(&ap_core, &acfg);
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
        fprintf(stderr,"target/lamp geometry differs from hardware config\n");return 2;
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
    memset(&msp, 0, sizeof(msp));
    msp.fd = -1;
    memset(&mtf, 0, sizeof(mtf));
    mtf.fd = -1;
    output_name = opt.output_mode == OUTPUT_POLICY ? "policy" :
                  (opt.output_mode == OUTPUT_NEUTRAL ? "neutral" : "shadow");

    /* Fork before opening hardware: the recorder owns only its socket/file. */
    if (flight_recorder_start_bounded(&recorder,opt.flight_log_path,opt.flight_log_bytes))
        perror("flight recorder start");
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
                 "\"rx_map\":[%u,%u,%u,%u],\"output_enabled\":%d,\"autopilot_version\":2}\n",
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
            if(camera_fault_latched) {memset(&detection,0,sizeof(detection));}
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
        }

        {
            int i;
            const float stopped[4]={-1.0f,0.0f,0.0f,0.0f};
            const float *requested_action;
            float mapped_action[4];
            uint16_t semantic[4] = {1500, 1500, 1500, 1000};
            uint64_t mission_now_ms = monotonic_ms();
            const int mission_holding_disarm =
                ap_core.state == AP_GROUND_TURTLE ||
                ap_core.state == AP_LANDED_DONE ||
                ap_core.state == AP_FAULT_DISARM;
            const uint8_t safe_fallback_mode = mission_holding_disarm ?
                DRONE_FC_MODE_HOLD_DISARM : DRONE_FC_MODE_NORMAL;
            float direct_thr_0_1 = 0.0f;
            float direct_rates_rad_s[3] = {0.0f, 0.0f, 0.0f};
            int use_direct_ctrl = 0;
            static int direct_ctrl_was_active = 0;
            const int fc_supports_direct =
                msp.mission_supported && (msp.mission_fc_flags & DRONE_MISSION_FLAG_DIRECT_SUPPORTED);
            mission_command = 0;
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
                         * momentary sag below min voltage never cuts RC mid-air. */
                        MspClient msp_map = msp;
                        if (!isfinite(msp_map.battery_volts) || msp_map.battery_volts < HARDWARE_VBAT_CLIP_LO)
                            msp_map.battery_volts = HARDWARE_VBAT_CLIP_LO;
                        if (fc_supports_direct &&
                            flight_map_direct(&msp_map, ap_out.action,
                                              &direct_thr_0_1, direct_rates_rad_s,
                                              mapped_action) == 0) {
                            /* Populate semantic[] shadow for viewer/telemetry visibility */
                            semantic[0] = (uint16_t)(1500 + (int)lroundf(mapped_action[1] * 500.0f));
                            semantic[1] = (uint16_t)(1500 + (int)lroundf(mapped_action[2] * 500.0f));
                            semantic[2] = (uint16_t)(1500 - (int)lroundf(mapped_action[3] * 500.0f));
                            semantic[3] = (uint16_t)(1000 + (int)lroundf(direct_thr_0_1 * 1000.0f));
                            memcpy(safe_action, ap_out.action, sizeof(safe_action));
                            use_direct_ctrl = 1;
                            mission_command = 1;
                            block_reason = NULL;
                        } else if (flight_map_action(&msp_map, ap_out.action, semantic, mapped_action) == 0) {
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
                if (have_link) fc_link_set_mission_mode(&link, 1, safe_fallback_mode);
                block_reason = mblock;
            }
            if (msp.rc_count >= 8)
                for (i = 0; i < 4; ++i) baseline_aux[i] = msp.rc[4 + i];
            for (i = 0; i < 4; ++i) rc_sent[4 + i] = baseline_aux[i];
            rc_sent[0] = 1500; rc_sent[1] = 1500; rc_sent[2] = 1500; rc_sent[3] = 1000;
            if (output_enabled) map_primary_channels(&msp, semantic, rc_sent);
            requested_action = mission_command ? mapped_action : stopped;
            rc_output_active = output_enabled && mission_command;
            if (!rc_output_active) {
                memcpy(sent_action, stopped, sizeof(sent_action));
                if (direct_ctrl_was_active && have_link) {
                    const float z_rates[3] = {0.0f, 0.0f, 0.0f};
                    (void)fc_link_send_direct_ctrl(&link, 0, 0.0f, z_rates);
                    direct_ctrl_was_active = 0;
                }
            }
            if (rc_output_active && ((camera_worker.started && opt.rc_hz >= opt.policy_hz) ||
                                     rate_due(monotonic_us(), &next_rc_us, opt.rc_hz))) {
                int tx_rc;
                if (use_direct_ctrl) {
                    tx_rc = fc_link_send_direct_ctrl(&link, 1, direct_thr_0_1, direct_rates_rad_s);
                    if (tx_rc == 0) direct_ctrl_was_active = 1;
                } else {
                    if (direct_ctrl_was_active) {
                        const float z_rates[3] = {0.0f, 0.0f, 0.0f};
                        (void)fc_link_send_direct_ctrl(&link, 0, 0.0f, z_rates);
                        direct_ctrl_was_active = 0;
                    }
                    tx_rc = fc_link_send_rc(&link, rc_sent);
                }
                if (tx_rc == 0) {
                    ++rc_tx_count;
                    memcpy(last_sent_rc, rc_sent, sizeof(last_sent_rc));
                    memcpy(sent_action, requested_action, sizeof(sent_action));
                    last_rc_tx_us = monotonic_us();
                } else ++rc_tx_errors;
            }
            memcpy(rc_sent, last_sent_rc, sizeof(rc_sent));
        }
        control_state = autopilot_state_name(ap_core.state);
        control_processing_ms=(monotonic_us()-frame_started_us)/1000.0f;
        frame_processing_ms=control_processing_ms+(have_capture?camera_result.processing_ms:0);
        if(frame_processing_ms>frame_processing_max_ms)frame_processing_max_ms=frame_processing_ms;

        now = monotonic_ms();
        if (led_status.initialized) {
            LedStatusMode lm = LED_MODE_NOT_READY;
            if (camera_fault_latched || ap_core.state == AP_FAULT_DISARM) {
                lm = LED_MODE_FAULT;
            } else if (ap_core.state == AP_LOW_BAT_LAND || ap_core.state == AP_GROUND_TURTLE) {
                lm = LED_MODE_WARNING_LAND;
            } else if (ap_core.state == AP_PREFLIGHT_CALIB) {
                lm = LED_MODE_PREFLIGHT_CALIB;
            } else if (rc_output_active) {
                int locked = (ap_core.eskf.target_locked ||
                              ap_core.state == AP_STANDOFF_ALIGN ||
                              ap_core.state == AP_COMMIT_STRIKE ||
                              ap_core.state == AP_TERMINAL_BALLISTIC ||
                              ap_core.state == AP_IMPACT_ARREST);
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
            char debug[2048];
            int length=snprintf(debug,sizeof(debug),
                "{\"mode\":\"%s\",\"t_ms\":%llu,\"fps\":%.2f,"
                "\"control_state\":\"%s\",\"reason\":\"%s\",\"output_enabled\":%d,\"geometry_valid\":%d,"
                "\"rc_output_active\":%d,"
                "\"armed\":%d,\"override\":%d,\"angle\":%d,\"failsafe\":%d,"
                "\"uv\":[%.5f,%.5f],\"sensor_uv\":[%.5f,%.5f],\"sensor_roll_deg\":%d,"
                "\"sensor_size\":[%d,%d],\"sensor_xy\":[%.3f,%.3f],"
                "\"range_m\":%.4f,\"range_source\":\"%s\","
                "\"att\":[%.1f,%.1f,%.1f],\"sent_rc\":[%u,%u,%u,%u],"
                "\"battery\":%.3f,\"capture_age_ms\":%.2f,\"attitude_age_ms\":%llu,\"gyro_age_ms\":%llu,"
                "\"rc_tx_count\":%u,\"rc_tx_errors\":%u,\"rc_ack_count\":%u,\"recorder_dropped\":%u,"
                "\"snapshot_active\":%d,\"snapshot_count\":%u,"
                "\"mtf_open\":%d,\"mtf_valid\":%d,\"mtf_age_ms\":%llu,\"mtf_distance_m\":%.3f,"
                "\"mtf_flow\":[%d,%d],\"mtf_quality\":%u,"
                "\"ap_z\":[%.2f,%.2f,%.2f],\"ap_hits\":%u,\"ap_dso\":%.2f,\"ap_khat\":%.3f,"
                "\"grn\":[%d,%.1f,%.1f,%d,%d,%d,%d,%d]}",
                output_name,(unsigned long long)(now-started),fps,control_state,
                ap_core.reason?ap_core.reason:(block_reason?block_reason:"none"),
                output_enabled,camera_geometry_valid,rc_output_active,
                msp_mode_active(&msp,0),msp_mode_active(&msp,50),
                msp_mode_active(&msp,1),msp_failsafe_active(&msp),uv[0],uv[1],sensor_uv[0],sensor_uv[1],
                CAMERA_SENSOR_ROLL_DEG,VISION_WIDTH,VISION_HEIGHT,detection.cx,detection.cy,
                z_est,!camera_geometry_valid?"unavailable":detection.lamp_pair==VISION_POINT_PAIR?
                    "board_width_coarse":"lamp_length",
                msp.roll_deg,msp.pitch_deg,msp.yaw_deg,
                rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],
                msp.battery_volts,have_capture && camera_result.timestamp_monotonic ?
                ((double)monotonic_us()-(double)camera_result.timestamp_us)/1000.0 : -1.0,
                (unsigned long long)(msp.last_attitude_ms?now-msp.last_attitude_ms:0),
                (unsigned long long)(msp.last_imu_ms?now-msp.last_imu_ms:0),
                rc_tx_count,rc_tx_errors,msp.rc_ack_count,recorder.dropped,
                msp.last_snapshot_ms && now-msp.last_snapshot_ms<200,msp.snapshot_count,
                have_mtf,mtf_sample.valid,(unsigned long long)(mtf_sample.received_ms && now>=mtf_sample.received_ms?
                    now-mtf_sample.received_ms:0),mtf_sample.distance_mm*0.001f,mtf_sample.flow_x,mtf_sample.flow_y,
                mtf_sample.flow_quality,
                ap_core.cfg.aim_altitude_m,ap_core.eskf.z_arena_m,ap_core.eskf.x[5],
                ap_core.impact_count,ap_out.d_standoff_m,ap_out.k_hat,
                detection.green_valid,detection.green_cx,detection.green_cy,detection.green_area,
                detection.green_x0,detection.green_y0,detection.green_x1,detection.green_y1);
            if(length>0 && length<(int)sizeof(debug))viewer_publish(&viewer,data,frame_number,&detection,debug);
        }
        if (opt.flight_log_path) {
            int in_flight=msp_mode_active(&msp,0) || ap_core.state != AP_IDLE;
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
                    "\"sent_rc\":[%u,%u,%u,%u],\"battery\":%.3f,\"capture_age_ms\":%.2f,"
                    "\"uv\":[%.4f,%.4f],\"sensor_roll_deg\":%d,\"recorder_dropped\":%u,"
                    "\"gyro\":[%.3f,%.3f,%.3f],\"attitude_age_ms\":%llu,\"gyro_age_ms\":%llu,"
                    "\"aligned_uv\":[%.4f,%.4f],\"alignment_valid\":%d,"
                    "\"snapshot_n\":%u,\"snapshot_rtt_ms\":%u,\"rc_tx_us\":%llu,"
                    "\"mtf\":[%d,%d,%llu,%d,%d,%d,%u],\"mtf_dt_ms\":%llu,\"mtf_range_age_ms\":%llu,"
                    "\"rc_output_active\":%d,\"control_ticks\":%llu,\"control_dt_ms\":%.3f,"
                    "\"control_work_ms\":%.3f,\"camera_work_ms\":%.3f,\"new_image\":%d,\"rc_tx_n\":%u}\n",
                    boot_id,(long)getpid(),(unsigned long long)(now-started),frame_number,
                    control_state,detection.valid,camera_geometry_valid,detection.cx,detection.cy,
                    detection.x0,detection.y0,detection.x1,detection.y1,detection.lamp_length_px,z_est,
                    msp.roll_deg,msp.pitch_deg,msp.yaw_deg,msp_mode_active(&msp,0),msp_mode_active(&msp,50),
                    msp_failsafe_active(&msp),
                    rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],
                    msp.battery_volts,have_capture && camera_result.timestamp_monotonic ?
                    ((double)monotonic_us()-(double)camera_result.timestamp_us)/1000.0 : -1.0,
                    uv[0],uv[1],CAMERA_SENSOR_ROLL_DEG,recorder.dropped,
                    rates[0],rates[1],rates[2],(unsigned long long)(now-msp.last_attitude_ms),
                    (unsigned long long)(now-msp.last_imu_ms),aligned_uv[0],aligned_uv[1],alignment_valid,
                    msp.snapshot_count,msp.snapshot_rtt_ms,(unsigned long long)last_rc_tx_us,
                    have_mtf,mtf_sample.valid,(unsigned long long)(mtf_sample.received_ms && now>=mtf_sample.received_ms?
                        now-mtf_sample.received_ms:0),mtf_sample.distance_mm,mtf_sample.flow_x,mtf_sample.flow_y,
                    mtf_sample.flow_quality,
                    (unsigned long long)mtf_sample.flow_delta_ms,
                    (unsigned long long)(mtf_sample.range_received_ms && now>=mtf_sample.range_received_ms?
                        now-mtf_sample.range_received_ms:0),
                    rc_output_active,(unsigned long long)control_clock.ticks,control_clock.gap_us*.001,
                    control_processing_ms,camera_result.processing_ms,new_frame,rc_tx_count);
                if (length>0 && length<(int)sizeof(record)) flight_recorder_submit(&recorder,record);
                else ++recorder.dropped;
                last_flight_record_ms=now;
            }
            previous_flight=in_flight; previous_valid=detection.valid;
            previous_geometry=camera_geometry_valid; previous_flight_state=control_state;
            /* Compact 70 Hz trace avoids aliasing roll/pitch/ESKF dynamics.
             * Only record while armed or in an active autopilot state. */
            if (msp_mode_active(&msp,0) || ap_core.state != AP_IDLE) {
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
                    "\"hits\":%u,\"miss\":%u,\"turt\":%u,\"vis\":[%d,%.3f,%.3f,%.2f],"
                    "\"grn\":[%d,%.0f,%.0f],\"baro\":[%d,%.2f,%.2f,%.2f],"
                    "\"rc\":[%u,%u,%u,%u],\"out\":%d}\n",
                    boot_id,(long)getpid(),(unsigned long long)(now-started),
                    autopilot_state_name(ap_core.state),
                    ap_core.reason?ap_core.reason:"none",
                    (unsigned)ap_out.fc_mode,(unsigned)msp.mission_fc_flags,
                    msp.roll_deg,msp.pitch_deg,msp.yaw_deg,
                    msp.rates_rad_s[0],msp.rates_rad_s[1],msp.rates_rad_s[2],
                    ap_core.eskf.z_arena_m,
                    (ap_core.state == AP_TAKEOFF_CLIMB) ? ap_core.takeoff_target_z_m : ap_core.cfg.aim_altitude_m,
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
                    detection.valid,aligned_uv[0],aligned_uv[1],z_est,
                    detection.green_valid,detection.green_cx,detection.green_cy,
                    ap_core.eskf.baro_valid,msp.baro_alt_m,ap_core.eskf.baro_z_m,ap_core.eskf.baro_vario_m_s,
                    rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],rc_output_active);
                if (length>0 && length<(int)sizeof(record)) flight_recorder_submit(&recorder,record);
                else ++recorder.dropped;
            }
        }

        if ((new_frame && frame_number % (unsigned)opt.log_every == 0) || opt.input_path ||
            !last_logged_state || strcmp(last_logged_state,control_state)) {
            log = rotate_log(log, opt.log_path);
            if (!log) break;
            fprintf(log,
                "{\"t_ms\":%llu,\"frame\":%u,\"fps\":%.2f,\"shadow\":%s,"
                "\"control_state\":\"%s\",\"reason\":\"%s\",\"rc_tx_count\":%u,\"rc_tx_errors\":%u,"
                "\"valid\":%d,\"quad\":%d,\"cx\":%.2f,\"cy\":%.2f,"
                "\"box\":[%d,%d,%d,%d],\"area\":%d,\"fill\":%.3f,"
                "\"contrast\":%.1f,\"uv\":[%.4f,%.4f],"
                "\"lamp_pair\":%d,\"lamp_px\":%.2f,\"z\":%.3f,"
                "\"camera_geometry_valid\":%d,\"camera_model_loaded\":%d,"
                "\"att\":[%.1f,%.1f,%.1f],\"msp_age_ms\":%llu,"
                "\"frame_processing_ms\":%.3f,\"battery_volts\":%.3f,"
                "\"armed\":%d,\"override_active\":%d,\"fc_failsafe\":%d,"
                "\"sent_rc\":[%u,%u,%u,%u,%u,%u,%u,%u],"
                "\"rc_output_active\":%d,\"safe_action\":[%.5f,%.5f,%.5f,%.5f]}\n",
                (unsigned long long)(now - started), frame_number, fps,
                opt.output_mode==OUTPUT_SHADOW?"true":"false",
                control_state,ap_core.reason?ap_core.reason:(block_reason?block_reason:"none"),rc_tx_count,rc_tx_errors,
                detection.valid, detection.quad_ok, detection.cx, detection.cy,
                detection.x0, detection.y0, detection.x1, detection.y1,
                detection.area, detection.fill,
                detection.contrast, uv[0], uv[1],
                detection.lamp_pair, detection.lamp_length_px, z_est,
                camera_geometry_valid,camera_model_loaded,
                msp.roll_deg, msp.pitch_deg, msp.yaw_deg,
                (unsigned long long)(msp.last_attitude_ms ? now - msp.last_attitude_ms : 0),
                frame_processing_ms,msp.battery_volts,
                msp_mode_active(&msp,0),msp_mode_active(&msp,50),msp_failsafe_active(&msp),
                rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],rc_sent[4],rc_sent[5],rc_sent[6],rc_sent[7],
                rc_output_active,safe_action[0],safe_action[1],safe_action[2],safe_action[3]);
            last_logged_state=control_state;
        }

        if (now - last_status_ms >= 1000) {
            flight_recorder_check(&recorder);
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
                fprintf(health,"rc_output_active=%d\noutput_recovered=%d\nrc_sent_valid=%d\n",
                        rc_output_active,output_recovered,rc_tx_count>0);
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
                        "arming_disabled_flags=%u\nbf_rates_type=%u\n",
                        msp_is_betaflight(&msp)?(msp.bf_custom_snapshot?"betaflight_snapshot_v2":"betaflight_snapshot_v2_unavailable"):"inav_snapshot_v2",
                        (!msp_is_betaflight(&msp) || msp.bf_custom_snapshot),msp.arming_disabled_flags,msp.bf_rates_type);
                fprintf(health,"snapshot_active=%d\nsnapshot_count=%u\nsnapshot_rejected=%u\nsnapshot_resets=%u\nsnapshot_rtt_ms=%u\n"
                        "snapshot_fc_us=%u\nsnapshot_attitude_age_us=%u\nsnapshot_gyro_age_us=%u\n",
                        msp.last_snapshot_ms && now-msp.last_snapshot_ms<200,msp.snapshot_count,msp.snapshot_rejected,
                        msp.snapshot_resets,msp.snapshot_rtt_ms,msp.snapshot_fc_us,msp.snapshot_attitude_age_us,msp.snapshot_gyro_age_us);
                fprintf(health,"feedback_requested_hz=%d\nsnapshot_requests=%u\nsnapshot_timeouts=%u\n"
                        "feedback_missed_deadlines=%u\nfeedback_max_lateness_us=%u\nfeedback_tx_errors=%u\nfeedback_io_errors=%u\n",
                        FC_FEEDBACK_HZ,msp.snapshot_requests,msp.snapshot_timeouts,link_stats.missed_deadlines,
                        link_stats.max_lateness_us,link_stats.tx_errors,link_stats.io_errors);
                const char *mtf_proto_str = (mtf.protocol == MTF02_PROTO_MICOLINK) ? "Micolink-0x51" :
                                            (mtf.protocol == MTF02_PROTO_MSPV2) ? "MSPv2-0x1F01-0x1F02" : "auto";
                fprintf(health,"mtf_device=%s\nmtf_protocol=%s\nmtf_open=%d\n"
                        "mtf_frames=%u\nmtf_checksum_errors=%u\nmtf_malformed_frames=%u\n"
                        "mtf_ignored_frames=%u\nmtf_rx_bytes=%u\nmtf_io_errors=%u\n"
                        "mtf_valid=%d\nmtf_age_ms=%llu\nmtf_distance_mm=%d\n"
                        "mtf_flow_x=%d\nmtf_flow_y=%d\nmtf_flow_quality=%u\nmtf_range_quality=%u\n"
                        "mtf_alignment=%u\nmtf_rotation_deg=%.1f\nmtf_flow_delay_ms=%.1f\n",
                        opt.mtf_device,mtf_proto_str,have_mtf && mtf.fd>=0,mtf.frames,mtf.checksum_errors,mtf.malformed_frames,
                        mtf.ignored_frames,mtf.rx_bytes,mtf.io_errors,mtf_sample.valid,
                        (unsigned long long)(mtf_sample.received_ms && now>=mtf_sample.received_ms?
                            now-mtf_sample.received_ms:0),mtf_sample.distance_mm,mtf_sample.flow_x,
                        mtf_sample.flow_y,mtf_sample.flow_quality,mtf_sample.range_quality,
                        opt.mtf_alignment,opt.mtf_rotation_deg,opt.mtf_flow_delay_ms);
                fprintf(health,"baro_valid=%d\nbaro_alt_m=%.3f\nbaro_vario_m_s=%.3f\n"
                        "fc_direct_supported=%d\nfc_direct_active=%d\ndirect_ctrl_tx_count=%u\n",
                        msp.baro_valid,msp.baro_alt_m,msp.baro_vario_m_s,
                        (msp.mission_fc_flags & DRONE_MISSION_FLAG_DIRECT_SUPPORTED) != 0,
                        (msp.mission_fc_flags & DRONE_MISSION_FLAG_DIRECT_ACTIVE) != 0,
                        msp.direct_ctrl_tx_count);
                fprintf(health,"mission_state=%s\nmission_reason=%s\n"
                        "mission_fc_mode=%u\nmission_fc_flags=%u\nmission_supported=%d\n"
                        "mission_impact_peak_g=%.3f\nmission_forward_decel_peak_g=%.3f\n"
                        "mission_hits=%u\nmission_misses=%u\nmission_turtles=%u\n"
                        "mission_height_m=%.3f\nmission_battery_filtered_v=%.3f\n"
                        "d_standoff_m=%.3f\nspeed_capped_by_tw=%d\nk_hat=%.3f\n"
                        "sigma_lat_m=%.4f\nsigma_z_m=%.4f\n"
                        "green_valid=%d\ngreen_px=%.1f,%.1f\ngreen_area=%d\n",
                        autopilot_state_name(ap_core.state),
                        ap_core.reason ? ap_core.reason : (block_reason ? block_reason : "none"),
                        (unsigned)ap_out.fc_mode, (unsigned)msp.mission_fc_flags,
                        msp.mission_supported, msp.mission_impact_peak_g,
                        msp.mission_forward_decel_peak_g, ap_core.impact_count,
                        ap_core.miss_count, ap_core.total_turtle_flips,
                        ap_core.eskf.z_arena_m, ap_core.battery_filtered_v,
                        ap_out.d_standoff_m, ap_out.speed_capped_by_tw, ap_out.k_hat,
                        ap_out.sigma_lat_m, ap_out.sigma_z_m,
                        detection.green_valid, detection.green_cx, detection.green_cy, detection.green_area);
                fprintf(health,"flight_log_path=%s\nflight_log_bytes=%u\n",
                        opt.flight_log_path?opt.flight_log_path:"none",(unsigned)opt.flight_log_bytes);
                fprintf(health,"mtf_range_frames=%u\nmtf_flow_frames=%u\nmtf_flow_delta_ms=%llu\n"
                        "mtf_range_age_ms=%llu\nmtf_flow_scale=%.4f\nmtf_flow_rate_rad_s=%.5f,%.5f\n",
                        mtf.range_frames,mtf.flow_frames,(unsigned long long)mtf_sample.flow_delta_ms,
                        (unsigned long long)(mtf_sample.range_received_ms && now>=mtf_sample.range_received_ms ?
                            now-mtf_sample.range_received_ms:0),
                        mtf.flow_scale,mtf_sample.flow_rate_x_rad_s,mtf_sample.flow_rate_y_rad_s);
                {
                    const char *mapping=flight_mapping_block_reason(&msp,now);
                    uint64_t clock_us=monotonic_us();
                    fprintf(health,"mass_kg=%.3f\ncamera_tilt_deg=%.1f\n"
                            "battery_volts=%.3f\nbattery_cells=%d\nbattery_age_ms=%llu\n"
                            "mapping_state=%s\nrc_expo=%u\nyaw_expo=%u\n"
                            "rates=%u,%u,%u\ndeadband=%u\nyaw_deadband=%u\n"
                            "frame_processing_ms=%.3f\nframe_processing_max_ms=%.3f\n"
                            "capture_timestamp_monotonic=%d\ncapture_age_ms=%.3f\n"
                            "rc_tx_age_ms=%.3f\nrc_ack_age_ms=%llu\n",
                            FLIGHT_MASS_KG,CAMERA_TILT_DEG,
                            msp.battery_volts,msp.battery_cells,
                            (unsigned long long)(msp.battery_valid?now-msp.last_battery_ms:0),
                            mapping?mapping:"ready",msp.rc_expo,msp.yaw_expo,
                            msp.rates[0],msp.rates[1],msp.rates[2],msp.deadband,msp.yaw_deadband,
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
                            "control_max_gap_ms=%.3f\ncontrol_max_lateness_ms=%.3f\narmed=%d\n",
                            camera_fault_latched,camera_worker.started,(unsigned long long)control_clock.ticks,
                            now>started?1000.0*control_clock.ticks/(now-started):0.0,control_processing_ms,
                            (unsigned long long)control_clock.missed,control_clock.max_gap_us*.001,
                            control_clock.max_lateness_us*.001,msp_mode_active(&msp,0));
                }
                fprintf(health,"pixel_format=%s\ncamera_calibrated=%d\n"
                        "capture_sequence=%u\ncapture_dropped=%u\nrc_requested_hz=%.1f\n",
                        opt.raw10?"raw10":"nv12",camera_calibrated,
                        have_capture?camera_result.sequence:0,have_capture?camera_result.dropped:0,
                        opt.rc_hz);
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
    led_status_close(&led_status);
    if (log && log != stdout) fclose(log);
    return 0;
}
