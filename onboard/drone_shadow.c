#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <math.h>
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
    const char *log_path;
    const char *flight_log_path;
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
    const char *camera_policy_approval_path;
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
    opt->log_path = "/tmp/drone-shadow.log";
    opt->flight_log_path = NULL;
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
    opt->camera_policy_approval_path=NULL;
    opt->policy_hz=70;opt->rc_hz=70;
    /* Legacy values are diagnostic placeholders in RAW mode until calibrated. */
    opt->fx=1498.6873719f*VISION_WIDTH/2560.0f;
    opt->fy=VISION_HEIGHT/(2.0f*0.4804207761f);
    opt->cx=VISION_WIDTH/2.0f;opt->cy=VISION_HEIGHT/2.0f;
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
        else if (!strcmp(argv[i], "--camera-policy-approval") && i+1<argc) opt->camera_policy_approval_path=argv[++i];
        else if (!strcmp(argv[i], "--uart") && i + 1 < argc) opt->uart = argv[++i];
        else if (!strcmp(argv[i], "--log") && i + 1 < argc) opt->log_path = argv[++i];
        else if (!strcmp(argv[i], "--flight-log") && i + 1 < argc) opt->flight_log_path = argv[++i];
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
    int have_link=0;
    VisionConfig vision_cfg;
    VisionDetection detection;
    FlightPolicy flight_policy;
    FlightAlignment alignment={0};
    FlightSafety safety={0};
    float aligned_uv[2]={0,0},aligned_gravity[3]={0,0,-1},safe_action[4]={-1,0,0,0};
    int alignment_valid=0;
    TargetGuard target_guard;
    int last_control_session=-1;
    CameraModel camera_model;
    int camera_model_loaded=0,camera_geometry_valid=0;
    int camera_policy_approved=0;
    FILE *log;
    uint64_t started, last_status_ms;
    double next_policy_us=0,next_rc_us=0;
    unsigned policy_count=0;
    int policy_valid=0;
    uint64_t last_rc_tx_us=0;
    float frame_processing_ms=0,frame_processing_max_ms=0;
    float proposal_applied[4]={-1,0,0,0};
    uint16_t proposal_rc[4]={1500,1500,1500,1000};
    int proposal_valid=0,proposal_thrust_support=0;
    float action[4]={-1,0,0,0},command[4]={0,0,0,0};
    float sent_action[4]={-1,0,0,0};
    int camera_calibrated;
    unsigned frame_number = 0;
    float fps = 0.0f;
    int have_capture = 0, have_msp = 0;
    int output_enabled = 0;
    int dumped_invalid = 0;
    const char *block_reason="starting";
    const char *last_logged_state=NULL;
    const char *control_state="starting";
    FlightRecorder recorder;
    ViewerPublisher viewer;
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
                opt.raw10?"raw10":"nv12",VISION_WIDTH,VISION_HEIGHT) ||
                !camera_model_matches_hardware(&camera_model)) {
            fprintf(stderr,"invalid/mismatched bench camera model; do not mix --camera-model with --fx/--fy/--cx/--cy\n");return 2;
        }
        camera_model_loaded=1;
    }
    if(opt.camera_policy_approval_path) {
        if(!camera_model_loaded || camera_model_policy_approval(&camera_model,
                opt.camera_policy_approval_path,opt.raw10?"raw10":"nv12",policy_identity())) {
            fprintf(stderr,"invalid/mismatched camera policy approval\n");return 2;
        }
        camera_policy_approved=1;
    }
    raw10_init();
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    vision_default_config(&vision_cfg);
    vision_cfg.board_width_m = opt.target_width_m;
    vision_cfg.board_height_m = opt.target_height_m;
    vision_cfg.lamp_length_m = opt.lamp_length_m;
    /* Calibration loading and explicit policy approval are separate decisions. */
    camera_calibrated=camera_policy_approved || (opt.intrinsics_mask==15 && !camera_model_loaded);
    flight_policy_reset(&flight_policy);
    target_guard_reset(&target_guard);
    memset(&msp, 0, sizeof(msp));
    msp.fd = -1;
    output_name = opt.output_mode == OUTPUT_POLICY ? "policy" :
                  (opt.output_mode == OUTPUT_NEUTRAL ? "neutral" : "shadow");

    /* Fork before opening hardware: the recorder owns only its socket/file. */
    if (flight_recorder_start(&recorder,opt.flight_log_path))
        perror("flight recorder start");
    if (viewer_publisher_open(&viewer,opt.viewer_shm_path))
        perror("viewer publisher start");
    /* Normal CFS scheduling, with control preferred over SSH/viewer work.
     * No real-time scheduling: kernel/camera/serial tasks remain schedulable. */
    if (opt.output_mode==OUTPUT_POLICY && opt.viewer_shm_path &&
        setpriority(PRIO_PROCESS,0,-10))perror("policy scheduling priority");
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
            if(fc_link_start(&link,&msp)==0) {
                have_link=1;
                for(int attempt=0;attempt<50 && !msp.snapshot_count;++attempt) {
                    usleep(10000);fc_link_read(&link,&msp,&link_stats);
                }
            }
            if (opt.output_mode != OUTPUT_SHADOW && have_link && msp.snapshot_count &&
                msp.attitude_valid && msp.imu_valid && msp.rc_count >= 8 && valid_primary_map(&msp)) {
                int i;
                output_enabled = 1;
                for (i = 0; i < 4; ++i) baseline_aux[i] = msp.rc[4 + i];
            }
        }
    }

    started = last_status_ms = monotonic_ms();
    fprintf(log, "{\"event\":\"start\",\"mode\":\"%s\",\"pid\":%ld,"
                 "\"camera\":\"%s\",\"uart\":\"%s\",\"msp_open\":%d,"
                 "\"msp_api\":\"%d.%d\",\"fc_variant\":\"%s\","
                 "\"fc_version\":\"%d.%d.%d\",\"board\":\"%s\","
                 "\"target_width_m\":%.4f,\"target_height_m\":%.4f,"
                 "\"rx_map\":[%u,%u,%u,%u],\"output_enabled\":%d}\n",
            output_name, (long)getpid(), opt.device, opt.uart, have_msp,
            msp.api_major, msp.api_minor, msp.fc_variant,
            msp.fc_major, msp.fc_minor, msp.fc_patch, msp.board,
            opt.target_width_m, opt.target_height_m,
            msp.rc_map[0], msp.rc_map[1], msp.rc_map[2], msp.rc_map[3],
            output_enabled);
    if (opt.output_mode != OUTPUT_SHADOW && !output_enabled) {
        fprintf(log, "{\"event\":\"output_refused\",\"reason\":\"required_snapshot_or_rc_readback_missing\"}\n");
        if(have_capture)capture_close(&capture);
        if(have_link)fc_link_stop(&link,&msp);
        if(have_msp)msp_close(&msp);
        if(log!=stdout)fclose(log);
        return 1;
    }

    while (running) {
        uint8_t *data;
        size_t bytes;
        unsigned buffer_index = 0;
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

        if (opt.input_path) {
            data = input_frame;
            bytes = FRAME_BYTES;
        } else {
            rc = capture_frame(&capture, &data, &bytes, &buffer_index);
            if (rc != 0) {
                fprintf(log, "{\"event\":\"camera_error\",\"code\":%d,\"errno\":%d}\n", rc, errno);
                break;
            }
        }
        frame_started_us=monotonic_us();

        if (bytes < (have_capture && opt.raw10?(size_t)capture.stride*VISION_HEIGHT:FRAME_BYTES)) {
            fprintf(log, "{\"event\":\"short_frame\",\"bytes\":%u}\n", (unsigned)bytes);
            if (have_capture) capture_release(&capture, buffer_index);
            continue;
        }
        if(have_capture && opt.raw10) {
            if(raw10_to_nv12(data,bytes,capture.stride,VISION_WIDTH,VISION_HEIGHT,converted_frame)<0) {
                fprintf(log,"{\"event\":\"invalid_raw10\"}\n");break;
            }
            data=converted_frame;
            /* Conversion owns a separate image now. Return the DMA buffer
             * before detection/preview so the next sensor frame can arrive. */
            if(capture_release(&capture,buffer_index)<0)break;
        }
        vision_detect_nv12(data, VISION_WIDTH, VISION_HEIGHT, &vision_cfg, &detection);
        if (!detection.valid && opt.dump_invalid_path && !dumped_invalid) {
            FILE *dump = fopen(opt.dump_invalid_path, "wb");
            if (dump) {
                dumped_invalid = fwrite(data, 1, FRAME_BYTES, dump) == FRAME_BYTES;
                fclose(dump);
            }
        }
        camera_geometry_valid=detection.valid;
        if(camera_model_loaded && detection.valid) {
            CameraMeasurement measured;
            camera_geometry_valid=camera_measure_lamps(&camera_model,&detection,opt.lamp_length_m,&measured)==0;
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
            if (detection.lamp_pair) {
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
        if(detection.valid && !camera_model_loaded && opt.intrinsics_mask==15) {
            float rx=(detection.cx-opt.cx)/opt.fx,ry=(detection.cy-opt.cy)/opt.fy;
            z_est*=sqrtf(1.0f+rx*rx+ry*ry);
        }
        /* K/D and detector geometry remain in raw pixel coordinates. Apply the
         * configured sensor roll once; the current upright sensor uses 0 deg.
         * Viewer display rotation never enters policy observations. */
        sensor_uv[0]=uv[0]; sensor_uv[1]=uv[1];
        camera_sensor_to_policy_uv(sensor_uv,uv);
        target_guard_observe(&target_guard,monotonic_ms(),camera_geometry_valid,opt.raw10?160:0);
        if (stream_frame(data, frame_number + 1, opt.stream_every, &detection) != 0) {
            fprintf(log, "{\"event\":\"stream_error\"}\n");
            if (have_capture && !opt.raw10) capture_release(&capture, buffer_index);
            break;
        }
        if (have_link) {
            fc_link_read(&link,&msp,&link_stats);
            if (msp.attitude_valid) {
                flight_gravity(msp.roll_deg,msp.pitch_deg,gravity);
                memcpy(rates, msp.rates_rad_s, sizeof(rates));
            }
        }

        {
            uint64_t clock_ms=monotonic_ms();
            uint64_t image_ms=have_capture && capture.timestamp_monotonic?capture.timestamp_us/1000:clock_ms;
            alignment_valid=have_msp && flight_align(&alignment,&msp,clock_ms,image_ms,uv,aligned_gravity,aligned_uv)==0;
            if(!alignment_valid) {memcpy(aligned_gravity,gravity,sizeof(gravity));memcpy(aligned_uv,uv,sizeof(uv));}
        }
        policy_due=rate_due(monotonic_us(),&next_policy_us,opt.policy_hz);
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
            uint16_t semantic[4] = {1500, 1500, 1500, 1000};
            int session=msp_mode_active(&msp,0) | (msp_mode_active(&msp,50)<<1) |
                        (msp_mode_active(&msp,27)<<2);
            if(session!=last_control_session) {target_guard_rearm(&target_guard);flight_safety_reset(&safety);}
            last_control_session=session;
            /* Evaluate every non-visual guard during grace as well. */
            block_reason=control_block_reason(&msp,5,monotonic_ms(),camera_calibrated);
            if(detection.valid && !camera_geometry_valid)block_reason="camera_geometry_invalid";
            if(!block_reason)block_reason=flight_mapping_block_reason(&msp,monotonic_ms());
            if(!block_reason && !policy_valid)block_reason="policy_invalid";
            if(!block_reason && !alignment_valid)block_reason="observation_alignment_invalid";
            if(!block_reason && have_capture && capture.timestamp_monotonic &&
               monotonic_us()>capture.timestamp_us+120000)block_reason="capture_stale";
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
            if(block_reason &&
               strcmp(block_reason,"target_not_stable") &&
               strcmp(block_reason,"target_loss_latched") &&
               strcmp(block_reason,"angle_mode_conflict"))
                flight_safety_reset(&safety);
            /* During visual-only blocks (not_stable, loss_latched, angle_mode_conflict),
             * substitute a tilt-compensated hover thrust for the bare minimum.
             * Hard-failure blocks (failsafe, battery, manual, stale) keep 1000. */
            if(block_reason && output_enabled && alignment_valid &&
               -aligned_gravity[2] > 0.5f &&
               msp.battery_volts > 2.5f && isfinite(msp.battery_volts) &&
               (!strcmp(block_reason,"target_not_stable") ||
                !strcmp(block_reason,"target_loss_latched") ||
                !strcmp(block_reason,"angle_mode_conflict"))) {
                float hover_n = FLIGHT_MASS_KG * 9.81f /
                                fminf(1.0f, fmaxf(0.65f, -aligned_gravity[2]));
                float hover_rc = candidate_thrust_rc_us(hover_n, msp.battery_volts);
                if(isfinite(hover_rc) && hover_rc >= 1000.0f && hover_rc <= 2000.0f)
                    semantic[3] = (uint16_t)(hover_rc + 0.5f);
            }
            if (opt.output_mode == OUTPUT_POLICY && !block_reason) {
                if(flight_safety_apply(&safety,monotonic_ms(),aligned_gravity,rates,aligned_uv,
                       detection.lamp_length_px,target_guard_coasting(&target_guard),action,safe_action) ||
                   flight_map_action(&msp,safe_action,semantic,mapped_action)) {
                    block_reason="command_invalid";
                    target_guard_disengage(&target_guard);
                    semantic[0]=semantic[1]=semantic[2]=1500;semantic[3]=1000;
                }
            }
            if (output_enabled) map_primary_channels(&msp, semantic, rc_sent);
            requested_action=opt.output_mode==OUTPUT_POLICY && !block_reason ? mapped_action : stopped;
            if(output_enabled && rate_due(monotonic_us(),&next_rc_us,opt.rc_hz)) {
                if(fc_link_send_rc(&link,rc_sent)==0) {
                    ++rc_tx_count;
                    memcpy(last_sent_rc,rc_sent,sizeof(last_sent_rc));
                    memcpy(sent_action,requested_action,sizeof(sent_action));
                    last_rc_tx_us=monotonic_us();
                    if(opt.output_mode==OUTPUT_POLICY && !block_reason)target_guard_sent(&target_guard);
                } else ++rc_tx_errors;
            }
            if(policy_due)flight_policy_sent(&flight_policy,sent_action);
            memcpy(rc_sent,last_sent_rc,sizeof(last_sent_rc));
        }
        control_state=block_reason?block_reason:
            (target_guard_coasting(&target_guard)?"target_recovery":"policy_active");
        frame_processing_ms=(monotonic_us()-frame_started_us)/1000.0f;
        if(frame_processing_ms>frame_processing_max_ms)frame_processing_max_ms=frame_processing_ms;

        now = monotonic_ms();
        if(now>started)fps=1000.0f*(frame_number+1)/(now-started);
        ++frame_number;

        if (viewer.shared && frame_number%(unsigned)opt.viewer_every==0) {
            char debug[2048];
            int length=snprintf(debug,sizeof(debug),
                "{\"mode\":\"%s\",\"policy_id\":\"%s\",\"t_ms\":%llu,\"fps\":%.2f,"
                "\"control_state\":\"%s\",\"output_enabled\":%d,\"geometry_valid\":%d,"
                "\"armed\":%d,\"override\":%d,\"angle\":%d,\"failsafe\":%d,"
                "\"uv\":[%.5f,%.5f],\"sensor_uv\":[%.5f,%.5f],\"sensor_roll_deg\":%d,"
                "\"sensor_size\":[%d,%d],\"sensor_xy\":[%.3f,%.3f],"
                "\"range_m\":%.4f,\"loss_ms\":%lld,\"coasting\":%d,\"grace_ms\":%d,"
                "\"att\":[%.1f,%.1f,%.1f],\"sent_rc\":[%u,%u,%u,%u],"
                "\"proposal_rc\":[%u,%u,%u,%u],\"proposal_valid\":%d,\"battery\":%.3f,"
                "\"capture_age_ms\":%.2f,\"attitude_age_ms\":%llu,\"gyro_age_ms\":%llu,"
                "\"rc_tx_count\":%u,\"rc_tx_errors\":%u,\"rc_ack_count\":%u,\"recorder_dropped\":%u,"
                "\"safety_limited\":%d,\"loss_latched\":%d,\"snapshot_active\":%d,\"snapshot_count\":%u}",
                output_name,policy_identity(),(unsigned long long)(now-started),fps,control_state,
                output_enabled,camera_geometry_valid,msp_mode_active(&msp,0),msp_mode_active(&msp,50),
                msp_mode_active(&msp,1),msp_mode_active(&msp,27),uv[0],uv[1],sensor_uv[0],sensor_uv[1],
                CAMERA_SENSOR_ROLL_DEG,VISION_WIDTH,VISION_HEIGHT,detection.cx,detection.cy,
                z_est,target_guard_loss_ms(&target_guard,now),
                target_guard_coasting(&target_guard),TARGET_LOSS_GRACE_MS,msp.roll_deg,msp.pitch_deg,msp.yaw_deg,
                rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],proposal_rc[0],proposal_rc[1],proposal_rc[2],proposal_rc[3],
                proposal_valid,msp.battery_volts,have_capture && capture.timestamp_monotonic ?
                ((double)monotonic_us()-(double)capture.timestamp_us)/1000.0 : -1.0,
                (unsigned long long)(msp.last_attitude_ms?now-msp.last_attitude_ms:0),
                (unsigned long long)(msp.last_imu_ms?now-msp.last_imu_ms:0),
                rc_tx_count,rc_tx_errors,msp.rc_ack_count,recorder.dropped,
                safety.limited,target_guard.loss_latched,msp.last_snapshot_ms && now-msp.last_snapshot_ms<200,msp.snapshot_count);
            if(length>0 && length<(int)sizeof(debug))viewer_publish(&viewer,data,frame_number,&detection,debug);
        }
        /* NV12 data belongs to DMA until publication has copied it. RAW input
         * was already released after conversion into our owned buffer. */
        if (have_capture && !opt.raw10) capture_release(&capture, buffer_index);

        if (opt.flight_log_path) {
            int in_flight=msp_mode_active(&msp,0);
            int changed=!previous_flight_state || strcmp(previous_flight_state,control_state) ||
                previous_valid!=detection.valid || previous_geometry!=camera_geometry_valid || previous_flight!=in_flight;
            /* Baseline, flight at 10 Hz, every loss/recovery/state change, and
             * the exit sample. Disarmed idle never rolls away flight evidence. */
            if (previous_flight<0 || ((in_flight || previous_flight) &&
                (changed || now-last_flight_record_ms>=100))) {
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
                    "\"aligned_uv\":[%.4f,%.4f],\"alignment_valid\":%d,\"safety_limited\":%d,\"loss_latched\":%d,\"snapshot_n\":%u,\"snapshot_rtt_ms\":%u,\"rc_tx_us\":%llu}\n",
                    boot_id,(long)getpid(),(unsigned long long)(now-started),frame_number,
                    control_state,detection.valid,camera_geometry_valid,detection.cx,detection.cy,
                    detection.x0,detection.y0,detection.x1,detection.y1,detection.lamp_length_px,z_est,
                    msp.roll_deg,msp.pitch_deg,msp.yaw_deg,msp_mode_active(&msp,0),msp_mode_active(&msp,50),
                    msp_mode_active(&msp,27),target_guard_loss_ms(&target_guard,now),target_guard_coasting(&target_guard),
                    rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],proposal_rc[0],proposal_rc[1],proposal_rc[2],proposal_rc[3],
                    msp.battery_volts,have_capture && capture.timestamp_monotonic ?
                    ((double)monotonic_us()-(double)capture.timestamp_us)/1000.0 : -1.0,
                    uv[0],uv[1],CAMERA_SENSOR_ROLL_DEG,recorder.dropped,
                    rates[0],rates[1],rates[2],(unsigned long long)(now-msp.last_attitude_ms),
                    (unsigned long long)(now-msp.last_imu_ms),aligned_uv[0],aligned_uv[1],alignment_valid,safety.limited,target_guard.loss_latched,
                    msp.snapshot_count,msp.snapshot_rtt_ms,(unsigned long long)last_rc_tx_us);
                if (length>0 && length<(int)sizeof(record)) flight_recorder_submit(&recorder,record);
                else ++recorder.dropped;
                last_flight_record_ms=now;
            }
            previous_flight=in_flight; previous_valid=detection.valid;
            previous_geometry=camera_geometry_valid; previous_flight_state=control_state;
        }

        if (frame_number % (unsigned)opt.log_every == 0 || opt.input_path ||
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
                "\"z\":%.3f,\"camera_geometry_valid\":%d,\"camera_model_loaded\":%d,\"camera_calibrated\":%d,\"camera_policy_approved\":%d,"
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
                "\"safe_action\":[%.5f,%.5f,%.5f,%.5f],\"loss_latched\":%d}\n",
                (unsigned long long)(now - started), frame_number, fps,
                opt.output_mode==OUTPUT_SHADOW?"true":"false",
                control_state,rc_tx_count,rc_tx_errors,
                detection.valid, detection.quad_ok, detection.cx, detection.cy,
                detection.x0, detection.y0, detection.x1, detection.y1,
                detection.area, detection.fill, detection.yellow_ratio,
                detection.contrast, uv[0], uv[1],sensor_uv[0],sensor_uv[1],CAMERA_SENSOR_ROLL_DEG,
                detection.lamp_pair, detection.lamp_length_px, z_est,
                camera_geometry_valid,camera_model_loaded,camera_calibrated,camera_policy_approved,
                msp.roll_deg, msp.pitch_deg, msp.yaw_deg,
                (unsigned long long)(msp.last_attitude_ms ? now - msp.last_attitude_ms : 0),
                action[0], action[1], action[2], action[3],
                command[0], command[1], command[2], command[3],frame_processing_ms,
                (unsigned long long)(have_capture?capture.timestamp_us:0),
                have_capture?capture.timestamp_monotonic:0,(unsigned long long)last_rc_tx_us,
                msp.battery_volts,proposal_valid,proposal_rc[0],proposal_rc[1],proposal_rc[2],proposal_rc[3],
                proposal_thrust_support,target_guard_loss_ms(&target_guard,now),
                target_guard_coasting(&target_guard),msp_mode_active(&msp,0),msp_mode_active(&msp,50),
                msp_mode_active(&msp,1),msp_mode_active(&msp,27),
                rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],rc_sent[4],rc_sent[5],rc_sent[6],rc_sent[7],
                safety.limited,alignment_valid,aligned_uv[0],aligned_uv[1],aligned_gravity[0],aligned_gravity[1],aligned_gravity[2],
                rates[0],rates[1],rates[2],(unsigned long long)(now-msp.last_imu_ms),
                safe_action[0],safe_action[1],safe_action[2],safe_action[3],target_guard.loss_latched);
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
                                "camera_sensor_roll_deg=%d\npolicy_u=%.6f\npolicy_v=%.6f\nviewer_publisher_active=%d\npolicy_nice=%d\n",
                                recorder.fd>=0,recorder.submitted,recorder.dropped,CAMERA_SENSOR_ROLL_DEG,uv[0],uv[1],viewer.shared!=NULL,
                                getpriority(PRIO_PROCESS,0));
            if(health){
                fprintf(health,"control_state=%s\ngyro_valid=%d\ngyro_age_ms=%llu\n"
                        "override_active=%d\nangle_active=%d\nfc_failsafe=%d\n"
                        "rc_tx_count=%u\nrc_tx_errors=%u\nrc_tx_hz=%.1f\n"
                        "rc_ack_count=%u\nrc_ack_hz=%.1f\nmodes_age_ms=%llu\nattitude_age_ms=%llu\n"
                        "sent_rc=%u,%u,%u,%u,%u,%u,%u,%u\n",
                        control_state,msp.imu_valid,
                        (unsigned long long)(msp.last_imu_ms?now-msp.last_imu_ms:0),
                        msp_mode_active(&msp,50),msp_mode_active(&msp,1),msp_mode_active(&msp,27),
                        rc_tx_count,rc_tx_errors,now>started?1000.0f*rc_tx_count/(now-started):0.0f,
                        msp.rc_ack_count,now>started?1000.0f*msp.rc_ack_count/(now-started):0.0f,
                        (unsigned long long)(msp.last_modes_ms?now-msp.last_modes_ms:0),
                        (unsigned long long)(msp.last_attitude_ms?now-msp.last_attitude_ms:0),
                        rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],rc_sent[4],rc_sent[5],rc_sent[6],rc_sent[7]);
                fprintf(health,"camera_width=%d\ncamera_height=%d\n",VISION_WIDTH,VISION_HEIGHT);
                fprintf(health,"attitude_rx_count=%u\ngyro_rx_count=%u\nattitude_rx_hz=%.2f\ngyro_rx_hz=%.2f\n",
                        msp.attitude_count,msp.imu_count,now>started?1000.0f*msp.attitude_count/(now-started):0,
                        now>started?1000.0f*msp.imu_count/(now-started):0);
                fprintf(health,"snapshot_active=%d\nsnapshot_count=%u\nsnapshot_rejected=%u\nsnapshot_resets=%u\nsnapshot_rtt_ms=%u\n"
                        "snapshot_fc_us=%u\nsnapshot_attitude_age_us=%u\nsnapshot_gyro_age_us=%u\n",
                        msp.last_snapshot_ms && now-msp.last_snapshot_ms<200,msp.snapshot_count,msp.snapshot_rejected,
                        msp.snapshot_resets,msp.snapshot_rtt_ms,msp.snapshot_fc_us,msp.snapshot_attitude_age_us,msp.snapshot_gyro_age_us);
                fprintf(health,"feedback_requested_hz=%d\nsnapshot_protocol_version=2\nsnapshot_required=1\n"
                        "snapshot_requests=%u\nsnapshot_timeouts=%u\nfeedback_missed_deadlines=%u\n"
                        "feedback_max_lateness_us=%u\nfeedback_tx_errors=%u\nfeedback_io_errors=%u\n",
                        FC_FEEDBACK_HZ,msp.snapshot_requests,msp.snapshot_timeouts,link_stats.missed_deadlines,
                        link_stats.max_lateness_us,link_stats.tx_errors,link_stats.io_errors);
                fprintf(health,"safety_version=1\nsafety_limited=%d\nalignment_valid=%d\ntarget_loss_recovery_ms=%d\ntarget_loss_latched=%d\n"
                        "aligned_u=%.6f\naligned_v=%.6f\nsafe_action=%.6f,%.6f,%.6f,%.6f\n",
                        safety.limited,alignment_valid,TARGET_LOSS_RECOVERY_MS,target_guard.loss_latched,
                        aligned_uv[0],aligned_uv[1],safe_action[0],safe_action[1],safe_action[2],safe_action[3]);
                fprintf(health,"target_loss_ms=%lld\ntarget_coasting=%d\ntarget_loss_grace_ms=%d\n",
                        target_guard_loss_ms(&target_guard,now),target_guard_coasting(&target_guard),TARGET_LOSS_GRACE_MS);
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
                            have_capture?capture.timestamp_monotonic:0,
                            have_capture && capture.timestamp_monotonic && clock_us>=capture.timestamp_us?
                                (clock_us-capture.timestamp_us)/1000.0:-1.0,
                            last_rc_tx_us?(clock_us-last_rc_tx_us)/1000.0:-1.0,
                            (unsigned long long)(msp.last_rc_ack_ms?now-msp.last_rc_ack_ms:0));
                    fprintf(health,"armed=%d\nproposal_valid=%d\nproposal_rc=%u,%u,%u,%u\n"
                            "proposal_thrust_in_support=%d\n",
                            msp_mode_active(&msp,0),proposal_valid,proposal_rc[0],proposal_rc[1],
                            proposal_rc[2],proposal_rc[3],proposal_thrust_support);
                }
                fprintf(health,"pixel_format=%s\ncamera_calibrated=%d\npolicy_count=%u\npolicy_hz=%.1f\n"
                        "capture_sequence=%u\ncapture_dropped=%u\npolicy_requested_hz=%.1f\nrc_requested_hz=%.1f\n",
                        opt.raw10?"raw10":"nv12",camera_calibrated,policy_count,
                        now>started?1000.0f*policy_count/(now-started):0.0f,
                        have_capture?capture.sequence:0,have_capture?capture.dropped:0,
                        opt.policy_hz,opt.rc_hz);
                fprintf(health,"camera_model_loaded=%d\ncamera_model_stage=%s\ncamera_policy_approved=%d\ncamera_geometry_valid=%d\ncamera_range_m=%.6f\n",
                        camera_model_loaded,camera_model_loaded?"bench":"legacy",camera_policy_approved,camera_geometry_valid,
                        camera_geometry_valid?z_est:0.0f);
                if(fclose(health)==0)rename(status_temp,opt.status_path);
            }
            last_status_ms = now;
        }
        if (opt.input_path) break;
        if (opt.frames > 0 && frame_number >= (unsigned)opt.frames) break;
    }

    if (have_capture) capture_close(&capture);
    if (have_link)fc_link_stop(&link,&msp);
    if (have_msp && output_enabled) {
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
    flight_recorder_stop(&recorder);
    if (log && log != stdout) fclose(log);
    return 0;
}
