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
#include <sys/select.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "msp.h"
#include "obs.h"
#include "policy_runtime.h"
#include "vision.h"
#include "control_guard.h"

#define BUFFER_COUNT 2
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
} Capture;

typedef struct {
    const char *device;
    const char *uart;
    const char *log_path;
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

static int xioctl(int fd, unsigned long request, void *arg)
{
    int rc;
    do rc = ioctl(fd, request, arg); while (rc < 0 && errno == EINTR);
    return rc;
}

static int capture_open(Capture *cap, const char *device)
{
    struct v4l2_format fmt;
    struct v4l2_requestbuffers req;
    enum v4l2_buf_type type;
    int i;

    memset(cap, 0, sizeof(*cap));
    cap->fd = open(device, O_RDWR | O_NONBLOCK);
    if (cap->fd < 0) return -1;

    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width = VISION_WIDTH;
    fmt.fmt.pix_mp.height = VISION_HEIGHT;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
    fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes = 1;
    if (xioctl(cap->fd, VIDIOC_S_FMT, &fmt) < 0) goto fail;
    if (fmt.fmt.pix_mp.width != VISION_WIDTH || fmt.fmt.pix_mp.height != VISION_HEIGHT ||
        fmt.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_NV12) {
        errno = EINVAL;
        goto fail;
    }

    memset(&req, 0, sizeof(req));
    req.count = BUFFER_COUNT;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(cap->fd, VIDIOC_REQBUFS, &req) < 0 || req.count < 2) goto fail;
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

static void gravity_from_attitude(const MspClient *msp, float gravity[3])
{
    const float deg2rad = 0.01745329251994329577f;
    float roll = msp->roll_deg * deg2rad;
    float pitch = msp->pitch_deg * deg2rad;
    float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch);
    gravity[0] = sp;
    gravity[1] = -sr * cp;
    gravity[2] = -cr * cp;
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

static void write_status(const char *path, uint64_t uptime_ms, unsigned frame,
                         float fps, const VisionDetection *d, const MspClient *msp,
                         const char *output_name, int output_enabled)
{
    FILE *f;
    if (!path || !*path) return;
    f = fopen(path, "w");
    if (!f) return;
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
    fclose(f);
}

static void defaults(Options *opt)
{
    opt->device = "/dev/video12";
    opt->uart = "/dev/ttyS4";
    opt->log_path = "/tmp/drone-shadow.log";
    opt->status_path = "/tmp/drone-shadow.status";
    opt->input_path = NULL;
    opt->dump_invalid_path = NULL;
    opt->frames = 0;
    opt->log_every = 3;
    opt->stream_every = 0;
    opt->target_width_m = 0.135f;
    opt->target_height_m = 0.125f;
    opt->lamp_length_m = 0.056f;
    opt->output_mode = OUTPUT_SHADOW;
}

static int parse_options(int argc, char **argv, Options *opt)
{
    int i;
    defaults(opt);
    for (i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--device") && i + 1 < argc) opt->device = argv[++i];
        else if (!strcmp(argv[i], "--uart") && i + 1 < argc) opt->uart = argv[++i];
        else if (!strcmp(argv[i], "--log") && i + 1 < argc) opt->log_path = argv[++i];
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
    VisionConfig vision_cfg;
    VisionDetection detection;
    ObsState obs_state;
    FILE *log;
    uint64_t started, last_frame_ms, last_status_ms;
    uint64_t last_modes_request_ms=0,last_observation_ms=0;
    unsigned frame_number = 0;
    float fps = 0.0f;
    int have_capture = 0, have_msp = 0;
    int output_enabled = 0, valid_streak = 0;
    int dumped_invalid = 0;
    const char *block_reason="starting";
    unsigned rc_tx_count=0,rc_tx_errors=0;
    uint16_t baseline_aux[4] = {1000, 1000, 1000, 1000};
    const char *output_name;
    uint8_t input_frame[FRAME_BYTES];

    if (parse_options(argc, argv, &opt) != 0) return 2;
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    vision_default_config(&vision_cfg);
    vision_cfg.board_width_m = opt.target_width_m;
    vision_cfg.board_height_m = opt.target_height_m;
    vision_cfg.lamp_length_m = opt.lamp_length_m;
    obs_reset(&obs_state, 0.060f, 2.8f);
    memset(&msp, 0, sizeof(msp));
    msp.fd = -1;
    output_name = opt.output_mode == OUTPUT_POLICY ? "policy" :
                  (opt.output_mode == OUTPUT_NEUTRAL ? "neutral" : "shadow");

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
        if (capture_open(&capture, opt.device) != 0) {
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
            if (opt.output_mode != OUTPUT_SHADOW && msp.rc_count >= 8 &&
                valid_primary_map(&msp)) {
                int i;
                output_enabled = 1;
                for (i = 0; i < 4; ++i) baseline_aux[i] = msp.rc[4 + i];
            }
        }
    }

    started = last_frame_ms = last_status_ms = monotonic_ms();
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
        fprintf(log, "{\"event\":\"output_refused\",\"reason\":\"no_valid_rc_readback\"}\n");
        if(have_capture)capture_close(&capture);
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
        float gravity[3] = {0.0f, 0.0f, -1.0f};
        float rates[3] = {0.0f, 0.0f, 0.0f};
        float normal[3] = {-1.0f, 0.0f, 0.0f};
        float obs[OBS_DIM], action[4], command[4];
        uint16_t rc_sent[8];
        float z_est = 30.0f, aspect = 1.0f;
        float target_scale = sqrtf(opt.target_width_m * opt.target_height_m);
        int rc;

        if (opt.input_path) {
            data = input_frame;
            bytes = FRAME_BYTES;
        } else {
            if (have_msp) {
                msp_poll(&msp);
                if(monotonic_ms()-last_modes_request_ms>=200){
                    msp_request_modes(&msp);
                    last_modes_request_ms=monotonic_ms();
                } else msp_send_request(&msp,frame_number%2?102:108);
            }
            rc = capture_frame(&capture, &data, &bytes, &buffer_index);
            if (rc != 0) {
                fprintf(log, "{\"event\":\"camera_error\",\"code\":%d,\"errno\":%d}\n", rc, errno);
                break;
            }
        }

        if (bytes < FRAME_BYTES) {
            fprintf(log, "{\"event\":\"short_frame\",\"bytes\":%u}\n", (unsigned)bytes);
            if (have_capture) capture_release(&capture, buffer_index);
            continue;
        }
        vision_detect_nv12(data, VISION_WIDTH, VISION_HEIGHT, &vision_cfg, &detection);
        if (!detection.valid && opt.dump_invalid_path && !dumped_invalid) {
            FILE *dump = fopen(opt.dump_invalid_path, "wb");
            if (dump) {
                dumped_invalid = fwrite(data, 1, FRAME_BYTES, dump) == FRAME_BYTES;
                fclose(dump);
            }
        }
        if (detection.valid) {
            float apparent_area = (float)detection.area;
            uv[0] = 2.0f * detection.cx / (float)VISION_WIDTH - 1.0f;
            uv[1] = 1.0f - 2.0f * detection.cy / (float)VISION_HEIGHT;
            z_est = (1498.6873719f * (float)VISION_WIDTH / 2560.0f) *
                    target_scale / sqrtf(apparent_area);
            aspect = (float)(detection.x1 - detection.x0 + 1) /
                     (float)(detection.y1 - detection.y0 + 1);
            if (detection.lamp_pair) {
                z_est = (1498.6873719f * (float)VISION_WIDTH / 2560.0f) *
                        opt.lamp_length_m / detection.lamp_length_px;
                aspect = 1.0f;
            }
        }
        valid_streak = detection.valid ? valid_streak + 1 : 0;
        if (stream_frame(data, frame_number + 1, opt.stream_every, &detection) != 0) {
            fprintf(log, "{\"event\":\"stream_error\"}\n");
            if (have_capture) capture_release(&capture, buffer_index);
            break;
        }
        if (have_capture) capture_release(&capture, buffer_index);

        if (have_msp) {
            usleep(1500);
            msp_poll(&msp);
            if (msp.attitude_valid) {
                gravity_from_attitude(&msp, gravity);
                memcpy(rates, msp.rates_rad_s, sizeof(rates));
            }
        }

        {
            uint64_t observation_ms=monotonic_ms();
            float dt=last_observation_ms?(observation_ms-last_observation_ms)*0.001f:1.0f/30.0f;
            if(dt<0.01f)dt=0.01f;
            if(dt>0.2f)dt=0.2f;
            last_observation_ms=observation_ms;
            obs_frame(&obs_state, gravity, rates, uv, detection.valid,
                      detection.quad_ok, z_est, aspect, normal, 1.0f,dt,obs);
        }
        policy_forward(obs, action);
        policy_to_command(action, 2.8f, 10.0f, command);

        {
            int i, burst;
            uint16_t semantic[4] = {1500, 1500, 1500, 1000};
            block_reason=control_block_reason(&msp,valid_streak,monotonic_ms());
            if(msp.rc_count>=8)
                for(i=0;i<4;++i)baseline_aux[i]=msp.rc[4+i];
            for (i = 0; i < 4; ++i) rc_sent[4 + i] = baseline_aux[i];
            rc_sent[0] = 1500; rc_sent[1] = 1500; rc_sent[2] = 1500; rc_sent[3] = 1000;
            if (opt.output_mode == OUTPUT_POLICY && !block_reason) {
                float values[4] = {
                    1500.0f + 500.0f * action[1],
                    1500.0f + 500.0f * action[2],
                    1500.0f + 500.0f * action[3],
                    1500.0f + 500.0f * action[0]
                };
                for (i = 0; i < 4; ++i) {
                    if (values[i] < 1000.0f) values[i] = 1000.0f;
                    if (values[i] > 2000.0f) values[i] = 2000.0f;
                    semantic[i] = (uint16_t)(values[i] + 0.5f);
                }
            }
            if (output_enabled) map_primary_channels(&msp, semantic, rc_sent);
            {
                const float stopped[4]={-1.0f,0.0f,0.0f,0.0f};
                obs_push_action(&obs_state,
                    opt.output_mode==OUTPUT_POLICY && !block_reason ? action : stopped);
            }
            if (output_enabled) {
                /* Two refreshes per camera frame keep request load below the
                 * observed FC processing budget, avoiding queued old actions. */
                for (burst = 0; burst < 2; ++burst) {
                    if(msp_set_raw_rc(&msp, rc_sent)==0)++rc_tx_count;
                    else ++rc_tx_errors;
                    usleep(4000);
                    msp_poll(&msp);
                }
            }
        }

        now = monotonic_ms();
        if (now > last_frame_ms) {
            float instant = 1000.0f / (float)(now - last_frame_ms);
            fps = fps == 0.0f ? instant : 0.9f * fps + 0.1f * instant;
        }
        last_frame_ms = now;
        ++frame_number;

        if (frame_number % (unsigned)opt.log_every == 0 || opt.input_path) {
            log = rotate_log(log, opt.log_path);
            if (!log) break;
            fprintf(log,
                "{\"t_ms\":%llu,\"frame\":%u,\"fps\":%.2f,\"shadow\":%s,"
                "\"control_state\":\"%s\",\"rc_tx_count\":%u,\"rc_tx_errors\":%u,"
                "\"valid\":%d,\"quad\":%d,\"cx\":%.2f,\"cy\":%.2f,"
                "\"box\":[%d,%d,%d,%d],\"area\":%d,\"fill\":%.3f,"
                "\"yellow\":%.3f,\"contrast\":%.1f,\"uv\":[%.4f,%.4f],"
                "\"lamp_pair\":%d,\"lamp_px\":%.2f,"
                "\"z\":%.3f,\"att\":[%.1f,%.1f,%.1f],\"msp_age_ms\":%llu,"
                "\"action\":[%.5f,%.5f,%.5f,%.5f],"
                "\"proposed\":[%.4f,%.4f,%.4f,%.4f]}\n",
                (unsigned long long)(now - started), frame_number, fps,
                opt.output_mode==OUTPUT_SHADOW?"true":"false",
                block_reason?block_reason:"policy_active",rc_tx_count,rc_tx_errors,
                detection.valid, detection.quad_ok, detection.cx, detection.cy,
                detection.x0, detection.y0, detection.x1, detection.y1,
                detection.area, detection.fill, detection.yellow_ratio,
                detection.contrast, uv[0], uv[1], detection.lamp_pair, detection.lamp_length_px, z_est,
                msp.roll_deg, msp.pitch_deg, msp.yaw_deg,
                (unsigned long long)(msp.last_attitude_ms ? now - msp.last_attitude_ms : 0),
                action[0], action[1], action[2], action[3],
                command[0], command[1], command[2], command[3]);
        }

        if (now - last_status_ms >= 1000) {
            if (have_msp) {
                msp_request_rc(&msp);
                usleep(1500);
                msp_poll(&msp);
            }
            now=monotonic_ms();
            write_status(opt.status_path, now - started, frame_number, fps, &detection,
                         &msp, output_name, output_enabled);
            if(opt.status_path && *opt.status_path){
                FILE *health=fopen(opt.status_path,"a");
                if(health){
                    fprintf(health,"control_state=%s\ngyro_valid=%d\ngyro_age_ms=%llu\n"
                            "override_active=%d\nangle_active=%d\nfc_failsafe=%d\n"
                            "rc_tx_count=%u\nrc_tx_errors=%u\nrc_tx_hz=%.1f\n"
                            "rc_ack_count=%u\nrc_ack_hz=%.1f\nmodes_age_ms=%llu\n"
                            "sent_rc=%u,%u,%u,%u,%u,%u,%u,%u\n",
                            block_reason?block_reason:"policy_active",msp.imu_valid,
                            (unsigned long long)(msp.last_imu_ms?now-msp.last_imu_ms:0),
                            msp_mode_active(&msp,50),msp_mode_active(&msp,1),msp_mode_active(&msp,27),
                            rc_tx_count,rc_tx_errors,now>started?1000.0f*rc_tx_count/(now-started):0.0f,
                            msp.rc_ack_count,now>started?1000.0f*msp.rc_ack_count/(now-started):0.0f,
                            (unsigned long long)(msp.last_modes_ms?now-msp.last_modes_ms:0),
                            rc_sent[0],rc_sent[1],rc_sent[2],rc_sent[3],rc_sent[4],rc_sent[5],rc_sent[6],rc_sent[7]);
                    fclose(health);
                }
            }
            last_status_ms = now;
        }
        if (opt.input_path) break;
        if (opt.frames > 0 && frame_number >= (unsigned)opt.frames) break;
    }

    if (have_capture) capture_close(&capture);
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
    if (log && log != stdout) fclose(log);
    return 0;
}
