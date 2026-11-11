/* Small, camera-only CIF capture probe for Luckfox Pico / Pico Mini.
 * It deliberately does not access MCU SRAM, IMU, ISP controls, or networking.
 * Usage: capture_raw10 [video-node] [width] [height] [frames] [output.raw]
 */
#define _FILE_OFFSET_BITS 64
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

struct capture_buffer { void *address; size_t length; };

static int xioctl(int fd, unsigned long request, void *arg)
{
    int ret;
    do { ret = ioctl(fd, request, arg); } while (ret < 0 && errno == EINTR);
    return ret;
}

static long long now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

int main(int argc, char **argv)
{
    const char *node = argc > 1 ? argv[1] : "/dev/video0";
    unsigned width = argc > 2 ? (unsigned)strtoul(argv[2], NULL, 10) : 320;
    unsigned height = argc > 3 ? (unsigned)strtoul(argv[3], NULL, 10) : 240;
    unsigned frames = argc > 4 ? (unsigned)strtoul(argv[4], NULL, 10) : 1;
    const char *path = argc > 5 ? argv[5] : "/tmp/camera.raw10";
    if (!width || !height || !frames) {
        fprintf(stderr, "width, height and frames must be positive\n");
        return 2;
    }

    int fd = open(node, O_RDWR | O_NONBLOCK);
    if (fd < 0) { perror("open video node"); return 1; }
    struct v4l2_capability cap;
    memset(&cap, 0, sizeof cap);
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) { perror("VIDIOC_QUERYCAP"); close(fd); return 1; }
    printf("device=%s driver=%s card=%s\n", node, cap.driver, cap.card);
    if (!(cap.capabilities & V4L2_CAP_STREAMING)) {
        fprintf(stderr, "device does not support streaming\n"); close(fd); return 1;
    }

    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof fmt);
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width = width;
    fmt.fmt.pix_mp.height = height;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_SRGGB10;
    fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) { perror("VIDIOC_S_FMT"); close(fd); return 1; }
    if (xioctl(fd, VIDIOC_G_FMT, &fmt) < 0) { perror("VIDIOC_G_FMT"); close(fd); return 1; }
    width = fmt.fmt.pix_mp.width;
    height = fmt.fmt.pix_mp.height;
    unsigned stride = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    printf("format=%c%c%c%c size=%ux%u stride=%u sizeimage=%u planes=%u\n",
           (char)(fmt.fmt.pix_mp.pixelformat & 255),
           (char)((fmt.fmt.pix_mp.pixelformat >> 8) & 255),
           (char)((fmt.fmt.pix_mp.pixelformat >> 16) & 255),
           (char)((fmt.fmt.pix_mp.pixelformat >> 24) & 255),
           width, height, stride, fmt.fmt.pix_mp.plane_fmt[0].sizeimage,
           fmt.fmt.pix_mp.num_planes);

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof req);
    /* Keep CMA use small on 32 MiB Linux configurations (with MCU carve-outs). */
    req.count = 2;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0) { perror("VIDIOC_REQBUFS"); close(fd); return 1; }
    if (req.count < 2) { fprintf(stderr, "driver allocated too few buffers\n"); close(fd); return 1; }
    struct capture_buffer *buffers = calloc(req.count, sizeof *buffers);
    if (!buffers) { perror("calloc"); close(fd); return 1; }

    for (unsigned i = 0; i < req.count; i++) {
        struct v4l2_plane plane[VIDEO_MAX_PLANES];
        struct v4l2_buffer b;
        memset(plane, 0, sizeof plane); memset(&b, 0, sizeof b);
        b.type = req.type; b.memory = req.memory; b.index = i;
        b.m.planes = plane; b.length = VIDEO_MAX_PLANES;
        if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) { perror("VIDIOC_QUERYBUF"); goto fail; }
        if (b.length < 1 || plane[0].length == 0) { fprintf(stderr, "driver returned no image plane\n"); goto fail; }
        buffers[i].length = plane[0].length;
        buffers[i].address = mmap(NULL, plane[0].length, PROT_READ | PROT_WRITE,
                                  MAP_SHARED, fd, plane[0].m.mem_offset);
        if (buffers[i].address == MAP_FAILED) { perror("mmap capture buffer"); goto fail; }
        memset(plane, 0, sizeof plane); memset(&b, 0, sizeof b);
        b.type = req.type; b.memory = req.memory; b.index = i;
        b.m.planes = plane; b.length = VIDEO_MAX_PLANES;
        if (xioctl(fd, VIDIOC_QBUF, &b) < 0) { perror("VIDIOC_QBUF"); goto fail; }
    }

    enum v4l2_buf_type type = req.type;
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) { perror("VIDIOC_STREAMON"); goto fail; }
    FILE *out = fopen(path, "wb");
    if (!out) { perror("open output"); xioctl(fd, VIDIOC_STREAMOFF, &type); goto fail; }
    printf("capture started: 0/%u frames -> %s\n", frames, path);
    fflush(stdout);
    unsigned completed = 0;
    long long capture_started = now_ms();
    long long deadline = now_ms() + 15000;
    long long next_wait_report = capture_started + 1000;
    unsigned report_step = frames / 20;
    if (report_step == 0) report_step = 1;
    while (completed < frames && now_ms() < deadline) {
        long long now = now_ms();
        if (now >= next_wait_report) {
            unsigned waited = (unsigned)(now - capture_started);
            unsigned pct = waited >= 15000 ? 100 : waited * 100 / 15000;
            unsigned filled = pct / 5;
            printf("frame wait [%.*s%.*s] %3u%% %us/15s\n",
                   (int)filled, "####################",
                   (int)(20 - filled), "--------------------",
                   pct, waited / 1000);
            fflush(stdout);
            next_wait_report = now + 1000;
        }
        struct v4l2_plane plane[VIDEO_MAX_PLANES];
        struct v4l2_buffer b;
        memset(plane, 0, sizeof plane); memset(&b, 0, sizeof b);
        b.type = req.type; b.memory = req.memory; b.m.planes = plane;
        b.length = VIDEO_MAX_PLANES;
        if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) {
            if (errno == EAGAIN) { usleep(10000); continue; }
            perror("VIDIOC_DQBUF"); break;
        }
        if (b.index >= req.count || plane[0].bytesused > buffers[b.index].length) {
            fprintf(stderr, "invalid dequeued buffer metadata\n"); break;
        }
        size_t n = plane[0].bytesused;
        if (fwrite(buffers[b.index].address, 1, n, out) != n) { perror("write raw frame"); break; }
        fflush(out);
        completed++;
        if (completed % report_step == 0 || completed == frames) {
            unsigned pct = completed * 100 / frames;
            unsigned filled = pct / 5;
            printf("progress [%.*s%.*s] %3u%% %u/%u frames, last=%zu bytes, seq=%u, flags=0x%x\n",
                   (int)filled, "####################",
                   (int)(20 - filled), "--------------------",
                   pct, completed, frames, n, b.sequence, b.flags);
            fflush(stdout);
        }
        if (xioctl(fd, VIDIOC_QBUF, &b) < 0) { perror("VIDIOC_QBUF requeue"); break; }
    }
    fclose(out);
    xioctl(fd, VIDIOC_STREAMOFF, &type);
    long long capture_elapsed = now_ms() - capture_started;
    for (unsigned i = 0; i < req.count; i++)
        if (buffers[i].address && buffers[i].address != MAP_FAILED) munmap(buffers[i].address, buffers[i].length);
    free(buffers); close(fd);
    if (completed != frames) {
        fprintf(stderr, "capture incomplete: %u/%u frames\n", completed, frames);
        return 1;
    }
    printf("capture complete: %ux%u RAW10, stride=%u, %u frames in %lld ms (%.1f fps)\n",
           width, height, stride, frames, capture_elapsed,
           capture_elapsed > 0 ? 1000.0 * frames / capture_elapsed : 0.0);
    return 0;

fail:
    for (unsigned i = 0; i < req.count; i++)
        if (buffers[i].address && buffers[i].address != MAP_FAILED) munmap(buffers[i].address, buffers[i].length);
    free(buffers); close(fd); return 1;
}
