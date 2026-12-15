#define _DEFAULT_SOURCE
#include "mtf02.h"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#define MSP2_HEADER_SIZE 8
#define MSP2_FRAME_OVERHEAD 9U
#define MICOLINK_HEADER_SIZE 6U
#define MICOLINK_FRAME_OVERHEAD 7U

static uint16_t read_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | (uint16_t)p[1] << 8;
}

static int16_t read_i16(const uint8_t *p)
{
    return (int16_t)read_u16(p);
}

static uint32_t read_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 |
           (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static int32_t read_i32(const uint8_t *p)
{
    return (int32_t)read_u32(p);
}

static uint8_t crc8_dvb_s2(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (unsigned bit = 0; bit < 8; ++bit)
        crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    return crc;
}

static void parser_reset(Mtf02 *sensor)
{
    sensor->frame_length = 0;
    sensor->expected_length = 0;
}

static int decode_frame(Mtf02 *sensor, uint64_t now_us)
{
    const uint64_t now_ms = now_us / 1000ULL;
    const uint8_t *header = sensor->frame + 3;
    const uint8_t *payload = sensor->frame + MSP2_HEADER_SIZE;
    const uint16_t command = read_u16(header + 1);
    const uint16_t payload_length = read_u16(header + 3);

    if ((unsigned)payload_length + MSP2_FRAME_OVERHEAD != sensor->expected_length) {
        ++sensor->malformed_frames;
        return 0;
    }
    if (payload_length > MTF02_MAX_PAYLOAD_SIZE) {
        ++sensor->malformed_frames;
        return 0;
    }

    uint8_t crc = 0;
    for (unsigned i = 3; i + 1 < sensor->expected_length; ++i)
        crc = crc8_dvb_s2(crc, sensor->frame[i]);
    if (crc != sensor->frame[sensor->expected_length - 1]) {
        ++sensor->checksum_errors;
        return 0;
    }
    ++sensor->frames;

    if (command == MSP2_SENSOR_RANGEFINDER) {
        if (payload_length != 5) {
            ++sensor->malformed_frames;
            return 0;
        }
        sensor->protocol = MTF02_PROTO_MSPV2;
        sensor->sample.range_quality = payload[0];
        sensor->sample.distance_mm = read_i32(payload + 1);
        sensor->last_range_received_ms = now_ms;
        ++sensor->range_frames;
        return 1;
    }
    if (command == MSP2_SENSOR_OPTIC_FLOW) {
        if (payload_length != 9) {
            ++sensor->malformed_frames;
            return 0;
        }
        sensor->protocol = MTF02_PROTO_MSPV2;
        if (sensor->last_flow_received_us && now_us >= sensor->last_flow_received_us + 1000ULL) {
            sensor->sample.flow_delta_us = now_us - sensor->last_flow_received_us;
            sensor->sample.flow_delta_ms = (sensor->sample.flow_delta_us + 500ULL) / 1000ULL;
        } else {
            sensor->sample.flow_delta_us = 0;
            sensor->sample.flow_delta_ms = 0;
        }
        sensor->sample.flow_quality = payload[0];
        sensor->sample.flow_x = read_i32(payload + 1);
        sensor->sample.flow_y = read_i32(payload + 5);
        sensor->last_flow_received_ms = now_ms;
        sensor->last_flow_received_us = now_us;
        ++sensor->flow_frames;
        return 1;
    }

    ++sensor->ignored_frames;
    return 0;
}

static int decode_micolink_frame(Mtf02 *sensor, uint64_t now_us)
{
    const uint64_t now_ms = now_us / 1000ULL;
    const uint8_t msg_id = sensor->frame[3];
    const uint8_t payload_length = sensor->frame[5];
    const uint8_t *payload = sensor->frame + MICOLINK_HEADER_SIZE;

    if ((unsigned)payload_length + MICOLINK_FRAME_OVERHEAD != sensor->expected_length ||
        payload_length > MTF02_MAX_PAYLOAD_SIZE) {
        ++sensor->malformed_frames;
        return 0;
    }

    uint8_t sum = 0;
    for (unsigned i = 0; i + 1 < sensor->expected_length; ++i)
        sum = (uint8_t)(sum + sensor->frame[i]);
    if (sum != sensor->frame[sensor->expected_length - 1]) {
        ++sensor->checksum_errors;
        return 0;
    }
    ++sensor->frames;

    if (msg_id != MICOLINK_MSG_ID_RANGE_SENSOR) {
        ++sensor->ignored_frames;
        return 0;
    }
    if (payload_length != 20) {
        ++sensor->malformed_frames;
        return 0;
    }

    const uint32_t dev_time_ms = read_u32(payload + 0);
    const uint32_t dist_mm = read_u32(payload + 4);
    const uint8_t tof_status = payload[10];
    const int16_t flow_vx = read_i16(payload + 12);
    const int16_t flow_vy = read_i16(payload + 14);
    const uint8_t flow_quality = payload[16];
    const uint8_t flow_status = payload[17];

    sensor->protocol = MTF02_PROTO_MICOLINK;

    if (tof_status == 1 && dist_mm > 0 && dist_mm <= 100000U) {
        sensor->sample.distance_mm = (int32_t)dist_mm;
        sensor->sample.range_quality = 255;
    } else {
        sensor->sample.distance_mm = -1;
        sensor->sample.range_quality = 0;
    }
    sensor->last_range_received_ms = now_ms;
    ++sensor->range_frames;

    uint32_t dev_dt_ms = sensor->last_flow_received_us ? (uint32_t)(dev_time_ms - sensor->last_micolink_time_ms) : 0U;
    if (dev_dt_ms >= 1U && dev_dt_ms <= 200U) {
        sensor->sample.flow_delta_ms = dev_dt_ms;
        sensor->sample.flow_delta_us = (uint64_t)dev_dt_ms * 1000ULL;
    } else if (sensor->last_flow_received_us && now_us >= sensor->last_flow_received_us + 1000ULL) {
        sensor->sample.flow_delta_us = now_us - sensor->last_flow_received_us;
        sensor->sample.flow_delta_ms = (sensor->sample.flow_delta_us + 500ULL) / 1000ULL;
    } else {
        sensor->sample.flow_delta_us = 0;
        sensor->sample.flow_delta_ms = 0;
    }
    sensor->sample.flow_x = flow_vx;
    sensor->sample.flow_y = flow_vy;
    sensor->sample.flow_quality = (flow_status == 1) ? flow_quality : 0;
    sensor->last_micolink_time_ms = dev_time_ms;
    sensor->last_flow_received_ms = now_ms;
    sensor->last_flow_received_us = now_us;
    ++sensor->flow_frames;
    return 1;
}

int mtf02_open(Mtf02 *sensor, const char *device)
{
    struct termios options;
    int fd;

    memset(sensor, 0, sizeof(*sensor));
    sensor->fd = -1;
    sensor->flow_scale = MTF02_DEFAULT_FLOW_SCALE;
    sensor->flow_scale_x = 0.0f;
    sensor->flow_scale_y = 0.0f;
    sensor->flow_delay_ms = MTF02_DEFAULT_FLOW_DELAY_MS;
    sensor->has_flow_delay = 1;
    fd = open(device, O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return -1;
    if (tcgetattr(fd, &options) < 0) goto fail;
    cfmakeraw(&options);
    options.c_cflag |= CLOCAL | CREAD;
    options.c_cflag &= ~(CSTOPB | PARENB | CSIZE);
    options.c_cflag |= CS8;
#ifdef CRTSCTS
    options.c_cflag &= ~CRTSCTS;
#endif
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;
    if (cfsetispeed(&options, B115200) < 0 ||
        cfsetospeed(&options, B115200) < 0 ||
        tcsetattr(fd, TCSANOW, &options) < 0) goto fail;
    if (tcflush(fd, TCIFLUSH) < 0) goto fail;
    sensor->fd = fd;
    return 0;

fail:
    close(fd);
    return -1;
}

void mtf02_close(Mtf02 *sensor)
{
    if (sensor->fd >= 0) close(sensor->fd);
    sensor->fd = -1;
}

int mtf02_feed_us(Mtf02 *sensor, uint8_t byte, uint64_t now_us)
{
    const uint64_t now_ms = now_us / 1000ULL;
    int accepted = 0;
    ++sensor->rx_bytes;
    if (sensor->frame_length && (now_ms < sensor->last_byte_ms ||
        now_ms - sensor->last_byte_ms > MTF02_MAX_AGE_MS)) {
        ++sensor->malformed_frames;
        parser_reset(sensor);
    }
    sensor->last_byte_ms = now_ms;

    if (!sensor->frame_length) {
        if (byte == '$' || byte == MICOLINK_HEAD) {
            sensor->frame[0] = byte;
            sensor->frame_length = 1;
        }
        return 0;
    }

    if (sensor->frame_length >= sizeof(sensor->frame)) {
        ++sensor->malformed_frames;
        parser_reset(sensor);
        if (byte == '$' || byte == MICOLINK_HEAD) {
            sensor->frame[0] = byte;
            sensor->frame_length = 1;
        }
        return 0;
    }
    sensor->frame[sensor->frame_length++] = byte;

    if (sensor->frame[0] == MICOLINK_HEAD) {
        if (sensor->frame_length == MICOLINK_HEADER_SIZE) {
            const uint8_t payload_length = sensor->frame[5];
            if (payload_length > MTF02_MAX_PAYLOAD_SIZE) {
                ++sensor->malformed_frames;
                parser_reset(sensor);
                return 0;
            }
            sensor->expected_length = (unsigned)payload_length + MICOLINK_FRAME_OVERHEAD;
        }
        if (sensor->expected_length && sensor->frame_length == sensor->expected_length)
            accepted = decode_micolink_frame(sensor, now_us);
        if (sensor->expected_length && sensor->frame_length >= sensor->expected_length)
            parser_reset(sensor);
        return accepted;
    }

    if (sensor->frame_length == 2 && byte != 'X') {
        ++sensor->malformed_frames;
        parser_reset(sensor);
        if (byte == '$' || byte == MICOLINK_HEAD) {
            sensor->frame[0] = byte;
            sensor->frame_length = 1;
        }
        return 0;
    }
    if (sensor->frame_length == 3 && byte != '<') {
        ++sensor->malformed_frames;
        parser_reset(sensor);
        if (byte == '$' || byte == MICOLINK_HEAD) {
            sensor->frame[0] = byte;
            sensor->frame_length = 1;
        }
        return 0;
    }
    if (sensor->frame_length == MSP2_HEADER_SIZE) {
        const uint16_t payload_length = read_u16(sensor->frame + 6);
        if (payload_length > MTF02_MAX_PAYLOAD_SIZE) {
            ++sensor->malformed_frames;
            parser_reset(sensor);
            return 0;
        }
        sensor->expected_length = payload_length + MSP2_FRAME_OVERHEAD;
    }
    if (sensor->expected_length && sensor->frame_length == sensor->expected_length)
        accepted = decode_frame(sensor, now_us);
    if (sensor->expected_length && sensor->frame_length >= sensor->expected_length)
        parser_reset(sensor);

    return accepted;
}

int mtf02_feed(Mtf02 *sensor, uint8_t byte, uint64_t now_ms)
{
    return mtf02_feed_us(sensor, byte, now_ms * 1000ULL);
}

int mtf02_poll_us(Mtf02 *sensor, uint64_t now_us)
{
    uint8_t buffer[128];
    int packets = 0;

    if (sensor->fd < 0) return -1;
    /* Bound work per camera iteration, even if a noisy UART never becomes idle. */
    for (unsigned batch = 0; batch < 32; ++batch) {
        ssize_t count = read(sensor->fd, buffer, sizeof(buffer));
        if (count < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            ++sensor->io_errors;
            return -1;
        }
        if (count == 0) break;
        for (ssize_t i = 0; i < count; ++i)
            packets += mtf02_feed_us(sensor, buffer[i], now_us);
    }
    return packets;
}

int mtf02_poll(Mtf02 *sensor, uint64_t now_ms)
{
    return mtf02_poll_us(sensor, now_ms * 1000ULL);
}

int mtf02_read(const Mtf02 *sensor, uint64_t now_ms,
               uint64_t max_age_ms, Mtf02Sample *sample)
{
    *sample = sensor->sample;
    sample->valid = 0;
    sample->range_valid = 0;
    sample->has_flow_delay = sensor->has_flow_delay;
    sample->flow_delay_ms = sensor->has_flow_delay ? sensor->flow_delay_ms : 0.0f;
    sample->received_ms = sensor->last_flow_received_ms;
    sample->received_us = sensor->last_flow_received_us;
    sample->range_received_ms = sensor->last_range_received_ms;
    if (sensor->last_range_received_ms && now_ms >= sensor->last_range_received_ms &&
        now_ms - sensor->last_range_received_ms <= max_age_ms)
        sample->range_valid = 1;
    if (!sensor->last_flow_received_ms || !sample->range_valid ||
        now_ms < sensor->last_flow_received_ms ||
        now_ms - sensor->last_flow_received_ms > max_age_ms ||
        !sensor->sample.flow_delta_ms || sensor->sample.flow_delta_ms > max_age_ms)
        return -1;
    if (sensor->protocol == MTF02_PROTO_MICOLINK) {
        /* Micolink flow_vel_x/y are nominal cm/s at 1 m (= 0.01 rad/s),
         * calibrated either via WebUI bench scale (>20, fitted against dt=20.4 ms
         * in MSPv2 counts/deg convention, e.g. 69.23 -> 0.01236 rad/s per unit)
         * or direct multiplier [0.2, 3.0]; default MSPv2 4.0 keeps nominal 0.01. */
        float sx = (sensor->flow_scale_x > 0.01f && sensor->flow_scale_x <= 10000.0f)
                       ? sensor->flow_scale_x : sensor->flow_scale;
        float sy = (sensor->flow_scale_y > 0.01f && sensor->flow_scale_y <= 10000.0f)
                       ? sensor->flow_scale_y : sensor->flow_scale;
        float gx = (sx > 20.0f) ? (0.01745329251994329577f / (sx * 0.0204f))
                 : (sx >= 0.2f && sx <= 3.0f) ? (0.01f * sx) : 0.01f;
        float gy = (sy > 20.0f) ? (0.01745329251994329577f / (sy * 0.0204f))
                 : (sy >= 0.2f && sy <= 3.0f) ? (0.01f * sy) : 0.01f;
        sample->flow_rate_x_rad_s = (float)sample->flow_x * gx;
        sample->flow_rate_y_rad_s = (float)sample->flow_y * gy;
        sample->valid = 1;
        return 0;
    }
    /* MSP carries integrated raw counts, not Micolink cm/s at one metre.
     * INAV opflow_scale is counts/degree; the module provides no timestamp.
     * Use microsecond reception intervals when available to eliminate 1 ms
     * integer truncation noise (~5% at 49 Hz), rejecting first/batched samples. */
    float scale_x = (sensor->flow_scale_x > 0.01f && sensor->flow_scale_x <= 10000.0f)
                        ? sensor->flow_scale_x : sensor->flow_scale;
    float scale_y = (sensor->flow_scale_y > 0.01f && sensor->flow_scale_y <= 10000.0f)
                        ? sensor->flow_scale_y : sensor->flow_scale;
    if (!(scale_x > 0.01f && scale_x <= 10000.0f && scale_y > 0.01f && scale_y <= 10000.0f)) return -1;
    float dt_s = sample->flow_delta_us >= 1000ULL ?
                 (float)sample->flow_delta_us * 1e-6f :
                 (float)sample->flow_delta_ms * 1e-3f;
    sample->flow_rate_x_rad_s = sample->flow_x * (0.01745329251994329577f / (scale_x * dt_s));
    sample->flow_rate_y_rad_s = sample->flow_y * (0.01745329251994329577f / (scale_y * dt_s));
    sample->valid = 1;
    return 0;
}
