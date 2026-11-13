#include "msp.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define MSP_API_VERSION 1
#define MSP_FC_VARIANT 2
#define MSP_FC_VERSION 3
#define MSP_BOARD_INFO 4
#define MSP_RX_MAP 64
#define MSP_RC 105
#define MSP_RAW_IMU 102
#define MSP_ACTIVEBOXES 113
#define MSP_BOXIDS 119
#define MSP_ATTITUDE 108
#define MSP_SET_RAW_RC 200

enum {
    RX_DOLLAR, RX_TYPE, RX_DIRECTION, RX_V1_SIZE, RX_V1_CMD, RX_V1_PAYLOAD,
    RX_V1_CHECKSUM, RX_V2_FLAGS, RX_V2_CMD_LO, RX_V2_CMD_HI, RX_V2_SIZE_LO,
    RX_V2_SIZE_HI, RX_V2_PAYLOAD, RX_V2_CHECKSUM
};

static uint64_t monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static uint8_t crc8_dvb_s2(uint8_t crc, uint8_t value)
{
    int i;
    crc ^= value;
    for (i = 0; i < 8; ++i)
        crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    return crc;
}

static int16_t le_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void handle_message(MspClient *msp)
{
    uint64_t now = monotonic_ms();
    const uint8_t *p = msp->payload;
    msp->last_rx_ms = now;
    ++msp->replies;
    msp->last_message_length = msp->length;
    if(msp->command==MSP_SET_RAW_RC){++msp->rc_ack_count;msp->last_rc_ack_ms=now;}

    if (msp->command == MSP_API_VERSION && msp->length >= 3) {
        msp->api_major = p[1];
        msp->api_minor = p[2];
        msp->last_identity_ms = now;
    } else if (msp->command == MSP_FC_VARIANT && msp->length >= 4) {
        memcpy(msp->fc_variant, p, 4);
        msp->fc_variant[4] = '\0';
        msp->last_identity_ms = now;
    } else if (msp->command == MSP_FC_VERSION && msp->length >= 3) {
        msp->fc_major = p[0];
        msp->fc_minor = p[1];
        msp->fc_patch = p[2];
        msp->last_identity_ms = now;
    } else if (msp->command == MSP_BOARD_INFO && msp->length >= 4) {
        unsigned n = msp->length < 32 ? msp->length : 32;
        memcpy(msp->board, p, n);
        msp->board[n] = '\0';
        msp->last_identity_ms = now;
    } else if (msp->command == MSP_ATTITUDE && msp->length >= 6) {
        float roll = (float)le_i16(p) * 0.1f;
        float pitch = (float)le_i16(p + 2) * 0.1f;
        float yaw = (float)le_i16(p + 4);
        msp->prev_roll_deg = roll;
        msp->prev_pitch_deg = pitch;
        msp->prev_yaw_deg = yaw;
        msp->prev_attitude_ms = now;
        msp->roll_deg = roll;
        msp->pitch_deg = pitch;
        msp->yaw_deg = yaw;
        msp->last_attitude_ms = now;
        msp->attitude_valid = 1;
    } else if (msp->command == MSP_RAW_IMU && msp->length >= 18) {
        int i;
        /* iNAV 10 emits gyroRateDps(), already in degrees/second. */
        for(i=0;i<3;++i) msp->rates_rad_s[i]=(float)le_i16(p+6+2*i)*0.01745329251994329577f;
        msp->imu_valid=1;
        msp->last_imu_ms=now;
    } else if (msp->command == MSP_BOXIDS && msp->length <= sizeof(msp->box_ids)) {
        memcpy(msp->box_ids,p,msp->length);
        msp->box_count=msp->length;
    } else if (msp->command == MSP_ACTIVEBOXES && msp->length <= sizeof(msp->active_modes)) {
        memcpy(msp->active_modes,p,msp->length);
        msp->active_modes_length=msp->length;
        msp->last_modes_ms=now;
    } else if (msp->command == MSP_RC && msp->length >= 2) {
        int i;
        msp->rc_count = msp->length / 2;
        if (msp->rc_count > 16) msp->rc_count = 16;
        for (i = 0; i < msp->rc_count; ++i)
            msp->rc[i] = (uint16_t)p[i * 2] | ((uint16_t)p[i * 2 + 1] << 8);
        msp->last_rc_ms = now;
    } else if (msp->command == 0x2002 && msp->length >= 24) {
        /* MSP2_INAV_ANALOG: flags, voltage uint16 in 0.01 V, ... */
        msp->battery_cells=p[0]>>4;
        msp->battery_volts=((unsigned)p[1]|((unsigned)p[2]<<8))*0.01f;
        msp->battery_valid=1;msp->last_battery_ms=now;
    } else if (msp->command == 111 && msp->length >= 11) {
        msp->rc_expo=p[1];memcpy(msp->rates,p+2,3);msp->yaw_expo=p[10];
        msp->tuning_valid=1;msp->last_tuning_ms=now;
    } else if (msp->command == 125 && msp->length >= 5) {
        msp->deadband=p[0];msp->yaw_deadband=p[1];
        msp->deadband_valid=1;msp->last_deadband_ms=now;
    } else if (msp->command == 0x2060 && msp->length == 6) {
        memcpy(msp->rate_dynamics,p,6);
        msp->dynamics_valid=1;msp->last_dynamics_ms=now;
    } else if (msp->command == MSP_RX_MAP && msp->length >= 4) {
        unsigned n = msp->length < sizeof(msp->rc_map) ?
                     msp->length : sizeof(msp->rc_map);
        memcpy(msp->rc_map, p, n);
        msp->rc_map_count = (int)n;
    }
}

static void reset_parser(MspClient *msp)
{
    msp->state = RX_DOLLAR;
    msp->offset = 0;
    msp->length = 0;
    msp->checksum = 0;
}

static void parse_byte(MspClient *msp, uint8_t b)
{
    switch (msp->state) {
    case RX_DOLLAR:
        if (b == '$') msp->state = RX_TYPE;
        break;
    case RX_TYPE:
        if (b == 'M') { msp->version = 1; msp->state = RX_DIRECTION; }
        else if (b == 'X') { msp->version = 2; msp->state = RX_DIRECTION; }
        else reset_parser(msp);
        break;
    case RX_DIRECTION:
        if (b == '>' || b == '!') {
            msp->direction = b;
            msp->state = msp->version == 1 ? RX_V1_SIZE : RX_V2_FLAGS;
        } else reset_parser(msp);
        break;
    case RX_V1_SIZE:
        msp->length = b; msp->checksum = b; msp->offset = 0; msp->state = RX_V1_CMD; break;
    case RX_V1_CMD:
        msp->command = b; msp->checksum ^= b;
        msp->state = msp->length ? RX_V1_PAYLOAD : RX_V1_CHECKSUM; break;
    case RX_V1_PAYLOAD:
        if (msp->offset < sizeof(msp->payload)) msp->payload[msp->offset] = b;
        ++msp->offset; msp->checksum ^= b;
        if (msp->offset >= msp->length) msp->state = RX_V1_CHECKSUM;
        break;
    case RX_V1_CHECKSUM:
        if (b == msp->checksum && msp->length <= sizeof(msp->payload) && msp->direction == '>')
            handle_message(msp);
        else if (b != msp->checksum) ++msp->errors;
        reset_parser(msp);
        break;
    case RX_V2_FLAGS:
        msp->flags = b; msp->checksum = crc8_dvb_s2(0, b); msp->state = RX_V2_CMD_LO; break;
    case RX_V2_CMD_LO:
        msp->command = b; msp->checksum = crc8_dvb_s2(msp->checksum, b); msp->state = RX_V2_CMD_HI; break;
    case RX_V2_CMD_HI:
        msp->command |= (uint16_t)b << 8; msp->checksum = crc8_dvb_s2(msp->checksum, b); msp->state = RX_V2_SIZE_LO; break;
    case RX_V2_SIZE_LO:
        msp->length = b; msp->checksum = crc8_dvb_s2(msp->checksum, b); msp->state = RX_V2_SIZE_HI; break;
    case RX_V2_SIZE_HI:
        msp->length |= (uint16_t)b << 8; msp->checksum = crc8_dvb_s2(msp->checksum, b); msp->offset = 0;
        if (msp->length > sizeof(msp->payload)) { ++msp->errors; reset_parser(msp); }
        else msp->state = msp->length ? RX_V2_PAYLOAD : RX_V2_CHECKSUM;
        break;
    case RX_V2_PAYLOAD:
        msp->payload[msp->offset++] = b; msp->checksum = crc8_dvb_s2(msp->checksum, b);
        if (msp->offset >= msp->length) msp->state = RX_V2_CHECKSUM;
        break;
    case RX_V2_CHECKSUM:
        if (b == msp->checksum && msp->direction == '>') handle_message(msp);
        else if (b != msp->checksum) ++msp->errors;
        reset_parser(msp);
        break;
    default:
        reset_parser(msp);
    }
}

int msp_open(MspClient *msp, const char *device)
{
    struct termios tio;
    memset(msp, 0, sizeof(*msp));
    msp->fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (msp->fd < 0) return -1;
    if (tcgetattr(msp->fd, &tio) != 0) goto fail;
    cfmakeraw(&tio);
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    tio.c_cflag = (tio.c_cflag & ~CSIZE) | CS8;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(msp->fd, TCSANOW, &tio) != 0) goto fail;
    tcflush(msp->fd, TCIOFLUSH);
    reset_parser(msp);
    return 0;
fail:
    close(msp->fd);
    msp->fd = -1;
    return -1;
}

void msp_close(MspClient *msp)
{
    if (msp->fd >= 0) close(msp->fd);
    msp->fd = -1;
}

static int msp_send_v1(MspClient *msp, uint16_t command,
                       const uint8_t *payload, uint8_t length)
{
    uint8_t packet[6 + 32];
    uint8_t checksum;
    int i;
    ssize_t n;
    if (msp->fd < 0 || command > 255 || length > 32) return -1;
    packet[0] = '$'; packet[1] = 'M'; packet[2] = '<';
    packet[3] = length; packet[4] = (uint8_t)command;
    checksum = packet[3] ^ packet[4];
    for (i = 0; i < length; ++i) {
        packet[5 + i] = payload[i];
        checksum ^= payload[i];
    }
    packet[5 + length] = checksum;
    n = write(msp->fd, packet, (size_t)length + 6);
    return n == (ssize_t)length + 6 ? 0 : -1;
}

int msp_send_request(MspClient *msp, uint16_t command)
{
    if(command<=255)return msp_send_v1(msp, command, NULL, 0);
    {
        uint8_t packet[9]={'$','X','<',0,(uint8_t)command,(uint8_t)(command>>8),0,0,0};
        int i;
        if(msp->fd<0)return -1;
        for(i=3;i<8;++i)packet[8]=crc8_dvb_s2(packet[8],packet[i]);
        return write(msp->fd,packet,sizeof(packet))==(ssize_t)sizeof(packet)?0:-1;
    }
}

int msp_set_raw_rc(MspClient *msp, const uint16_t channels[8])
{
    uint8_t payload[16];
    int i;
    for (i = 0; i < 8; ++i) {
        payload[i * 2] = (uint8_t)(channels[i] & 0xff);
        payload[i * 2 + 1] = (uint8_t)(channels[i] >> 8);
    }
    return msp_send_v1(msp, MSP_SET_RAW_RC, payload, sizeof(payload));
}

int msp_poll(MspClient *msp)
{
    uint8_t buf[256];
    int count = 0;
    ssize_t n;
    if (msp->fd < 0) return -1;
    do {
        n = read(msp->fd, buf, sizeof(buf));
        if (n > 0) {
            ssize_t i;
            count += (int)n;
            for (i = 0; i < n; ++i) parse_byte(msp, buf[i]);
        }
    } while (n > 0);
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return -1;
    return count;
}

void msp_request_identity(MspClient *msp)
{
    msp_send_request(msp, MSP_API_VERSION);
    usleep(3000);
    msp_send_request(msp, MSP_FC_VARIANT);
    usleep(3000);
    msp_send_request(msp, MSP_FC_VERSION);
    usleep(3000);
    msp_send_request(msp, MSP_BOARD_INFO);
}

void msp_request_telemetry(MspClient *msp)
{
    msp_send_request(msp, MSP_ATTITUDE);
    msp_send_request(msp, MSP_RAW_IMU);
}

void msp_request_modes(MspClient *msp)
{
    if(!msp->box_count)msp_send_request(msp,MSP_BOXIDS);
    msp_send_request(msp,MSP_ACTIVEBOXES);
}

int msp_mode_active(const MspClient *msp,int permanent_id)
{
    int i;
    for(i=0;i<msp->box_count;++i)
        if(msp->box_ids[i]==permanent_id && i/8<msp->active_modes_length)
            return (msp->active_modes[i/8]>>(i%8))&1;
    return 0;
}

void msp_request_rc(MspClient *msp)
{
    msp_send_request(msp, MSP_RC);
}

void msp_request_rx_map(MspClient *msp)
{
    msp_send_request(msp, MSP_RX_MAP);
}
