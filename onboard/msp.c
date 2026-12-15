#include "msp.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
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
#define MSP_ACTIVEBOXES 113
#define MSP_BOXIDS 119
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

static uint32_t le_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}

static void handle_snapshot(MspClient *m, uint64_t now)
{
    const uint8_t *p=m->payload;
    if(m->length!=36 || p[0]!=2) {++m->snapshot_rejected;return;}
    uint32_t id=le_u32(p+32);
    uint64_t requested=0;
    for(unsigned i=0;i<MSP_SNAPSHOT_PENDING;++i) {
        if(m->snapshot_pending[i].id==id && m->snapshot_pending[i].sent_ms) {
            requested=m->snapshot_pending[i].sent_ms;
            m->snapshot_pending[i].sent_ms=0;
            break;
        }
    }
    if(!requested || requested>now || now-requested>MSP_SNAPSHOT_TIMEOUT_MS) {
        ++m->snapshot_rejected;return;
    }
    if(!m->snapshot_supported)m->attitude_valid=m->imu_valid=0;
    m->snapshot_supported=1;
    uint32_t fc=le_u32(p+2),att_age=le_u32(p+6),gyro_age=le_u32(p+10);
    if(p[1]!=3 || att_age>100000 || gyro_age>100000) {
        m->attitude_valid=m->imu_valid=0;++m->snapshot_rejected;return;
    }
    if(m->snapshot_count && (int32_t)(fc-m->snapshot_fc_us)<=0) {
        if(fc!=m->snapshot_fc_us) {
            ++m->snapshot_resets;m->snapshot_fc_us=fc;
            m->attitude_valid=m->imu_valid=0;m->last_snapshot_ms=0;
            m->gyro_history_count=0;
            m->snapshot_sample_ms=m->attitude_sample_ms=m->gyro_sample_ms=0;
            m->accel_valid=0;m->accel_history_count=0;m->accel_pending_ms=0;
        }
        ++m->snapshot_rejected;return;
    }
    float angles[3],rates[3];
    for(int i=0;i<3;++i) {
        angles[i]=le_i16(p+14+2*i)*.1f;
        rates[i]=(int32_t)le_u32(p+20+4*i)*.0000174532925199433f;
        if(fabsf(rates[i])>30 || fabsf(angles[i])>(i==1?90:i==0?180:360)) {
            ++m->snapshot_rejected;return;
        }
    }
    /* Receipt minus full RTT is a conservative lower bound for snapshot time.
     * This bounds freshness; it is not an exact synchronization of FC/camera clocks. */
    uint64_t att_ms=(att_age+999)/1000+now-requested;
    uint64_t gyro_ms=(gyro_age+999)/1000+now-requested;
    if(att_ms>=now || gyro_ms>=now) {++m->snapshot_rejected;return;}
    /* Request time is a freshness lower bound, not the gyro's sampling clock.
     * Advance estimation time by the FC timestamp delta. The request/receipt
     * interval bounds the unknown epoch, without pretending to measure one-way
     * serial latency. Keep the existing request-time phase at initialization.
     * If a tighter interval corrects that epoch, shift the whole history so its
     * sample spacing is never stretched by transport jitter. Safety ages below
     * still use the original conservative request-time bound. */
    double sample_ms=m->snapshot_sample_ms ?
        m->snapshot_sample_ms+(uint32_t)(fc-m->snapshot_fc_us)*.001 : (double)requested;
    double bounded=fmin((double)now,fmax((double)requested,sample_ms));
    double shift=bounded-sample_ms;
    if(shift!=0) {
        for(unsigned i=0;i<m->gyro_history_count;++i)m->gyro_history[i].time_ms+=shift;
        ++m->snapshot_clock_adjustments;m->snapshot_clock_shift_ms+=shift;
    }
    m->snapshot_sample_ms=bounded;
    m->attitude_sample_ms=bounded-att_age*.001;
    m->gyro_sample_ms=bounded-gyro_age*.001;
    m->roll_deg=angles[0];m->pitch_deg=angles[1];m->yaw_deg=angles[2];
    memcpy(m->rates_rad_s,rates,sizeof(rates));
    m->last_attitude_ms=now-att_ms;m->last_imu_ms=now-gyro_ms;
    m->attitude_valid=m->imu_valid=1;++m->attitude_count;++m->imu_count;
    m->last_snapshot_ms=now;m->snapshot_fc_us=fc;++m->snapshot_count;
    if(msp_is_betaflight(m))m->bf_custom_snapshot=1;
    m->snapshot_attitude_age_us=att_age;m->snapshot_gyro_age_us=gyro_age;
    m->snapshot_rtt_ms=(unsigned)(now-requested);
    if(m->gyro_history_count && m->gyro_sample_ms<=m->gyro_history[m->gyro_history_count-1].time_ms)
        m->gyro_history_count=0;
    if(m->gyro_history_count==MSP_GYRO_HISTORY) {
        memmove(m->gyro_history,m->gyro_history+1,sizeof(m->gyro_history)-sizeof(m->gyro_history[0]));
        --m->gyro_history_count;
    }
    MspGyroSample *sample=&m->gyro_history[m->gyro_history_count++];
    sample->time_ms=m->gyro_sample_ms;memcpy(sample->rates,rates,sizeof(rates));
}

static void handle_mission_state(MspClient *m, uint64_t now)
{
    const uint8_t *p = m->payload;
    int is_v1 = (m->length == 18 && p[0] == 1);
    int is_v2 = (m->length == 24 && p[0] == 2);
    if (!is_v1 && !is_v2) { ++m->mission_rejected; return; }
    m->mission_fc_flags = p[1];
    for (int i = 0; i < 3; ++i)
        m->mission_accel_g[i] = le_i16(p + 2 + 2 * i) * 0.001f;
    m->mission_impact_peak_g = ((uint16_t)p[8] | ((uint16_t)p[9] << 8)) * 0.001f;
    m->mission_forward_decel_peak_g = ((uint16_t)p[10] | ((uint16_t)p[11] << 8)) * 0.001f;
    m->mission_jerk_peak_g_s = ((uint16_t)p[12] | ((uint16_t)p[13] << 8)) * 0.1f;
    m->mission_fc_us = le_u32(p + 14);
    if (is_v2 && (m->mission_fc_flags & DRONE_MISSION_FLAG_BARO_VALID)) {
        m->baro_alt_m = (float)(int32_t)le_u32(p + 18) * 0.01f;
        m->baro_vario_m_s = (float)le_i16(p + 22) * 0.01f;
        m->baro_valid = 1;
        m->last_baro_ms = now;
        ++m->baro_count;
    }
    m->last_mission_ms = now;
    m->mission_supported = 1;
    ++m->mission_count;
}

static void handle_accel(MspClient *m,uint64_t now)
{
    uint64_t sent=m->accel_pending_ms;m->accel_pending_ms=0;
    /* RAW_IMU has no sample clock/sequence. Accept one outstanding request,
     * bound RTT, and use request time conservatively. It never refreshes the
     * snapshot attitude/gyro safety clock. Do not discard recent valid accel
     * history on a single delayed packet unless the 100 ms window expired. */
    int fresh_prev=m->accel_valid && m->last_accel_ms && now>=m->last_accel_ms && now-m->last_accel_ms<=100;
    if(m->length!=18 || !sent || sent>now || now-sent>40 ||
       !m->attitude_valid || !m->last_attitude_ms || now<m->last_attitude_ms ||
       now-m->last_attitude_ms>60) {
        if(!fresh_prev) m->accel_valid=0;
        ++m->accel_rejected;
        return;
    }
    float a[3],norm=0;
    for(int i=0;i<3;++i) {a[i]=le_i16(m->payload+2*i)/512.0f;norm+=a[i]*a[i];}
    if(norm>64 || !isfinite(m->roll_deg) || !isfinite(m->pitch_deg)) {
        if(!fresh_prev) m->accel_valid=0;
        ++m->accel_rejected;
        return;
    }
    float r=m->roll_deg*.01745329252f,p=m->pitch_deg*.01745329252f;
    float up=(-sinf(p)*a[0]+sinf(r)*cosf(p)*a[1]+cosf(r)*cosf(p)*a[2]-1)*9.81f;
    if(!isfinite(up) || fabsf(up)>40) {
        if(!fresh_prev) m->accel_valid=0;
        ++m->accel_rejected;
        return;
    }
    if(m->accel_history_count && sent<=m->accel_history[m->accel_history_count-1].time_ms) {
        if(!fresh_prev) m->accel_valid=0;
        ++m->accel_rejected;
        return;
    }
    memcpy(m->accel_body_g,a,sizeof(a));m->accel_up_m_s2=up;m->last_accel_ms=sent;
    m->accel_rtt_ms=now-sent;m->accel_valid=1;++m->accel_count;
    if(m->accel_history_count==MSP_ACCEL_HISTORY) {
        memmove(m->accel_history,m->accel_history+1,sizeof(m->accel_history)-sizeof(m->accel_history[0]));
        --m->accel_history_count;
    }
    m->accel_history[m->accel_history_count++]=(MspAccelSample){sent,up};
}

static void bf_pair(MspClient *m,uint64_t now)
{
    if(!m->attitude_valid || !m->imu_valid ||
       m->last_attitude_ms==m->bf_pair_att_ms || m->last_imu_ms==m->bf_pair_imu_ms)return;
    uint64_t a=m->last_attitude_ms,g=m->last_imu_ms;
    if((a>g?a-g:g-a)>20 || now<a || now<g || now-a>40 || now-g>40)return;
    m->bf_pair_att_ms=a;m->bf_pair_imu_ms=g;
    m->snapshot_supported=1;m->last_snapshot_ms=a<g?a:g;++m->snapshot_count;
    /* No atomic FC snapshot, clock or sample age is claimed for BF. */
}
static void handle_bf_attitude(MspClient *m,uint64_t now)
{
    uint64_t sent=m->bf_att_pending_ms;m->bf_att_pending_ms=0;
    if(m->length!=6 || !sent || now<sent || now-sent>40) {++m->bf_rejected;return;}
    float r=le_i16(m->payload)*.1f,p=le_i16(m->payload+2)*.1f,y=le_i16(m->payload+4);
    if(fabsf(r)>180 || fabsf(p)>90 || fabsf(y)>360) {++m->bf_rejected;return;}
    m->roll_deg=r;m->pitch_deg=p;m->yaw_deg=y;
    m->last_attitude_ms=sent;m->attitude_valid=1;++m->attitude_count;
    m->snapshot_rtt_ms=now-sent;bf_pair(m,now);
}
static void handle_bf_imu(MspClient *m,uint64_t now)
{
    uint64_t sent=m->accel_pending_ms;
    if(m->length!=18 || !sent || now<sent || now-sent>40) {
        m->accel_pending_ms=0;++m->bf_rejected;return;
    }
    float rates[3];
    for(int i=0;i<3;++i) {
        /* BF gyroRateDps() returns gyroADCf / device scale. BMI270 uses
         * 2000/32768 deg/s per count; the wire value is not deg/s. */
        rates[i]=le_i16(m->payload+6+2*i)*(2000.0f/32768.0f)*.0174532925199433f;
        if(fabsf(rates[i])>35) {m->accel_pending_ms=0;++m->bf_rejected;return;}
    }
    memcpy(m->rates_rad_s,rates,sizeof(rates));m->last_imu_ms=sent;
    m->imu_valid=1;++m->imu_count;
    if(m->gyro_history_count && sent<=m->gyro_history[m->gyro_history_count-1].time_ms)
        m->gyro_history_count=0;
    if(m->gyro_history_count==MSP_GYRO_HISTORY) {
        memmove(m->gyro_history,m->gyro_history+1,sizeof(m->gyro_history)-sizeof(m->gyro_history[0]));
        --m->gyro_history_count;
    }
    MspGyroSample *sample=&m->gyro_history[m->gyro_history_count++];
    sample->time_ms=sent;memcpy(sample->rates,rates,sizeof(rates));
    /* BF RAW_IMU exposes device-dependent acc counts, without acc_1G.
     * Do not interpret them as iNAV's normalized 512 counts/g. Vertical
     * control already uses ToF exclusively; acceleration is unavailable. */
    m->accel_pending_ms=0;m->accel_valid=0;
    bf_pair(m,now);
}

static void handle_message(MspClient *msp)
{
    uint64_t now = monotonic_ms();
    const uint8_t *p = msp->payload;
    msp->last_rx_ms = now;
    ++msp->replies;
    msp->last_message_length = msp->length;
    if(msp->command==MSP_SET_RAW_RC){++msp->rc_ack_count;msp->last_rc_ack_ms=now;}

    if(msp_is_betaflight(msp) && msp->command==MSP_BF_MULTIPLE) {
        uint64_t sent=msp->bf_multi_pending_ms;msp->bf_multi_pending_ms=0;
        unsigned n=msp->bf_multi_count,off=0;msp->bf_multi_count=0;
        uint8_t data[256];memcpy(data,p,msp->length);
        uint16_t length=msp->length;
        if(!sent || now<sent || now-sent>40 || n<2 || n>3) {++msp->bf_rejected;return;}
        /* Validate the entire envelope and required schemas before refreshing
         * either sensor. The reply has lengths only, no command IDs. */
        for(unsigned i=0;i<n;++i) {
            if(off>=length || off+1+data[off]>length ||
               (i==0 && data[off]!=6) || (i==1 && data[off]!=18)) {++msp->bf_rejected;return;}
            off+=1+data[off];
        }
        if(off!=length) {++msp->bf_rejected;return;}
        off=0;msp->bf_att_pending_ms=sent;msp->accel_pending_ms=sent;
        for(unsigned i=0;i<n;++i) {
            msp->command=msp->bf_multi_ids[i];msp->length=data[off++];
            memcpy(msp->payload,data+off,msp->length);off+=msp->length;
            handle_message(msp);
        }
        msp->command=MSP_BF_MULTIPLE;msp->length=length;
        msp->last_message_length=length;memcpy(msp->payload,data,length);
    } else if(msp_is_betaflight(msp) && msp->command==MSP_BF_ATTITUDE) {
        handle_bf_attitude(msp,now);
    } else if(msp_is_betaflight(msp) && msp->command==MSP_ACCEL_COMMAND) {
        handle_bf_imu(msp,now);
    } else if(msp_is_betaflight(msp) && msp->command==MSP_BF_ALTITUDE) {
        if(msp->length>=6) {
            msp->baro_alt_m=(float)(int32_t)le_u32(p)*0.01f;
            msp->baro_vario_m_s=(float)le_i16(p+4)*0.01f;
            msp->baro_valid=1;msp->last_baro_ms=now;++msp->baro_count;
        }
    } else if(msp_is_betaflight(msp) && msp->command==MSP_BF_STATUS) {
        if(msp->length>=21) {
            unsigned extra=p[15]&15;
            if(extra<=12 && msp->length>=21+extra) {
                memcpy(msp->active_modes,p+6,4);
                memcpy(msp->active_modes+4,p+16,extra);
                msp->active_modes_length=4+extra;
                msp->arming_disabled_flags=le_u32(p+17+extra);
                msp->last_modes_ms=now;
            } else ++msp->bf_rejected;
        } else ++msp->bf_rejected;
    } else if(msp_is_betaflight(msp) && msp->command==MSP_BF_BATTERY) {
        if(msp->length>=11) {
            msp->battery_cells=p[0];msp->battery_volts=(uint16_t)le_i16(p+9)*.01f;
            msp->battery_valid=1;msp->last_battery_ms=now;
        }
    } else if(msp_is_betaflight(msp) && msp->command==111) {
        msp->tuning_valid=0;
        if(msp->length >= (msp->api_minor>=47 ? 24 : 23)) {
            msp->rc_expo=p[1];msp->yaw_expo=p[10];memcpy(msp->rates,p+2,3);
            msp->bf_rc_rates[0]=p[0];msp->bf_rc_rates[1]=p[12];msp->bf_rc_rates[2]=p[11];
            msp->bf_expo[0]=p[1];msp->bf_expo[1]=p[13];msp->bf_expo[2]=p[10];
            msp->bf_thr_mid=p[6];msp->bf_thr_expo=p[7];
            msp->bf_thr_hover=msp->api_minor>=47 ? p[23] : 50;
            msp->bf_throttle_limit_type=p[14];msp->bf_throttle_limit_percent=p[15];
            for(int i=0;i<3;++i)msp->bf_rate_limit[i]=(uint16_t)le_i16(p+16+2*i);
            msp->bf_rates_type=p[22];msp->tuning_valid=1;msp->last_tuning_ms=now;
        }
    } else if(msp_is_betaflight(msp) && msp->command==MSP_BF_RX_CONFIG) {
        msp->bf_rx_valid=0;
        if(msp->length>=7) {
            msp->bf_midrc=(uint16_t)le_i16(p+3);
            msp->bf_rx_valid=1;msp->last_bf_rx_ms=now;
        }
    } else if(msp->command==MSP2_DRONE_STATE_SNAPSHOT) {
        handle_snapshot(msp,now);
    } else if(msp->command==MSP2_DRONE_MISSION_STATE) {
        handle_mission_state(msp,now);
    } else if(msp->command==MSP_ACCEL_COMMAND) {
        handle_accel(msp,now);
    } else if (msp->command == MSP_API_VERSION && msp->length >= 3) {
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
        /* BF MSP_RC is semantic, but MSP_SET_RAW_RC feeds the raw
         * receiver/override path before rcmap. Preserve the actual map. */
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

static speed_t baud_to_speed(unsigned baud)
{
    switch (baud) {
    case 115200: return B115200;
#ifdef B230400
    case 230400: return B230400;
#endif
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
#ifdef B1000000
    case 1000000: return B1000000;
#endif
#ifdef B1500000
    case 1500000: return B1500000;
#endif
#ifdef B2000000
    case 2000000: return B2000000;
#endif
    default:
#ifdef B921600
        return B921600;
#else
        return B115200;
#endif
    }
}

int msp_open_baud(MspClient *msp, const char *device, unsigned baud)
{
    struct termios tio;
    speed_t speed = baud_to_speed(baud);
    memset(msp, 0, sizeof(*msp));
    msp->fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (msp->fd < 0) return -1;
    if (tcgetattr(msp->fd, &tio) != 0) goto fail;
    cfmakeraw(&tio);
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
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

int msp_open(MspClient *msp, const char *device)
{
    unsigned baud = MSP_DEFAULT_BAUD;
    const char *env = getenv("DRONE_FC_BAUD");
    if (env && *env) {
        unsigned long parsed = strtoul(env, NULL, 10);
        if (parsed == 115200 || parsed == 230400 || parsed == 460800 ||
            parsed == 921600 || parsed == 1000000 || parsed == 1500000 ||
            parsed == 2000000)
            baud = (unsigned)parsed;
    }
    return msp_open_baud(msp, device, baud);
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
    if(msp_is_betaflight(msp) && command==MSP_BF_MULTIPLE) {
        uint64_t now=monotonic_ms();
        if(msp->bf_multi_pending_ms) {
            if(now-msp->bf_multi_pending_ms<=40)return 0;
            msp->bf_multi_pending_ms=0;msp->bf_multi_count=0;
            ++msp->bf_multi_timeouts;msp->bf_multi_retry_ms=now+100;
        }
        if(now<msp->bf_multi_retry_ms)return 0;
        static const uint8_t slow[]={150,130,111,150,130,125,150,130,44,150,130,105};
        unsigned turn=msp->bf_multi_turn++;
        uint8_t ids[3]={108,102,slow[(turn/5)%12]};
        unsigned n=turn%5==0?3:2;
        if(msp_send_v1(msp,command,ids,n))return -1;
        memcpy(msp->bf_multi_ids,ids,n);msp->bf_multi_count=n;
        msp->bf_multi_pending_ms=now;++msp->snapshot_requests;return 0;
    }
    if(msp_is_betaflight(msp) && command==MSP_BF_ATTITUDE) {
        uint64_t now=monotonic_ms();
        if(msp->bf_att_pending_ms) {
            if(now-msp->bf_att_pending_ms<=40)return 0;
            msp->bf_att_pending_ms=0;++msp->bf_att_timeouts;
            msp->bf_att_retry_ms=now+60;
        }
        if(now<msp->bf_att_retry_ms)return 0;
        if(msp_send_v1(msp,command,NULL,0))return -1;
        msp->bf_att_pending_ms=now;++msp->snapshot_requests;return 0;
    }
    if(command==MSP_ACCEL_COMMAND) {
        uint64_t now=monotonic_ms();
        if(msp->accel_pending_ms) {
            if(now-msp->accel_pending_ms<=40)return 0;
            msp->accel_pending_ms=0;++msp->accel_timeouts;
            if(msp_is_betaflight(msp))++msp->bf_imu_timeouts;
            if(!msp->last_accel_ms || now<msp->last_accel_ms || now-msp->last_accel_ms>100)
                msp->accel_valid=0;
            msp->accel_retry_after_ms=now+(msp_is_betaflight(msp)?60:20); /* drain late reply while keeping <100 ms cadence */
        }
        if(now<msp->accel_retry_after_ms)return 0;
        if(msp_send_v1(msp,command,NULL,0))return -1;
        msp->accel_pending_ms=now;return 0;
    }
    if(command==MSP2_DRONE_STATE_SNAPSHOT) {
        uint64_t now=monotonic_ms();
        int slot=-1;
        for(unsigned i=0;i<MSP_SNAPSHOT_PENDING;++i) {
            MspSnapshotRequest *r=&msp->snapshot_pending[i];
            if(r->sent_ms && (now<r->sent_ms || now-r->sent_ms>MSP_SNAPSHOT_TIMEOUT_MS)) {
                r->sent_ms=0;++msp->snapshot_timeouts;
            }
            if(!r->sent_ms && slot<0)slot=(int)i;
        }
        if(slot<0 || msp->fd<0)return -1;
        uint32_t id=++msp->snapshot_next_id;
        if(!id)id=++msp->snapshot_next_id;
        uint8_t packet[13]={'$','X','<',0,0x30,0x2f,4,0,
            (uint8_t)id,(uint8_t)(id>>8),(uint8_t)(id>>16),(uint8_t)(id>>24),0};
        for(unsigned i=3;i<12;++i)packet[12]=crc8_dvb_s2(packet[12],packet[i]);
        if(write(msp->fd,packet,sizeof(packet))!=(ssize_t)sizeof(packet))return -1;
        msp->snapshot_pending[slot]=(MspSnapshotRequest){.id=id,.sent_ms=now};
        ++msp->snapshot_requests;
        return 0;
    }
    if(command<=255)return msp_send_v1(msp, command, NULL, 0);
    {
        uint8_t packet[9]={'$','X','<',0,(uint8_t)command,(uint8_t)(command>>8),0,0,0};
        if(msp->fd<0)return -1;
        for(unsigned i=3;i<8;++i)packet[8]=crc8_dvb_s2(packet[8],packet[i]);
        return write(msp->fd,packet,sizeof(packet))==(ssize_t)sizeof(packet)?0:-1;
    }
}

int msp_send_mission_ctrl(MspClient *msp, uint8_t mode)
{
    uint8_t packet[10] = {'$', 'X', '<', 0, 0x31, 0x2f, 1, 0, mode, 0};
    if (!msp || msp->fd < 0 || mode > DRONE_FC_MODE_HOLD_DISARM) return -1;
    for (unsigned i = 3; i < 9; ++i) packet[9] = crc8_dvb_s2(packet[9], packet[i]);
    return write(msp->fd, packet, sizeof(packet)) == (ssize_t)sizeof(packet) ? 0 : -1;
}

int msp_send_direct_ctrl(MspClient *msp, int active, float throttle_0_1,
                         const float rates_rad_s[3])
{
    uint8_t packet[21];
    const float rad2deg = 57.29577951308232f;
    if (!msp || msp->fd < 0) return -1;
    float thr = (active && isfinite(throttle_0_1)) ? fminf(1.0f, fmaxf(0.0f, throttle_0_1)) : 0.0f;
    uint16_t thr_pm = (uint16_t)lroundf(thr * 10000.0f);
    int16_t r_ddeg[3] = {0, 0, 0};
    if (active && rates_rad_s) {
        for (int i = 0; i < 3; ++i) {
            if (!isfinite(rates_rad_s[i])) return -1;
            float dps = fminf(1000.0f, fmaxf(-1000.0f, rates_rad_s[i] * rad2deg));
            r_ddeg[i] = (int16_t)lroundf(dps * 10.0f);
        }
    }
    uint16_t seq = ++msp->direct_ctrl_seq;
    packet[0] = '$'; packet[1] = 'X'; packet[2] = '<';
    packet[3] = 0;
    packet[4] = (uint8_t)(MSP2_DRONE_DIRECT_CTRL & 0xff);
    packet[5] = (uint8_t)(MSP2_DRONE_DIRECT_CTRL >> 8);
    packet[6] = 12; packet[7] = 0;
    packet[8] = 1; /* version 1 */
    packet[9] = active ? 1 : 0;
    packet[10] = (uint8_t)(thr_pm & 0xff);
    packet[11] = (uint8_t)(thr_pm >> 8);
    for (int i = 0; i < 3; ++i) {
        uint16_t u = (uint16_t)r_ddeg[i];
        packet[12 + 2 * i] = (uint8_t)(u & 0xff);
        packet[13 + 2 * i] = (uint8_t)(u >> 8);
    }
    packet[18] = (uint8_t)(seq & 0xff);
    packet[19] = (uint8_t)(seq >> 8);
    uint8_t crc = 0;
    for (unsigned i = 3; i < 20; ++i) crc = crc8_dvb_s2(crc, packet[i]);
    packet[20] = crc;
    if (write(msp->fd, packet, sizeof(packet)) != (ssize_t)sizeof(packet)) return -1;
    ++msp->direct_ctrl_tx_count;
    return 0;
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
    int count = 0, reads = 0;
    ssize_t n;
    if (msp->fd < 0) return -1;
    do {
        n = read(msp->fd, buf, sizeof(buf));
        if (n > 0) {
            ssize_t i;
            count += (int)n;
            for (i = 0; i < n; ++i) parse_byte(msp, buf[i]);
        }
    } while (n > 0 && ++reads < 4);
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
    msp_send_request(msp, MSP2_DRONE_STATE_SNAPSHOT);
}

void msp_request_modes(MspClient *msp)
{
    if(!msp->box_count)msp_send_request(msp,MSP_BOXIDS);
    msp_send_request(msp,msp_is_betaflight(msp)?MSP_BF_STATUS:MSP_ACTIVEBOXES);
}

/* Betaflight reports RXLOSS/FAILSAFE/BADRX through arming-disable flags even
 * when the FAILSAFE mode bit is clear. Use one interpretation for guards,
 * status and persistent logs. DSHOT_TELEM and other arming checks stay separate. */
int msp_failsafe_active(const MspClient *msp)
{
    return msp_mode_active(msp,27) || (msp_is_betaflight(msp) &&
        !!(msp->arming_disabled_flags & ((1U<<1)|(1U<<2)|(1U<<3)|(1U<<4))));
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

int msp_probe_bf_snapshot(MspClient *m)
{
    if(!msp_is_betaflight(m))return 0;
    /* An initial reply may precede gyro calibration or be lost. Probe the
     * same interface again; failure never selects a different sensor format. */
    for(int attempt=0;attempt<3 && !m->bf_custom_snapshot;++attempt) {
        if(msp_send_request(m,MSP2_DRONE_STATE_SNAPSHOT))return 0;
        uint64_t end=monotonic_ms()+MSP_SNAPSHOT_TIMEOUT_MS;
        do {usleep(1000);msp_poll(m);}while(monotonic_ms()<end && !m->bf_custom_snapshot);
    }
    return m->bf_custom_snapshot;
}
