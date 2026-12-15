#include "fc_link.h"
#include <errno.h>
#include <sched.h>
#include <stdint.h>
#include <string.h>
#include <sys/select.h>
#include <time.h>

static uint64_t clock_us(void)
{
    struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);
    return (uint64_t)t.tv_sec*1000000ULL+t.tv_nsec/1000;
}
static void *fc_worker(void *arg)
{
    FcLink *s=arg;
    /* Short 100 Hz UART I/O bursts benefit from SCHED_FIFO above camera work;
     * non-root hosts silently keep normal CFS scheduling. */
    {
        struct sched_param sp={.sched_priority=22};
        (void)pthread_setschedparam(pthread_self(),SCHED_FIFO,&sp);
    }
    uint64_t next=clock_us(),slow=next+5000,accel=next+5000;
    unsigned turn=0;
    int bf=msp_is_betaflight(&s->client);
    unsigned period=FC_FEEDBACK_PERIOD_US;
    for(;;) {
        uint64_t now=clock_us();
        pthread_mutex_lock(&s->mutex);
        if(s->stop) {pthread_mutex_unlock(&s->mutex);break;}
        if(msp_poll(&s->client)<0) {
            ++s->stats.io_errors;s->stop=1;
            pthread_mutex_unlock(&s->mutex);break;
        }
        now=clock_us();
        if(now>=next) {
            unsigned late=(unsigned)(now-next);
            if(late>s->stats.max_lateness_us)s->stats.max_lateness_us=late;
            s->stats.missed_deadlines+=late/period;
            if(msp_send_request(&s->client,MSP2_DRONE_STATE_SNAPSHOT))++s->stats.tx_errors;
            /* Keep phase for normal jitter; skip missed slots, never catch up
             * by sending bursts into the FC's finite command budget. */
            next+=(1+late/period)*period;
        }
        if(now>=slow) {
            static const uint16_t requests[12]={113,0x2002,111,113,0x2002,125,113,0x2002,0x2060,113,0x2002,105};
            static const uint16_t bf_requests[12]={150,130,111,150,130,125,150,130,44,150,130,105};
            const uint16_t *table=bf?bf_requests:requests;
            uint16_t cmd=s->client.box_count?table[turn++%12]:119;
            if(msp_send_request(&s->client,cmd))++s->stats.tx_errors;
            /* 20 Hz slow loop -> 150 ms status/battery cadence instead of 300 ms. */
            slow+=(1+(now-slow)/50000)*50000;
        }
        if(now>=accel) {
            unsigned period_us = 20000; /* 50 Hz accel / 0x2F31 mission telemetry */
            if(!msp_is_betaflight(&s->client) && msp_send_request(&s->client,MSP_ACCEL_COMMAND))++s->stats.tx_errors;
            else if(msp_is_betaflight(&s->client) && (s->client.bf_custom_snapshot || s->mission_enabled)) {
                uint8_t mode = s->mission_enabled ? s->mission_mode : DRONE_FC_MODE_NORMAL;
                if(msp_send_mission_ctrl(&s->client, mode))++s->stats.tx_errors;
            } else if(msp_is_betaflight(&s->client) && !s->client.bf_custom_snapshot) {
                /* Stock Betaflight (no 0x2F31 v2): poll standard MSP_ALTITUDE (109) at 20 Hz for baro. */
                period_us = 50000;
                if(msp_send_request(&s->client, MSP_BF_ALTITUDE))++s->stats.tx_errors;
            }
            accel+=(1+(now-accel)/period_us)*period_us;
        }
        int fd=s->client.fd;
        pthread_mutex_unlock(&s->mutex);
        now=clock_us();
        uint64_t due=next<slow?next:slow;
        if(accel<due)due=accel;
        struct timeval timeout={.tv_sec=0,.tv_usec=due>now?(suseconds_t)(due-now):0};
        fd_set readfds;FD_ZERO(&readfds);FD_SET(fd,&readfds);
        if(select(fd+1,&readfds,NULL,NULL,&timeout)<0 && errno!=EINTR) {
            pthread_mutex_lock(&s->mutex);++s->stats.io_errors;s->stop=1;
            pthread_mutex_unlock(&s->mutex);break;
        }
    }
    return NULL;
}
int fc_link_start(FcLink *s,const MspClient *initial)
{
    memset(s,0,sizeof(*s));
    if(initial->fd<0 || initial->fd>=FD_SETSIZE)return -1;
    s->client=*initial;
    if(pthread_mutex_init(&s->mutex,NULL))return -1;
    pthread_attr_t attr;
    if(pthread_attr_init(&attr)) {pthread_mutex_destroy(&s->mutex);return -1;}
    int result=pthread_attr_setstacksize(&attr,65536);
    if(!result)result=pthread_create(&s->thread,&attr,fc_worker,s);
    pthread_attr_destroy(&attr);
    if(result) {pthread_mutex_destroy(&s->mutex);return -1;}
    s->started=1;return 0;
}
void fc_link_read(FcLink *s,MspClient *copy,FcLinkStats *stats)
{
    pthread_mutex_lock(&s->mutex);*copy=s->client;
    if(stats)*stats=s->stats;
    pthread_mutex_unlock(&s->mutex);
}
int fc_link_send_rc(FcLink *s,const uint16_t channels[8])
{
    pthread_mutex_lock(&s->mutex);
    int result=s->stop?-1:msp_set_raw_rc(&s->client,channels);
    pthread_mutex_unlock(&s->mutex);return result;
}
int fc_link_send_direct_ctrl(FcLink *s, int active, float throttle_0_1,
                             const float rates_rad_s[3])
{
    pthread_mutex_lock(&s->mutex);
    int result = s->stop ? -1 : msp_send_direct_ctrl(&s->client, active, throttle_0_1, rates_rad_s);
    pthread_mutex_unlock(&s->mutex);
    return result;
}
void fc_link_set_mission_mode(FcLink *s, int enabled, uint8_t mode)
{
    if (!s || !s->started) return;
    pthread_mutex_lock(&s->mutex);
    int prev_enabled = s->mission_enabled;
    uint8_t prev_mode = s->mission_mode;
    s->mission_enabled = !!enabled;
    if (mode <= DRONE_FC_MODE_HOLD_DISARM) s->mission_mode = mode;
    /* Transmit immediately on mode transitions (e.g. HOLD_DISARM / CRASHFLIP)
     * rather than waiting up to 25 ms for the next 40 Hz polling slot. */
    if (!s->stop && s->mission_enabled && msp_is_betaflight(&s->client) &&
        (!prev_enabled || s->mission_mode != prev_mode)) {
        if (msp_send_mission_ctrl(&s->client, s->mission_mode))
            ++s->stats.tx_errors;
    }
    pthread_mutex_unlock(&s->mutex);
}
void fc_link_stop(FcLink *s,MspClient *final)
{
    if(!s->started)return;
    pthread_mutex_lock(&s->mutex);s->stop=1;pthread_mutex_unlock(&s->mutex);
    pthread_join(s->thread,NULL);
    if(final)*final=s->client;
    pthread_mutex_destroy(&s->mutex);s->started=0;
}
