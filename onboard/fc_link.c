#include "fc_link.h"
#include <errno.h>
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
    uint64_t next=clock_us(),slow=next+5000,accel=next+5000;
    unsigned turn=0;
    int bf=msp_is_betaflight(&s->client);
    unsigned period=bf && !s->client.bf_custom_snapshot?1000000/MSP_BF_FEEDBACK_HZ:FC_FEEDBACK_PERIOD_US;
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
            if((bf && !s->client.bf_custom_snapshot?msp_send_request(&s->client,MSP_BF_MULTIPLE):msp_send_request(&s->client,MSP2_DRONE_STATE_SNAPSHOT)))++s->stats.tx_errors;
            /* Keep phase for normal jitter; skip missed slots, never catch up
             * by sending bursts into the FC's finite command budget. */
            next+=(1+late/period)*period;
        }
        if(now>=slow) {
            static const uint16_t requests[12]={113,0x2002,111,113,0x2002,125,113,0x2002,0x2060,113,0x2002,105};
            static const uint16_t bf_requests[12]={150,130,111,150,130,125,150,130,44,150,130,105};
            if(!bf || s->client.bf_custom_snapshot || !s->client.box_count) {
                const uint16_t *table=bf?bf_requests:requests;
                uint16_t cmd=s->client.box_count?table[turn++%12]:119;
                if(msp_send_request(&s->client,cmd))++s->stats.tx_errors;
            }
            slow+=(1+(now-slow)/100000)*100000;
        }
        if(now>=accel) {
            if(!msp_is_betaflight(&s->client) && msp_send_request(&s->client,MSP_ACCEL_COMMAND))++s->stats.tx_errors;
            accel+=(1+(now-accel)/20000)*20000;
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
void fc_link_stop(FcLink *s,MspClient *final)
{
    if(!s->started)return;
    pthread_mutex_lock(&s->mutex);s->stop=1;pthread_mutex_unlock(&s->mutex);
    pthread_join(s->thread,NULL);
    if(final)*final=s->client;
    pthread_mutex_destroy(&s->mutex);s->started=0;
}
