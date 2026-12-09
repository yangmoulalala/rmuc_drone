#define _DEFAULT_SOURCE
#include "mtf_link.h"
#include <errno.h>
#include <sched.h>
#include <string.h>
#include <sys/select.h>
#include <time.h>
#include <unistd.h>

static uint64_t monotonic_us_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC,&ts);
    return (uint64_t)ts.tv_sec*1000000ULL+(uint64_t)ts.tv_nsec/1000ULL;
}

static void *reader(void *arg)
{
    MtfLink *link=arg;
    /* Short 50 Hz UART I/O bursts run above camera processing when permitted. */
    {
        struct sched_param sp={.sched_priority=21};
        (void)pthread_setschedparam(pthread_self(),SCHED_FIFO,&sp);
    }
    for (;;) {
        pthread_mutex_lock(&link->mutex);
        int stop=link->stop;
        int fd=link->sensor.fd;
        if (!stop && fd>=0 && mtf02_poll_us(&link->sensor,monotonic_us_now())<0) {
            mtf02_close(&link->sensor);
            fd=-1;
        }
        pthread_mutex_unlock(&link->mutex);
        if (stop) break;
        if (fd<0 || fd>=FD_SETSIZE) {
            usleep(2000);
            continue;
        }
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(fd,&readfds);
        struct timeval timeout={.tv_sec=0,.tv_usec=5000};
        if (select(fd+1,&readfds,NULL,NULL,&timeout)<0 && errno!=EINTR) {
            pthread_mutex_lock(&link->mutex);
            ++link->sensor.io_errors;
            mtf02_close(&link->sensor);
            pthread_mutex_unlock(&link->mutex);
        }
    }
    return NULL;
}
int mtf_link_start(MtfLink *link,const char *device,float scale)
{
    memset(link,0,sizeof(*link));
    if (mtf02_open(&link->sensor,device)) return -1;
    link->sensor.flow_scale=scale;
    if (pthread_mutex_init(&link->mutex,NULL)) {mtf02_close(&link->sensor);return -1;}
    if (pthread_create(&link->thread,NULL,reader,link)) {
        pthread_mutex_destroy(&link->mutex);mtf02_close(&link->sensor);return -1;
    }
    link->started=1;
    return 0;
}
void mtf_link_set_flow_scales(MtfLink *link, float scale_x, float scale_y)
{
    if (!link) return;
    if (link->started) pthread_mutex_lock(&link->mutex);
    if (scale_x > 0.01f && scale_x <= 10000.0f) link->sensor.flow_scale_x = scale_x;
    if (scale_y > 0.01f && scale_y <= 10000.0f) link->sensor.flow_scale_y = scale_y;
    if (link->started) pthread_mutex_unlock(&link->mutex);
}
void mtf_link_set_flow_delay(MtfLink *link, float delay_ms)
{
    if (!link) return;
    if (link->started) pthread_mutex_lock(&link->mutex);
    link->sensor.has_flow_delay = 1;
    link->sensor.flow_delay_ms = delay_ms;
    if (link->started) pthread_mutex_unlock(&link->mutex);
}
void mtf_link_read(MtfLink *link,Mtf02 *copy)
{
    pthread_mutex_lock(&link->mutex);
    *copy=link->sensor;
    pthread_mutex_unlock(&link->mutex);
}
void mtf_link_stop(MtfLink *link)
{
    if (!link->started) return;
    pthread_mutex_lock(&link->mutex);link->stop=1;pthread_mutex_unlock(&link->mutex);
    pthread_join(link->thread,NULL);
    mtf02_close(&link->sensor);
    pthread_mutex_destroy(&link->mutex);
    link->started=0;
}
