#define _GNU_SOURCE
#include "camera_worker.h"
#include <errno.h>
#include <math.h>
#include <sched.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

static uint64_t clock_us(void)
{
    struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);
    return (uint64_t)t.tv_sec*1000000ULL+t.tv_nsec/1000;
}

static void *camera_thread(void *arg)
{
    CameraWorker *w=arg;
    /* Keep heavy vision processing on SCHED_OTHER so it never inherits
     * SCHED_FIFO from the control thread or starves UART/RC, while nice -5
     * prevents background OS tasks from stalling camera capture. */
    {
        struct sched_param sp={.sched_priority=0};
        (void)pthread_setschedparam(pthread_self(),SCHED_OTHER,&sp);
    }
    (void)setpriority(PRIO_PROCESS,(id_t)syscall(SYS_gettid),-5);
    unsigned number=0;
    for(;;) {
        pthread_mutex_lock(&w->mutex);
        int stop=w->stop;
        pthread_mutex_unlock(&w->mutex);
        if(stop)break;
        CameraResult result={0};
        int rc=w->produce(w->context,w->scratch,&result),saved_errno=errno;
        pthread_mutex_lock(&w->mutex);
        if(rc) {w->error=rc;w->error_errno=saved_errno;}
        else {
            uint8_t *tmp=w->latest;
            w->latest=w->scratch;
            w->scratch=tmp;
            result.number=++number;
            w->result=result;
        }
        stop=w->stop;
        pthread_mutex_unlock(&w->mutex);
        if(rc || stop)break;
    }
    return NULL;
}

int camera_worker_start(CameraWorker *w,size_t bytes,CameraProduce produce,void *context)
{
    memset(w,0,sizeof(*w));
    if(!bytes || !produce)return -1;
    w->scratch=malloc(bytes);w->latest=malloc(bytes);
    if(!w->scratch || !w->latest)goto fail;
    w->bytes=bytes;w->produce=produce;w->context=context;
    if(pthread_mutex_init(&w->mutex,NULL))goto fail;
    pthread_attr_t attr;
    if(pthread_attr_init(&attr)) {pthread_mutex_destroy(&w->mutex);goto fail;}
    int rc=pthread_attr_setstacksize(&attr,65536);
    if(!rc)rc=pthread_create(&w->thread,&attr,camera_thread,w);
    pthread_attr_destroy(&attr);
    if(rc) {pthread_mutex_destroy(&w->mutex);goto fail;}
    w->started=1;
    return 0;
fail:
    free(w->scratch);free(w->latest);w->scratch=w->latest=NULL;
    return -1;
}

int camera_worker_read(CameraWorker *w,unsigned previous,uint8_t *image,CameraResult *result)
{
    if(!w->started || !result)return -1;
    int rc=pthread_mutex_trylock(&w->mutex);
    if(rc==EBUSY)return 0;
    if(rc)return -1;
    if(w->error) {errno=w->error_errno;rc=-1;}
    else if(w->result.number && w->result.number!=previous) {
        if(image && !w->result.skip_preview_nv12)memcpy(image,w->latest,w->bytes);
        *result=w->result;rc=1;
    } else rc=0;
    pthread_mutex_unlock(&w->mutex);
    return rc;
}

void camera_worker_stop(CameraWorker *w)
{
    if(!w->started)return;
    pthread_mutex_lock(&w->mutex);w->stop=1;pthread_mutex_unlock(&w->mutex);
    pthread_join(w->thread,NULL);
    pthread_mutex_destroy(&w->mutex);
    free(w->scratch);free(w->latest);w->scratch=w->latest=NULL;w->started=0;
}

int control_clock_wait(ControlClock *c,float hz,const volatile sig_atomic_t *running)
{
    if(!isfinite(hz) || hz<1 || hz>250)return 0;
    const uint64_t period=(uint64_t)(1000000.0/hz+.5);
    uint64_t now=clock_us();
    if(!c->next_us)c->next_us=now;
    while(*running && now<c->next_us) {
        uint64_t delay=c->next_us-now;
        struct timespec t={.tv_sec=(time_t)(delay/1000000),.tv_nsec=(long)(delay%1000000)*1000};
        if(nanosleep(&t,NULL)<0 && errno!=EINTR)return 0;
        now=clock_us();
    }
    if(!*running)return 0;
    uint64_t late=now-c->next_us;
    if(late>c->max_lateness_us)c->max_lateness_us=late;
    c->missed+=late/period;
    c->next_us+=(1+late/period)*period;
    c->gap_us=c->last_us?now-c->last_us:0;
    if(c->gap_us>c->max_gap_us)c->max_gap_us=c->gap_us;
    c->last_us=now;++c->ticks;
    return 1;
}
