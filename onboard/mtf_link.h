#ifndef DRONE_MTF_LINK_H
#define DRONE_MTF_LINK_H
#include "mtf02.h"
#include <pthread.h>
typedef struct {
    pthread_t thread;
    pthread_mutex_t mutex;
    Mtf02 sensor;
    int stop, started;
} MtfLink;
int mtf_link_start(MtfLink *link, const char *device, float scale);
void mtf_link_set_flow_scales(MtfLink *link, float scale_x, float scale_y);
void mtf_link_set_flow_delay(MtfLink *link, float delay_ms);
void mtf_link_read(MtfLink *link, Mtf02 *copy);
void mtf_link_stop(MtfLink *link);
#endif
