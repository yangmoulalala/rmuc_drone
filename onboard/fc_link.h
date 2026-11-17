#ifndef DRONE_FC_LINK_H
#define DRONE_FC_LINK_H
#include "msp.h"
#include <pthread.h>
#define FC_FEEDBACK_HZ 100
#define FC_FEEDBACK_PERIOD_US 10000

typedef struct {
    unsigned missed_deadlines, tx_errors, io_errors;
    unsigned max_lateness_us;
} FcLinkStats;
typedef struct {
    pthread_t thread;
    pthread_mutex_t mutex;
    MspClient client;
    FcLinkStats stats;
    int stop, started;
} FcLink;
/* Transfer UART ownership after identity/map readback; no other reader is
 * allowed until stop has joined. The fd remains owned by the caller. */
int fc_link_start(FcLink *link,const MspClient *initial);
void fc_link_read(FcLink *link,MspClient *copy,FcLinkStats *stats);
int fc_link_send_rc(FcLink *link,const uint16_t channels[8]);
void fc_link_stop(FcLink *link,MspClient *final);
#endif
