#define _GNU_SOURCE
#include "fc_link.h"
#include "control_guard.h"
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <time.h>
#include <unistd.h>

typedef struct { uint16_t cmd,len; uint8_t data[32]; } Request;
typedef struct { uint64_t ready; unsigned n; uint8_t data[256]; } Response;
typedef struct {
    int fd,stop,drop,bf;
    pthread_mutex_t mutex;
    unsigned snapshots,rc,slow,accels,max_queue;
} Emulator;
static uint64_t us(void)
{
    struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);
    return (uint64_t)t.tv_sec*1000000ULL+t.tv_nsec/1000;
}
static void until(uint64_t time)
{
    struct timespec t={.tv_sec=time/1000000,.tv_nsec=(time%1000000)*1000};
    while(clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,NULL)==EINTR) {}
}
static uint8_t crc(uint8_t c,uint8_t b)
{
    c^=b;for(int i=0;i<8;++i)c=(c&128)?(uint8_t)((c<<1)^0xd5):(uint8_t)(c<<1);
    return c;
}
static void put32(uint8_t *p,uint32_t x)
{
    for(int i=0;i<4;++i)p[i]=(uint8_t)(x>>(8*i));
}
static Response encode(uint16_t cmd,const uint8_t *p,unsigned n)
{
    Response r={0};uint8_t c=0;
    r.data[0]='$';r.data[1]='X';r.data[2]='>';r.data[3]=0;
    r.data[4]=cmd;r.data[5]=cmd>>8;r.data[6]=n;r.data[7]=0;
    memcpy(r.data+8,p,n);
    for(unsigned i=3;i<n+8;++i)c=crc(c,r.data[i]);
    r.data[n+8]=c;r.n=n+9;return r;
}
static void *emulate(void *arg)
{
    Emulator *e=arg;uint8_t input[4096];size_t used=0;
    Request queue[128];unsigned head=0,tail=0;
    Response output[128];unsigned oh=0,ot=0;
    uint64_t next=us(),wire=next;
    for(;;) {
        pthread_mutex_lock(&e->mutex);int stop=e->stop,drop=e->drop;pthread_mutex_unlock(&e->mutex);
        if(stop)break;
        assert(used<sizeof(input));
        ssize_t count=read(e->fd,input+used,sizeof(input)-used);
        if(count>0)used+=(size_t)count;
        else assert(count==0 || errno==EAGAIN || errno==EWOULDBLOCK);
        while(used>=6) {
            assert(input[0]=='$' && input[2]=='<');
            int v2=input[1]=='X';
            if(v2 && used<9)break;
            unsigned length=v2?input[6]+256U*input[7]:input[3];
            unsigned total=length+(v2?9:6);
            if(used<total)break;
            uint8_t checksum=0;
            for(unsigned i=3;i<total-1;++i)checksum=v2?crc(checksum,input[i]):checksum^input[i];
            assert(checksum==input[total-1] && length<=32 && tail-head<128);
            Request *q=&queue[tail++%128];q->cmd=v2?input[4]+256U*input[5]:input[4];q->len=length;
            memcpy(q->data,input+(v2?8:5),length);
            memmove(input,input+total,used-total);used-=total;
            if(tail-head>e->max_queue)e->max_queue=tail-head;
        }
        uint64_t now=us();
        /* The FC is a separate processor. Advance its virtual 250 Hz clock
         * even when this test thread is descheduled by the camera process.
         * The production UART worker deliberately skips missed host slots. */
        while(now>=next) {
            uint64_t service=next;next+=e->bf?10000:4000; /* one command per virtual service */
            if(head<tail) {
                Request *q=&queue[head++%128];
                uint8_t payload[128]={0};unsigned n=0;
                if(e->bf && q->cmd==MSP_BF_MULTIPLE) {
                    assert(q->len==2 || q->len==3);++e->snapshots;
                    if(drop)continue;
                    payload[0]=6;payload[7]=18;payload[14]=1;n=26;
                    if(q->len==3) {
                        unsigned z=0;++e->slow;
                        switch(q->data[2]) {
                        case 150:z=23;break;
                        case 130:z=11;break;
                        case 111:z=23;break;
                        case 125:z=5;break;
                        case 44:z=37;break;
                        case 105:z=16;break;
                        default:assert(0);
                        }
                        payload[n++]=z;n+=z;
                    }
                } else if(q->cmd==MSP2_DRONE_STATE_SNAPSHOT) {
                    assert(q->len==4);++e->snapshots;
                    if(drop) {
                        /* Even complete legacy replies cannot freshen state. */
                        output[ot++%128]=encode(108,payload,6);
                        output[ot++%128]=encode(102,payload,18);
                        goto transmit;
                    }
                    n=36;payload[0]=2;payload[1]=3;
                    put32(payload+2,(uint32_t)service);put32(payload+6,1500);put32(payload+10,500);
                    put32(payload+20,1000);memcpy(payload+32,q->data,4);
                } else if(q->cmd==MSP_ACCEL_COMMAND) {
                    ++e->accels;n=18;payload[5]=2;
                } else if(q->cmd==200) {
                    assert(q->len==16);++e->rc;
                    /* Use a normal v1 ACK's 6 bytes on wire. */
                    Response ack={.n=6,.data={'$','M','>',0,200,200}};
                    output[ot++%128]=ack;goto transmit;
                } else {
                    assert(q->cmd!=102 && q->cmd!=108);++e->slow;
                    if(q->cmd==150){n=23;payload[6]=16;}
                    else if(q->cmd==130){n=11;payload[0]=1;payload[9]=0x40;payload[10]=1;}
                    else if(q->cmd==44)n=37;
                    else if(q->cmd==113) {n=1;payload[0]=16;}
                    else if(q->cmd==0x2002) {n=24;payload[0]=16;payload[1]=0x40;payload[2]=1;}
                    else if(q->cmd==111) {n=11;payload[1]=80;payload[2]=payload[3]=70;payload[4]=60;payload[10]=80;}
                    else if(q->cmd==125)n=5;
                    else if(q->cmd==0x2060)n=6;
                    else if(q->cmd==105)n=16;
                }
                output[ot++%128]=encode(q->cmd,payload,n);
            }
        }
transmit:
        assert(ot-oh<128);
        for(unsigned i=oh;i<ot;++i)if(!output[i%128].ready) {
            Response *p=&output[i%128];
            if(wire<now)wire=now;
            wire+=(p->n*10000000ULL+115199)/115200; /* 115200/8N1 reply airtime */
            p->ready=wire;
        }
        while(oh<ot && output[oh%128].ready<=now) {
            Response *p=&output[oh++%128];assert(write(e->fd,p->data,p->n)==(ssize_t)p->n);
        }
        /* Sleep until an actual serial event/service/airtime deadline. The
         * emulator must not create an artificial 3 kHz polling load on RV1103. */
        now=us();uint64_t due=next;
        if(oh<ot && output[oh%128].ready<due)due=output[oh%128].ready;
        struct timeval timeout={.tv_sec=0,.tv_usec=due>now?(suseconds_t)(due-now):0};
        fd_set reads;FD_ZERO(&reads);FD_SET(e->fd,&reads);
        int ready=select(e->fd+1,&reads,NULL,NULL,&timeout);
        assert(ready>=0 || errno==EINTR);
    }
    return NULL;
}
int main(int argc,char **argv)
{
    int bf=argc==2 && !strcmp(argv[1],"--betaflight");
    int custom=argc==2 && !strcmp(argv[1],"--betaflight-custom");
    unsigned hz=bf?MSP_BF_RC_HZ:70,feedback_hz=bf?MSP_BF_FEEDBACK_HZ:100;
    int pair[2];assert(socketpair(AF_UNIX,SOCK_STREAM,0,pair)==0);
    for(int i=0;i<2;++i)assert(fcntl(pair[i],F_SETFL,O_NONBLOCK)==0);
    MspClient initial={.fd=pair[0],.box_count=5,.box_ids={0,1,2,27,50}};
    if(bf || custom) {initial.bf_custom_snapshot=custom;strcpy(initial.fc_variant,"BTFL");initial.fc_major=4;initial.fc_minor=5;
        initial.api_major=1;initial.api_minor=46;
        if(custom){initial.fc_major=26;initial.fc_minor=6;initial.fc_patch=2;initial.api_minor=48;}}
    FcLink link;FcLinkStats stats;MspClient m;
    Emulator e={.fd=pair[1],.bf=bf};assert(!pthread_mutex_init(&e.mutex,NULL));pthread_t fc;
    assert(!pthread_create(&fc,NULL,emulate,&e));assert(!fc_link_start(&link,&initial));
    uint16_t channels[8]={1500,1500,1000,1500,1000,1000,1000,1000};
    uint64_t start=us();unsigned controls=0;
    for(unsigned i=0;i<2*hz;++i) {
        until(start+i*1000000ULL/hz);
        /* Equivalent camera work blocks only the control caller. UART has its
         * own lifecycle and clock. No physical device is opened by this test. */
        until(us()+8000);
        fc_link_read(&link,&m,&stats);assert(!fc_link_send_rc(&link,channels));++controls;
    }
    until(start+2000000);fc_link_read(&link,&m,&stats);
    double seconds=(us()-start)*1e-6;
    float feedback=m.snapshot_count/seconds,control=controls/seconds;
    printf("FC link timing: duration=%.6f feedback=%.2f control=%.2f missed=%u late_us=%u\n",
        seconds,feedback,control,stats.missed_deadlines,stats.max_lateness_us);
    printf("requests=%u accepted=%u rejected=%u timeouts=%u io_errors=%u\n",
        m.snapshot_requests,m.snapshot_count,m.snapshot_rejected,m.snapshot_timeouts,stats.io_errors);fflush(stdout);fflush(stdout);
    assert(feedback>feedback_hz*.94f && feedback<feedback_hz*1.03f && control>hz*.97f && control<hz*1.03f);
    assert(m.imu_count==m.attitude_count && m.snapshot_count==m.imu_count && m.gyro_history_count==32);
    if(bf || custom)assert(!m.accel_valid && !m.accel_count);
    else assert(m.accel_valid && m.accel_count>85 && m.accel_count<105 && fabsf(m.accel_up_m_s2)<.01f);
    unsigned before=m.snapshot_count;
    until(us()+300000);fc_link_read(&link,&m,&stats);
    unsigned independent=m.snapshot_count-before;assert(independent>=feedback_hz*.26f && independent<=feedback_hz*.34f);
    pthread_mutex_lock(&e.mutex);e.drop=1;pthread_mutex_unlock(&e.mutex);
    until(us()+50000);fc_link_read(&link,&m,&stats);
    uint64_t last=m.last_imu_ms;before=m.snapshot_count;
    until(us()+140000);fc_link_read(&link,&m,&stats);
    assert(m.snapshot_count==before && m.last_imu_ms==last && (bf?m.bf_multi_timeouts>=1:m.snapshot_timeouts>=5));
    struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);uint64_t now=(uint64_t)t.tv_sec*1000+t.tv_nsec/1000000;
    assert(control_block_reason(&m,5,now,1)!=NULL);
    pthread_mutex_lock(&e.mutex);e.drop=0;pthread_mutex_unlock(&e.mutex);
    until(us()+400000);fc_link_read(&link,&m,&stats);assert(m.snapshot_count>before+feedback_hz*.15f && m.imu_valid);
    assert(m.last_imu_ms>last && !stats.tx_errors && !stats.io_errors);
    fc_link_stop(&link,&m);
    pthread_mutex_lock(&e.mutex);e.stop=1;pthread_mutex_unlock(&e.mutex);pthread_join(fc,NULL);
    assert(e.rc==2*hz && e.slow>=20 && e.max_queue<8);
    printf("FC link PASS: %.2f Hz feedback, %.2f Hz control, %u feedback replies during 300 ms camera pause, %u timed-out requests; FC/115200 reply wire model, slow queries, full gyro history, legacy refusal, stop/join (missed=%u, max_late_us=%u, max_queue=%u)\n",
        feedback,control,independent,m.snapshot_timeouts,stats.missed_deadlines,stats.max_lateness_us,e.max_queue);
    /* A new lifecycle cannot reuse the prior worker or parser state. */
    assert(!fc_link_start(&link,&m));fc_link_stop(&link,&m);
    pthread_mutex_destroy(&e.mutex);close(pair[0]);close(pair[1]);return 0;
}
