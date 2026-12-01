/* Compile the production camera/control integration too: this catches drift
 * between the worker API, timestamp consumer and the hardware main loop. */
#define main drone_program_main
#define ioctl test_ioctl
#define select test_select
#include "drone_shadow.c"
#undef main
#undef ioctl
#undef select
#include <assert.h>
#include <stdarg.h>

static unsigned fake_next,fake_available,fake_released[3],fake_release_count;
static uint32_t fake_sequence;

int test_select(int count,fd_set *readfds,fd_set *writefds,fd_set *exceptfds,struct timeval *timeout)
{
    (void)count;(void)readfds;(void)writefds;(void)exceptfds;(void)timeout;return 1;
}

int test_ioctl(int fd,unsigned long request,...)
{
    (void)fd;va_list args;va_start(args,request);struct v4l2_buffer *b=va_arg(args,void *);va_end(args);
    if(request==VIDIOC_DQBUF) {
        if(fake_next==fake_available) {errno=EAGAIN;return -1;}
        b->index=fake_next++;b->sequence=++fake_sequence;
        b->flags=V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;b->timestamp.tv_sec=b->sequence;
        b->m.planes->bytesused=FRAME_BYTES;
        return 0;
    }
    assert(request==VIDIOC_QBUF && fake_release_count<3);
    fake_released[fake_release_count++]=b->index;return 0;
}

static void queued_capture_test(void)
{
    Capture c={.fd=42,.count=3,.have_sequence=1,.sequence=10};uint8_t pixels[3];
    for(int i=0;i<3;++i)c.buffers[i]=(CaptureBuffer){.data=&pixels[i],.length=FRAME_BYTES};
    fake_next=0;fake_available=3;fake_sequence=10;fake_release_count=0;
    uint8_t *data;size_t bytes;unsigned index;
    assert(!capture_frame(&c,&data,&bytes,&index));
    assert(index==2 && data==&pixels[2] && bytes==FRAME_BYTES);
    assert(c.sequence==13 && c.dropped==2 && c.timestamp_us==13000000 && c.timestamp_monotonic);
    assert(fake_next==3 && fake_release_count==2 && fake_released[0]==0 && fake_released[1]==1);
    assert(!capture_release(&c,index));assert(fake_released[2]==2);
    fake_next=0;fake_available=1;fake_release_count=0;
    assert(!capture_frame(&c,&data,&bytes,&index));
    assert(index==0 && c.sequence==14 && c.dropped==2 && fake_release_count==0);
}

typedef struct { unsigned number,delay_us,fail_at; } SyntheticCamera;

static int synthetic_camera(void *context,uint8_t *image,CameraResult *r)
{
    SyntheticCamera *s=context;
    usleep(s->number==6?250000:s->delay_us);
    if(s->fail_at && s->number>=s->fail_at) {errno=EIO;return -1;}
    unsigned number=++s->number;
    memset(image,number%256,FRAME_BYTES);
    r->sequence=number;r->timestamp_us=monotonic_us();r->timestamp_monotonic=1;
    r->detection.valid=1;r->detection.cx=(float)number;
    return 0;
}

static void cached_target_test(void)
{
    TargetGuard g={0};
    target_guard_observe_frame(&g,1000,1,1,160);
    for(uint64_t t=1014;t<=1112;t+=14)target_guard_observe_frame(&g,t,0,1,160);
    assert(g.valid_streak==1 && !g.acquired && g.last_valid_ms==1000);
    target_guard_observe_frame(&g,1126,0,0,160);
    assert(!g.valid_streak && !g.current_valid && !g.acquired);
    for(uint64_t t=1200;t<=1400;t+=50)target_guard_observe_frame(&g,t,1,1,160);
    assert(g.valid_streak==5 && g.acquired);
    target_guard_sent(&g);
    for(uint64_t t=1414;t<=1512;t+=14)target_guard_observe_frame(&g,t,0,1,160);
    assert(g.last_valid_ms==1400);
    target_guard_observe_frame(&g,1526,0,0,160);
    assert(target_guard_coasting(&g));
    target_guard_observe_frame(&g,1901,0,0,160);
    assert(g.loss_latched && !g.acquired);
}

static void low_flow_visual_return_test(void)
{
    for(unsigned fault=0;fault<4;++fault) {
        TargetGuard guard={0};PositionHold hold={0};HoldSwitch sw={0};
        for(uint64_t t=1000;t<=1200;t+=40)target_guard_observe(&guard,t,1,160);
        target_guard_sent(&guard);
        for(uint64_t t=1220;t<=2000;t+=20)target_guard_observe(&guard,t,0,160);
        assert(guard.loss_latched);
        for(uint64_t t=2020;t<=2220;t+=20)target_guard_observe(&guard,t,1,160);
        assert(guard.valid_streak>=5 && guard.loss_latched && !guard.acquired);
        hold.active=1;hold.awaiting_flow_entry=1;hold.mode=HOLD_ALTITUDE_ONLY;
        hold.horizontal_mode=HOLD_HORIZONTAL_LEVEL; /* low-quality ground flow */
        if(fault==1)position_hold_request_landing(&hold,2200,"height_reference_landing");
        if(fault==2)hold.range_fault=1;
        hold_rearm_visual_target(&hold,&guard,2220,fault!=3,0,160);
        assert(guard.loss_latched); /* transient target cannot clear it */
        hold_rearm_visual_target(&hold,&guard,2220,fault!=3,1,160);
        if(!fault) {
            assert(!guard.loss_latched && !target_guard_block_reason(&guard));
            assert(!position_hold_select(&sw,2220,1,1,1,0,hold.active));
        } else {
            assert(guard.loss_latched && !guard.acquired);
            if(fault==1)assert(hold.landing_active && hold.range_fault);
        }
    }
    puts("visual return PASS: stable target resumes despite missing ground flow; transient target, landing, height fault and ineligible output cannot clear latch");
}

static void camera_fault_landing_test(void)
{
    int fault=0;uint64_t last=1000000;
    /* An arriving image refreshes progress before the timeout check. A real
     * stall/error latches; a later image cannot silently resume navigation. */
    assert(camera_progress(&fault,1,2100000,&last) && !fault);
    assert(!camera_progress(&fault,0,3100000,&last) && !fault);
    assert(!camera_progress(&fault,0,3100001,&last) && fault);
    assert(!camera_progress(&fault,1,3120000,&last) && fault);
    fault=0;assert(!camera_progress(&fault,-1,3130000,&last) && fault);

    PositionHold hold={0};FlightSafety safety={0};ControlHandoff handoff={0};
    unsigned sends=0;fault=0;last=1000000;
    for(uint64_t now=1000;now<=5000;now+=20) {
        MspClient m={0};memcpy(m.fc_variant,"BTFL",5);
        m.fc_major=26;m.fc_minor=6;m.fc_patch=2;m.api_major=1;m.api_minor=48;
        m.attitude_valid=m.imu_valid=m.snapshot_supported=m.bf_custom_snapshot=1;
        m.last_attitude_ms=m.last_imu_ms=m.last_snapshot_ms=m.last_modes_ms=now;
        m.box_count=2;m.box_ids[0]=0;m.box_ids[1]=50;m.active_modes[0]=3;m.active_modes_length=1;
        m.tuning_valid=m.deadband_valid=m.bf_rx_valid=m.battery_valid=1;
        m.bf_midrc=1500;m.bf_rates_type=3;m.bf_throttle_limit_percent=100;
        m.bf_thr_mid=m.bf_thr_hover=50;m.battery_cells=1;m.battery_volts=3.5f;
        for(int a=0;a<3;++a){m.bf_rc_rates[a]=7;m.rates[a]=67;m.bf_rate_limit[a]=1998;}
        int new_image=camera_progress(&fault,now<1800 || now>=3500?1:0,now*1000,&last);
        if(now>2780)assert(fault && !new_image);
        Mtf02Sample sample={.valid=1,.received_ms=now,.range_received_ms=now,
            .distance_mm=1000,.range_quality=255,.flow_quality=110,.flow_delta_ms=20};
        float w[3],g[3],action[4],safe[4],applied[4];uint16_t rc[4];
        assert(!control_block_reason(&m,5,now,1));
        if(fault)position_hold_request_landing(&hold,now,"camera_fault_landing");
        assert(!position_hold_step(&hold,&sample,now,&m,8,0,w));
        flight_gravity(m.roll_deg,m.pitch_deg,g);
        action[0]=2*hold.thrust_n/FLIGHT_MAX_THRUST_N-1;
        for(int a=0;a<3;++a)action[a+1]=w[a]/FLIGHT_MAX_RATE_RAD_S;
        assert(!flight_safety_apply(&safety,now,g,m.rates_rad_s,(float[2]){0},0,
                                   FLIGHT_SAFETY_POSITION_HOLD,action,safe));
        assert(!flight_map_action(&m,safe,rc,applied));
        assert(rc[3]>1400 && control_handoff_allow(&handoff,1) && !handoff.released);
        handoff.commanded=1;++sends;
        if(fault)assert(hold.landing_active && !strcmp(hold.landing_reason,"camera_fault_landing"));
    }
    assert(sends==201 && hold.landing_active && !hold.landed && !handoff.released);
    puts("camera stall PASS: >1s image loss, recovered images excluded, mapped landing RC continues without handback");
}

int main(void)
{
    camera_fault_landing_test();
    queued_capture_test();
    cached_target_test();
    low_flow_visual_return_test();
    CameraWorker worker;CameraResult r={0};SyntheticCamera producer={.delay_us=60000};
    uint8_t *image=malloc(FRAME_BYTES);assert(image);
    assert(!camera_worker_start(&worker,FRAME_BYTES,synthetic_camera,&producer));
    volatile sig_atomic_t active=1;ControlClock clock={0};
    unsigned images=0,unchanged=0;uint64_t begin=monotonic_us();
    while(monotonic_us()-begin<2000000) {
        assert(control_clock_wait(&clock,70,&active));
        int rc=camera_worker_read(&worker,r.number,image,&r);assert(rc>=0);
        if(rc) {
            ++images;assert(r.sequence==r.number && r.detection.cx==r.number);
            for(unsigned i=0;i<FRAME_BYTES;++i)assert(image[i]==r.number%256);
        } else ++unchanged;
    }
    double hz=clock.ticks*1000000.0/(monotonic_us()-begin);
    assert(hz>60 && hz<80 && images>=10 && images<40 && unchanged>50);
    printf("slow camera PASS: %.2f Hz control, %u fresh frames, %u independent ticks (60ms processing + 250ms stall)\n",
           hz,images,unchanged);
    camera_worker_stop(&worker);

    /* A slow consumer gets the latest complete image, never an unbounded FIFO. */
    producer=(SyntheticCamera){.delay_us=4000};memset(&r,0,sizeof(r));
    assert(!camera_worker_start(&worker,FRAME_BYTES,synthetic_camera,&producer));
    usleep(350000);
    int rc;
    do {rc=camera_worker_read(&worker,0,image,&r);}while(!rc);
    assert(rc==1 && r.number>=10 && image[0]==r.number%256 && image[FRAME_BYTES-1]==image[0]);
    camera_worker_stop(&worker);
    producer=(SyntheticCamera){.delay_us=2000,.fail_at=2};
    assert(!camera_worker_start(&worker,FRAME_BYTES,synthetic_camera,&producer));
    usleep(20000);assert(camera_worker_read(&worker,0,image,&r)==-1 && errno==EIO);
    camera_worker_stop(&worker);free(image);

    /* Late slots are counted and skipped; no replay of missed RC commands. */
    memset(&clock,0,sizeof(clock));assert(control_clock_wait(&clock,70,&active));
    usleep(85000);assert(control_clock_wait(&clock,70,&active));
    assert(clock.ticks==2 && clock.missed>=4 && clock.next_us>clock.last_us);
    active=0;assert(!control_clock_wait(&clock,70,&active));
    puts("async camera PASS: coherent latest-only publication, capture faults, cached target admission/loss, skipped deadlines and stop");
    return 0;
}
