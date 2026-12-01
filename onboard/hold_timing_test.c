/* Exercise the actual wire decoder and flow compensation with independently
 * generated motion/transport clocks. No motor model or controller tuning. */
#include "msp.c"
#include "position_hold.c"
#include <assert.h>
#include <stdio.h>

static void put32(uint8_t *p,uint32_t value)
{
    for(unsigned i=0;i<4;++i)p[i]=(uint8_t)(value>>(8*i));
}

static float motion(double ms,unsigned axis)
{
    double phase=2.0*M_PI*4.2*(ms-3000.0)*.001+axis*.7;
    return .3*sin(phase);
}

static float motion_average(double end_ms,double interval_ms,unsigned axis)
{
    double w=2.0*M_PI*4.2;
    double end=w*(end_ms-3000.0)*.001+axis*.7;
    double start=end-w*interval_ms*.001;
    return (float)(.3*(cos(start)-cos(end))/(w*interval_ms*.001));
}

static void snapshot(MspClient *m,unsigned i,unsigned jitter,unsigned capture_delay)
{
    uint64_t reference=3000+i*10+capture_delay;
    uint64_t requested=3000+i*10-jitter,received=reference+6;
    uint8_t *p=m->payload;
    memset(p,0,36);m->length=36;p[0]=2;p[1]=3;
    put32(p+2,1000000+i*10000+capture_delay*1000);put32(p+32,i+1);
    for(unsigned axis=0;axis<2;++axis)
        put32(p+20+axis*4,(uint32_t)(int32_t)lrint(motion(reference,axis)*RAD_TO_DEG*1000));
    m->snapshot_pending[0]=(MspSnapshotRequest){.id=i+1,.sent_ms=requested};
    handle_snapshot(m,received);
    assert(m->snapshot_count==i+1);
    /* Transport estimation must never make the safety freshness clock newer. */
    assert(m->last_imu_ms==requested && m->last_attitude_ms==requested);
}

static void clock_boundary_test(void)
{
    MspClient m={0};
    for(unsigned i=0;i<120;++i) {
        uint64_t received=5000+i*10+6,requested=5000+i*10-i%7;
        uint8_t *p=m.payload;memset(p,0,36);m.length=36;p[0]=2;p[1]=3;
        put32(p+2,0xffffc000u+i*10125u); /* fractional ms, wrap, clock drift */
        put32(p+6,2356);put32(p+10,1234);put32(p+32,i+1);
        m.snapshot_pending[0]=(MspSnapshotRequest){.id=i+1,.sent_ms=requested};
        handle_snapshot(&m,received);
        assert(m.snapshot_count==i+1 && !m.snapshot_resets);
        assert(m.snapshot_sample_ms>=requested && m.snapshot_sample_ms<=received);
        assert(m.last_imu_ms==requested-2 && m.last_attitude_ms==requested-3);
        assert(fabs(m.gyro_sample_ms-(m.snapshot_sample_ms-1.234))<1e-8);
        for(unsigned j=1;j<m.gyro_history_count;++j)
            assert(fabs(m.gyro_history[j].time_ms-m.gyro_history[j-1].time_ms-10.125)<1e-8);
    }
    assert(m.snapshot_clock_adjustments>0);
    puts("sample clock PASS: fractional ages, FC wrap/drift, bounded epoch correction and coherent history");
}

static void rotation_test(int variable_capture)
{
    MspClient m={0};double sum2=0,max_error=0,old_sum2=0,old_max=0;unsigned count=0;
    static const unsigned request_jitter[]={0,1,3,6,4,2};
    for(unsigned i=0;i<500;++i) {
        snapshot(&m,i,variable_capture?0:request_jitter[i%6],variable_capture?(i%2)*2:0);
        if(i<32 || i%2)continue;
        uint64_t received=3000+i*10+6;
        Mtf02Sample flow={.valid=1,.flow_quality=120,.range_quality=255,
            .received_ms=received,.received_us=received*1000,
            .range_received_ms=received,.distance_mm=1000,
            .flow_delta_ms=20,.flow_delta_us=20000};
        double end=received-POSITION_HOLD_FLOW_DELAY_MS;
        flow.flow_rate_x_rad_s=-motion_average(end,20,1);
        flow.flow_rate_y_rad_s=-motion_average(end,20,0);
        float velocity[2];
        assert(!estimate_velocity_at_height(&flow,&m,8,0,1,velocity,NULL));
        double error=hypot(velocity[0],velocity[1]);
        sum2+=error*error;max_error=fmax(max_error,error);++count;
        /* Reconstruct the former request-time labels on these same decoded
         * rates. The analytic physical motion/flow is independent of either
         * labeling, so this also records a reproducible pre-fix comparison. */
        MspClient legacy=m;
        for(unsigned j=0;j<legacy.gyro_history_count;++j) {
            unsigned n=i+1-legacy.gyro_history_count+j;
            legacy.gyro_history[j].time_ms=3000+n*10-(variable_capture?0:request_jitter[n%6]);
        }
        assert(!estimate_velocity_at_height(&flow,&legacy,8,0,1,velocity,NULL));
        error=hypot(velocity[0],velocity[1]);old_sum2+=error*error;old_max=fmax(old_max,error);
    }
    double rms=sqrt(sum2/count);
    printf("pure rotation + %s: false velocity RMS %.6f m/s, max %.6f m/s\n",
           variable_capture?"8/12 ms FC sample spacing":"0..6 ms request jitter",rms,max_error);
    printf("same input with former timestamps: RMS %.6f m/s, max %.6f m/s\n",sqrt(old_sum2/count),old_max);
    fflush(stdout);
    assert(rms<.002 && max_error<.003);
    assert(rms<.5*sqrt(old_sum2/count));
}

int main(void)
{
    clock_boundary_test();
    rotation_test(0);rotation_test(1);
    puts("hold timing PASS: transport jitter cannot become horizontal motion; conservative safety age preserved");
    return 0;
}
