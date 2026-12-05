#include "position_hold.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define RAD 0.01745329251994329577f

static MspClient feedback(uint64_t t)
{
    MspClient m={0};
    m.attitude_valid=m.imu_valid=1;
    m.last_attitude_ms=m.last_imu_ms=t;
    m.battery_volts=3.5f;
    return m;
}

/* Independent down-facing pinhole observation, yaw=0 and alignment8.
 * Current tests keep height fixed to isolate horizontal landing behavior. */
static Mtf02Sample observation(uint64_t t,float vx,float vy,float wx,float wy)
{
    Mtf02Sample s={0};
    s.valid=s.range_valid=1;
    s.received_ms=s.range_received_ms=t;
    s.flow_quality=120;s.range_quality=255;s.distance_mm=1000;
    s.flow_delta_ms=20;s.flow_delta_us=20000;s.received_us=t*1000;
    s.flow_rate_x_rad_s=vx-wy;
    s.flow_rate_y_rad_s=vy-wx;
    return s;
}

static void landing_brake_test(float yaw_deg)
{
    PositionHold h={0};float w[3];
    float c=cosf(yaw_deg*RAD),sine=sinf(yaw_deg*RAD);
    for(uint64_t t=1000;t<=2000;t+=20) {
        MspClient m=feedback(t);m.yaw_deg=yaw_deg;Mtf02Sample s=observation(t,0,0,0,0);
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
    }
    position_hold_request_landing(&h,2000,"test_landing");
    float vx=.45f,vy=-.30f,roll=0,pitch=0,wx=0,wy=0,x=0,y=0;
    for(uint64_t t=2020;t<=6000;t+=20) {
        MspClient m=feedback(t);m.roll_deg=roll/RAD;m.pitch_deg=pitch/RAD;
        m.rates_rad_s[0]=wx;m.rates_rad_s[1]=wy;m.yaw_deg=yaw_deg;
        Mtf02Sample s=observation(t,c*vx+sine*vy,-sine*vx+c*vy,wx,wy);
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(h.landing_active && h.mode==HOLD_LANDING);
        /* Independent 80 ms rate response and constant lateral disturbance. */
        wx+=(w[0]-wx)*.25f;wy+=(w[1]-wy)*.25f;
        roll+=wx*.02f;pitch+=wy*.02f;
        vx+=(9.81f*(c*pitch-sine*roll)+.10f-.15f*vx)*.02f;
        vy+=(9.81f*(sine*pitch+c*roll)-.08f-.15f*vy)*.02f;
        x+=vx*.02f;y+=vy*.02f;
    }
    printf("landing horizontal yaw=%.0f: speed=%.4f distance=%.4f tilt=(%.3f,%.3f)\n",
           yaw_deg,hypotf(vx,vy),hypotf(x,y),h.target_tilt_rad[0]/RAD,h.target_tilt_rad[1]/RAD);
    fflush(stdout);
    assert(hypotf(vx,vy)<.08f && hypotf(x,y)<.65f);
}

static void horizontal_fault_tests(void)
{
    PositionHold h={0};float w[3];
    for(uint64_t t=1000;t<=2000;t+=20) {
        MspClient m=feedback(t);Mtf02Sample s=observation(t,0,0,0,0);
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
    }
    /* A valid roof step changes flow scale, not the aircraft's XY anchor or
     * the availability of horizontal feedback. Give independent 0.30m/s flow
     * at 193mm while the absolute-height estimator is still rejecting it. */
    for(uint64_t t=2020;t<=2120;t+=20) {
        MspClient m=feedback(t);Mtf02Sample s=observation(t,.30f/.193f,0,0,0);
        s.distance_mm=193;
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(h.vertical.mode!=VERTICAL_TRACKING);
        assert(h.horizontal_mode==HOLD_HORIZONTAL_POSITION && !h.horizontal_latched);
        assert(h.velocity_north_m_s>.05f && h.velocity_north_m_s<.301f);
        assert(h.target_tilt_rad[1]<0);
    }
    position_hold_request_landing(&h,2120,"height_reference_landing");
    MspClient m=feedback(2140);Mtf02Sample s=observation(2140,.30f/.193f,0,0,0);
    s.distance_mm=193;
    assert(!position_hold_step(&h,&s,2140,&m,8,0,w));
    assert(h.mode==HOLD_LANDING && h.horizontal_mode==HOLD_HORIZONTAL_VELOCITY);
    assert(h.target_tilt_rad[1]<0);
    float frozen_n=h.position_north_m,frozen_e=h.position_east_m;

    /* Both missing range and poor flow forbid measured velocity control.
     * A restored stream qualifies for 300ms, then brakes without recovering
     * the old anchor or leaving the latched landing. */
    for(uint64_t t=2160;t<=2600;t+=20) {
        m=feedback(t);s=observation(t,10,10,0,0);s.range_quality=0;
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(h.horizontal_mode!=HOLD_HORIZONTAL_VELOCITY && !h.landed);
    }
    assert(h.horizontal_mode==HOLD_HORIZONTAL_LEVEL);
    for(uint64_t t=2620;t<=3000;t+=20) {
        m=feedback(t);s=observation(t,.25f,-.20f,0,0);
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        if(t<2920)assert(h.horizontal_mode==HOLD_HORIZONTAL_LEVEL);
        else assert(h.horizontal_mode==HOLD_HORIZONTAL_VELOCITY);
        assert(h.mode==HOLD_LANDING && h.position_north_m==frozen_n && h.position_east_m==frozen_e);
        assert(!strcmp(h.landing_reason,"height_reference_landing"));
    }
    assert(h.target_tilt_rad[1]<0 && h.target_tilt_rad[0]>0);
    /* Recovery from excessive tilt has priority over flow braking. */
    m=feedback(3020);m.roll_deg=20;s=observation(3020,.25f,0,0,0);
    assert(!position_hold_step(&h,&s,3020,&m,8,0,w));
    assert(!strcmp(h.horizontal_reason,"landing_attitude_recovery") && w[0]<0);
    assert(h.horizontal_accel_m_s2[0]==0 && h.horizontal_accel_m_s2[1]==0);

    /* Invalid installation config must never silently use the default axes
     * to brake, even after a healthy stream reappears. */
    m=feedback(3040);s=observation(3040,.25f,0,0,0);
    assert(!position_hold_step(&h,&s,3040,&m,99,0,w));
    for(uint64_t t=3060;t<=3500;t+=20) {
        m=feedback(t);s=observation(t,.25f,0,0,0);
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(h.horizontal_mode!=HOLD_HORIZONTAL_VELOCITY && h.horizontal_config_fault);
    }
    puts("horizontal faults PASS: independent surface range, velocity reacquisition, frozen anchor, tilt/config guards");
}

static void landing_trim_test(void)
{
    PositionHold h={0};float w[3];
    for(uint64_t t=1000;t<=2000;t+=20) {
        MspClient m=feedback(t);Mtf02Sample s=observation(t,0,0,0,0);
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
    }
    h.position_north_m=.8f;h.position_east_m=-.7f;
    h.integral_north_m_s2=.30f;h.integral_east_m_s2=-.20f;
    h.horizontal_accel_m_s2[0]=.30f;h.horizontal_accel_m_s2[1]=-.20f;
    position_hold_request_landing(&h,2000,"trim_landing");
    MspClient m=feedback(2020);Mtf02Sample s=observation(2020,0,0,0,0);
    assert(!position_hold_step(&h,&s,2020,&m,8,0,w));
    assert(h.horizontal_mode==HOLD_HORIZONTAL_VELOCITY);
    assert(fabsf(h.horizontal_accel_m_s2[0]-.30f)<1e-5f);
    assert(fabsf(h.horizontal_accel_m_s2[1]+.20f)<1e-5f);
    for(uint64_t t=2040;t<=2400;t+=20) {
        m=feedback(t);s=observation(t,.20f/.1f,0,0,0);s.distance_mm=100;
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(h.position_north_m==.8f && h.position_east_m==-.7f);
        assert(h.integral_north_m_s2==.30f && h.integral_east_m_s2==-.20f);
    }
    assert(hypotf(h.horizontal_accel_m_s2[0],h.horizontal_accel_m_s2[1])<.29f);
    puts("landing trim PASS: retained force bias, frozen old anchor, near-surface fade without windup");
}

static void landing_without_initial_flow_test(void)
{
    PositionHold h={0};HoldPrefilter pre={0};float w[3];
    for(uint64_t t=1200;t<=2000;t+=20) {
        MspClient m=feedback(t);Mtf02Sample s=observation(t,0,0,0,0);s.flow_quality=0;
        position_hold_prefilter_observe(&pre,&s,t,&m,8,0);
        assert(!position_hold_step_prefiltered(&h,&pre,&s,t,&m,8,0,w));
    }
    assert(h.awaiting_flow_entry);
    position_hold_request_landing(&h,2000,"no_initial_flow");
    for(uint64_t t=2020;t<=2600;t+=20) {
        MspClient m=feedback(t);Mtf02Sample s=observation(t,.25f,0,0,0);
        position_hold_prefilter_observe(&pre,&s,t,&m,8,0);
        assert(!position_hold_step_prefiltered(&h,&pre,&s,t,&m,8,0,w));
        assert(h.landing_active && h.mode==HOLD_LANDING);
    }
    assert(h.horizontal_mode==HOLD_HORIZONTAL_VELOCITY && h.target_tilt_rad[1]<0);
    assert(h.position_north_m==0 && h.position_east_m==0);
    puts("landing late flow PASS: missing entry flow does not permanently disable landing braking");
}

static double angle(double ms,unsigned axis)
{
    return (.3+.1*axis)*RAD*sin(2*M_PI*4.2*ms*.001+axis*.6);
}

static void analytic_gyro(double ms,float w[3])
{
    double roll=angle(ms,0),rate0=.3*RAD*2*M_PI*4.2*cos(2*M_PI*4.2*ms*.001);
    double rate1=.4*RAD*2*M_PI*4.2*cos(2*M_PI*4.2*ms*.001+.6);
    w[0]=(float)rate0;w[1]=(float)(rate1*cos(roll));w[2]=(float)(-rate1*sin(roll));
}

static void attitude_latency_test(void)
{
    for(unsigned delay=15;delay<=26;delay+=11) {
        double old2=0,new2=0;
        for(unsigned i=0;i<700;++i) {
            uint64_t t=200000+14*i;
            PositionHold h={0};float w[3];MspClient m=feedback(t);
            m.attitude_sample_ms=t-30.0;m.gyro_sample_ms=t-(double)delay;
            m.roll_deg=(float)(angle(t-30,0)/RAD);m.pitch_deg=(float)(angle(t-30,1)/RAD);
            analytic_gyro(t-delay,m.rates_rad_s);m.gyro_history_count=9;
            for(unsigned j=0;j<9;++j) {
                double stamp=t-(double)delay-80+j*10;
                m.gyro_history[j].time_ms=stamp;
                analytic_gyro(stamp,m.gyro_history[j].rates);
            }
            Mtf02Sample s=observation(t,0,0,0,0);s.flow_quality=0;
            assert(!position_hold_step(&h,&s,t,&m,8,0,w));
            assert(h.attitude_prediction_ms==30.0f);
            for(unsigned axis=0;axis<2;++axis) {
                double actual=angle(t,axis)/RAD;
                double old=(axis?m.pitch_deg:m.roll_deg)-actual;
                double prediction=h.control_attitude_deg[axis]-actual;
                old2+=old*old;new2+=prediction*prediction;
            }
            /* Freshness cannot be hidden by prediction and extrapolation has
             * a strict horizon, even while ordinary attitude remains usable. */
            m.attitude_sample_ms=t-41.0;
            assert(!position_hold_step(&h,&s,t,&m,8,0,w));
            assert(h.attitude_prediction_ms==0 && h.control_attitude_deg[0]==m.roll_deg);
        }
        printf("4.2Hz attitude, 30ms attitude/%ums gyro delay: raw RMS %.5fdeg predicted %.5fdeg\n",
               delay,sqrt(old2/1400),sqrt(new2/1400));
        assert(new2<.30*old2);
    }
}

static void attitude_guard_test(void)
{
    for(unsigned fault=0;fault<7;++fault) {
        uint64_t t=5000;PositionHold h={0};float w[3];MspClient m=feedback(t);
        m.roll_deg=1;m.attitude_sample_ms=t-30;m.gyro_sample_ms=t-10;
        m.gyro_history_count=5;
        for(unsigned i=0;i<5;++i) {
            m.gyro_history[i].time_ms=t-50+i*10;
            m.gyro_history[i].rates[0]=.2f;
        }
        if(fault==0)m.gyro_history[2].time_ms=m.gyro_history[1].time_ms;
        if(fault==1)m.gyro_history[2].rates[0]=NAN;
        if(fault==2)m.gyro_history[0].time_ms=NAN;
        if(fault==3)m.attitude_sample_ms=t+1;
        if(fault==4)m.gyro_sample_ms=t-41;
        if(fault==5)m.gyro_history_count=MSP_GYRO_HISTORY+1;
        if(fault==6)for(unsigned i=0;i<5;++i)m.gyro_history[i].rates[0]=4;
        Mtf02Sample s=observation(t,0,0,0,0);s.flow_quality=0;
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(h.attitude_prediction_ms==0 && h.control_attitude_deg[0]==m.roll_deg);
        assert(isfinite(w[0]) && isfinite(w[1]));
    }
    puts("attitude prediction guards PASS: malformed history, invalid time, fast rotation");
}

static void oscillation_guard_and_leso_test(void)
{
    /* 1) High-frequency oscillation guard (osc_lag_idx): rises under sustained
     *    7.7 Hz roll oscillation and REDUCES delayed outer-loop damping & P
     *    gain (preserving Nyquist margin under ~65 ms loop delay), then decays
     *    back down once quiet. */
    PositionHold hosc={0}; float w[3];
    for(unsigned i=0;i<80;++i) {
        uint64_t t=2000+i*14;
        MspClient m=feedback(t);
        float phase=2.0f*(float)M_PI*7.7f*(i*0.014f);
        m.roll_deg=1.5f*sinf(phase);
        m.rates_rad_s[0]=0.85f*cosf(phase);
        Mtf02Sample so=observation(t,0,0,0,0); so.flow_quality=0;
        assert(!position_hold_step(&hosc,&so,t,&m,8,0,w));
    }
    float peak_lag=hosc.osc_lag_idx;
    assert(peak_lag > 0.35f && hosc.rp_gyro_damping < POSITION_HOLD_RP_GYRO_DAMPING_MAX * 0.85f);
    for(unsigned i=80;i<220;++i) {
        uint64_t t=2000+i*14;
        MspClient m=feedback(t);
        Mtf02Sample so=observation(t,0,0,0,0); so.flow_quality=0;
        assert(!position_hold_step(&hosc,&so,t,&m,8,0,w));
    }
    assert(hosc.osc_lag_idx < 0.05f);

    /* 2) Horizontal LESO rapid rejection of a sudden 0.35 m/s^2 (~2 deg) bias in HOLD_POSITION. */
    PositionHold hl={0};
    float x=0,y=0,vx=0,vy=0,r=0,p=0,wx=0,wy=0;
    for(unsigned i=0;i<300;++i) {
        uint64_t t=10000+i*20;
        MspClient m=feedback(t);
        m.roll_deg=r/RAD; m.pitch_deg=p/RAD;
        m.rates_rad_s[0]=wx; m.rates_rad_s[1]=wy;
        Mtf02Sample sl=observation(t,vx,vy,wx,wy);
        assert(!position_hold_step(&hl,&sl,t,&m,8,0,w));
        wx+=(w[0]-wx)*0.25f; wy+=(w[1]-wy)*0.25f;
        r+=wx*0.02f; p+=wy*0.02f;
        float dist_e=(i>=10)?0.35f:0.0f;
        vx+=(9.81f*p)*0.02f; vy+=(9.81f*r+dist_e)*0.02f;
        x+=vx*0.02f; y+=vy*0.02f;
    }
    printf("LESO pos 0.35m/s^2 @ 6s: leso_e=%.3f trim_e=%.3f y=%.4fm v=%.4fm/s (osc_peak=%.3f)\n",
           hl.leso_dist_m_s2[1],hl.integral_east_m_s2,y,hypotf(vx,vy),peak_lag);
    assert(fabsf(hl.leso_dist_m_s2[1]-0.35f)<0.03f);
    assert(fabsf(hl.integral_east_m_s2+0.35f)<0.06f);
    assert(fabsf(y)<0.10f && hypotf(vx,vy)<0.03f);

    /* 3) Horizontal LESO in HOLD_HORIZONTAL_VELOCITY (velocity_brake) cancels a
     *    persistent +0.55 m/s^2 (~3.2 deg roll bias) without saturating trim,
     *    then safely re-anchors into HOLD_HORIZONTAL_POSITION once settled! */
    PositionHold hb={0};
    int saw_velocity_brake=0;
    x=y=vx=vy=r=p=wx=wy=0;
    for(unsigned i=0;i<260;++i) {
        uint64_t t=20000+i*20;
        MspClient m=feedback(t);
        m.roll_deg=r/RAD; m.pitch_deg=p/RAD;
        m.rates_rad_s[0]=wx; m.rates_rad_s[1]=wy;
        Mtf02Sample sb=observation(t,vx,vy,wx,wy);
        /* Drop flow for 400 ms after entry so hold latches into velocity_brake. */
        if (i>=5 && i<25) sb.flow_quality=0;
        assert(!position_hold_step(&hb,&sb,t,&m,8,0,w));
        if (hb.horizontal_mode==HOLD_HORIZONTAL_VELOCITY) saw_velocity_brake=1;
        wx+=(w[0]-wx)*0.25f; wy+=(w[1]-wy)*0.25f;
        r+=wx*0.02f; p+=wy*0.02f;
        float dist_e=0.55f;
        vx+=(9.81f*p)*0.02f; vy+=(9.81f*r+dist_e)*0.02f;
        x+=vx*0.02f; y+=vy*0.02f;
    }
    printf("LESO brake+reanchor 0.55m/s^2 @ 5.2s: hmode=%d leso_e=%.3f trim_e=%.3f vy=%.4fm/s\n",
           (int)hb.horizontal_mode,hb.leso_dist_m_s2[1],hb.integral_east_m_s2,vy);
    assert(saw_velocity_brake);
    assert(hb.horizontal_mode==HOLD_HORIZONTAL_POSITION);
    assert(fabsf(hb.leso_dist_m_s2[1]-0.55f)<0.04f);
    assert(fabsf(hb.integral_east_m_s2+0.55f)<0.06f);
    assert(fabsf(vy)<0.04f);
    puts("Hold oscillation guard + pos/brake LESO PASS");
}

int main(void)
{
    for(unsigned i=0;i<4;++i)landing_brake_test(90*i);
    horizontal_fault_tests();
    landing_trim_test();
    landing_without_initial_flow_test();
    attitude_latency_test();
    attitude_guard_test();
    oscillation_guard_and_leso_test();
    return 0;
}
