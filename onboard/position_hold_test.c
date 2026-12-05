#include "position_hold.h"
#include "flight_control.h"
#include "flight_safety.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static MspClient ready_msp(uint64_t now)
{
    MspClient m;
    memset(&m,0,sizeof(m));
    m.attitude_valid=m.imu_valid=1;
    m.last_attitude_ms=m.last_imu_ms=now;
    m.accel_valid=1;m.last_accel_ms=now;m.accel_body_g[2]=1;
    return m;
}

static Mtf02Sample sample(uint64_t now, int16_t flow_x, int16_t flow_y)
{
    Mtf02Sample s={0};
    s.valid=1;s.received_ms=now;s.range_received_ms=now;s.distance_mm=1000;s.flow_quality=120;
    s.flow_x=flow_x;s.flow_y=flow_y;
    s.flow_rate_x_rad_s=flow_x*0.01f;s.flow_rate_y_rad_s=flow_y*0.01f;
    s.range_quality=255;
    return s;
}

static unsigned mapped_throttle(PositionHold *h,MspClient *m,float rates[3],uint64_t now)
{
    FlightSafety safety={0};float g[3],uv[2]={0},action[4],out[4],applied[4];uint16_t rc[4];
    flight_gravity(m->roll_deg,m->pitch_deg,g);
    action[0]=2*h->thrust_n/FLIGHT_MAX_THRUST_N-1;
    for(int a=0;a<3;++a){action[a+1]=rates[a]/FLIGHT_MAX_RATE_RAD_S;m->rates[a]=70;}
    m->battery_volts=3.7f;
    assert(!flight_safety_apply(&safety,now,g,m->rates_rad_s,uv,0,FLIGHT_SAFETY_POSITION_HOLD,action,out));
    assert(!flight_map_action(m,out,rc,applied));
    return rc[3];
}

static void degradation_tests(void)
{
    PositionHold h={0};float w[3];MspClient m=ready_msp(1000);Mtf02Sample s=sample(1000,0,0);
    assert(!position_hold_step(&h,&s,1000,&m,2,0,w));
    float force=h.thrust_n;
    /* Indoor low-quality flow (55..89) must stay in HOLD_TRACKING via hysteresis
     * with quality-weighted filtering; only sub-threshold quality (<50) drops to grace. */
    for(uint64_t t=1020;t<=1060;t+=20) {
        m=ready_msp(t);s=sample(t,0,0);s.flow_quality=58;
        assert(!position_hold_step(&h,&s,t,&m,2,0,w));
        assert(h.mode==HOLD_TRACKING && h.flow_confidence>0.5f && h.flow_confidence<0.8f);
    }
    for(uint64_t t=1080;t<=1160;t+=20) {
        m=ready_msp(t);s=sample(t,0,0);s.flow_quality=45;
        assert(!position_hold_step(&h,&s,t,&m,2,0,w));
        assert(h.mode==HOLD_FLOW_GRACE && h.height_target_m==1 && mapped_throttle(&h,&m,w,t)>1400);
    }
    m=ready_msp(1180);s=sample(1180,0,0);
    assert(!position_hold_step(&h,&s,1180,&m,2,0,w));
    assert(h.mode==HOLD_TRACKING && h.height_target_m==1);
    /* A full flow outage leaves independent range height control operational.
     * No silent relock after >200ms of unobserved horizontal motion. */
    for(uint64_t t=1200;t<=1640;t+=20) {
        m=ready_msp(t);s=sample(t,0,0);s.valid=0;
        assert(!position_hold_step(&h,&s,t,&m,2,0,w));
        assert(mapped_throttle(&h,&m,w,t)>1400);
    }
    assert(h.mode==HOLD_ALTITUDE_ONLY);
    m=ready_msp(1660);s=sample(1660,0,0);
    assert(!position_hold_step(&h,&s,1660,&m,2,0,w));assert(h.mode==HOLD_ALTITUDE_ONLY);
    /* Restore qualified velocity feedback before testing the independent
     * height-loss landing path. Horizontal quality alone keeps hovering. */
    for(uint64_t t=1680;t<=2000;t+=20) {
        m=ready_msp(t);s=sample(t,0,0);
        assert(!position_hold_step(&h,&s,t,&m,2,0,w));
        assert(!h.landing_active);
    }
    assert(h.horizontal_mode==HOLD_HORIZONTAL_VELOCITY);
    /* Missing range keeps support briefly, then latches autonomous landing.
     * A height fault must not request the old manual handback. */
    for(uint64_t t=2020;t<3000;t+=20) {
        m=ready_msp(t);s=sample(t,0,0);s.distance_mm=79;
        assert(!position_hold_step(&h,&s,t,&m,2,0,w));
        assert(mapped_throttle(&h,&m,w,t)>1400);
        assert(h.mode==HOLD_HEIGHT_PREDICTING && fabsf(h.thrust_n-force)<.001f);
    }
    for(uint64_t t=3000;t<=3080;t+=20) {
        m=ready_msp(t);s=sample(t,0,0);s.distance_mm=79;
        assert(!position_hold_step(&h,&s,t,&m,2,0,w));
    }
    assert(h.range_fault && h.landing_active && h.mode==HOLD_LANDING);
    assert(!strcmp(h.reason,"height_reference_landing"));
    m=ready_msp(3100);s=sample(3100,0,0);
    assert(!position_hold_step(&h,&s,3100,&m,2,0,w));
    assert(h.mode==HOLD_LANDING); /* no silent navigation recovery */
    position_hold_reset(&h);m=ready_msp(3200);s=sample(3200,0,0);
    assert(!position_hold_step(&h,&s,3200,&m,2,0,w));
    m=ready_msp(3220);s=sample(3220,0,0);m.attitude_valid=0;
    assert(position_hold_step(&h,&s,3220,&m,2,0,w));
    position_hold_reset(&h);m=ready_msp(4000);s=sample(4000,0,0);s.distance_mm=20;
    assert(position_hold_step(&h,&s,4000,&m,2,0,w)); /* no auto takeoff */
}

static void height_confidence_test(void)
{
    PositionHold h={0};float w[3];
    /* Real downward motion creates a legitimate climb correction. Losing ToF
     * must discard that P demand and freeze I, before the old 1s timeout. */
    for(unsigned i=0;i<30;++i) {
        uint64_t t=1000+i*20;MspClient m=ready_msp(t);Mtf02Sample s=sample(t,0,0);
        s.distance_mm=i<20?1000:1000-5*(int)(i-19);
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
    }
    float integral=h.vertical_integral,previous=h.thrust_n;
    assert(previous>FLIGHT_MASS_KG*(9.81f+integral)+.05f);
    for(uint64_t t=1600;t<1760;t+=20) {
        MspClient m=ready_msp(t);Mtf02Sample s=sample(t,0,0);s.distance_mm=150;
        m.accel_up_m_s2=-9.2f; /* never substitute vibration-biased accel */
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(h.mode==HOLD_HEIGHT_PREDICTING && h.thrust_limited);
        assert(h.target_vertical_speed_m_s==0 && h.vertical_integral==integral);
        assert(h.thrust_n<=previous+1e-6f && h.thrust_n>.85f);
        previous=h.thrust_n;
    }
    assert(h.thrust_n<=FLIGHT_MASS_KG*(9.81f+integral)+1e-5f);

    /* v8 obstacle chain: recorded range knots, interpolated at 50 Hz (not a
     * full sensor replay). Covers rising obstacle, falling range, floor return
     * and increasing range during ascent. Every usable FC cycle must keep a
     * continuous bounded command, including any latched landing. */
    static const struct {unsigned ms;float mm;} trace[] = {
        {0,1110},{20,617},{120,632},{220,713},{320,789},
        {420,809},{520,811},{620,817},{720,808},{820,800},
        {920,784},{1020,785},{1134,759},{1234,763},{1334,780},
        {1434,742},{1548,657},{1648,631},{1691,1145},{1791,1217},
        {1891,1281},{1991,1390},{2091,1505},{2191,1642},{2291,1797},
        {2391,1968},{2491,2153},{2591,2324}
    };
    position_hold_reset(&h);
    for(uint64_t t=2000;t<=2400;t+=20) {
        MspClient m=ready_msp(t);Mtf02Sample s=sample(t,0,0);s.distance_mm=1110;
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
    }
    /* Negative hover bias reproduces measured pre-event thrust ~1.03 N. */
    h.vertical_integral=-.44f;h.thrust_n=FLIGHT_MASS_KG*(9.81f-.44f);
    float previous_thrust=h.thrust_n;unsigned k=0;
    for(unsigned ms=0;ms<=2600;ms+=20) {
        while(k+1<sizeof(trace)/sizeof(trace[0]) && ms>trace[k+1].ms)++k;
        float mm=trace[k].mm;
        if(k+1<sizeof(trace)/sizeof(trace[0]))
            mm+=(trace[k+1].mm-mm)*(ms-trace[k].ms)/(trace[k+1].ms-trace[k].ms);
        uint64_t t=2500+ms;MspClient m=ready_msp(t);Mtf02Sample s=sample(t,0,0);
        s.distance_mm=(int)lroundf(mm);
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(h.thrust_n > 0.6f && h.thrust_n < 1.8f);
        assert(fabsf(h.thrust_n-previous_thrust)<=.071f);
        previous_thrust=h.thrust_n;
    }
    puts("recorded obstacle knots: continuous slew-limited commands, no manual handback PASS");

    /* A car roof at 193 mm can remain for seconds and depart. The two surface
     * steps must not change aircraft height, thrust or stop automatic RC.
     * No accelerometer/barometer/other height input is provided. */
    position_hold_reset(&h);
    for(unsigned i=0;i<=180;++i) {
        uint64_t t=6000+i*20;MspClient m=ready_msp(t);Mtf02Sample s=sample(t,0,0);
        m.accel_valid=0;
        s.distance_mm=i<20 || i>=130?1000:193;
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(!h.landing_active && !h.range_fault);
        assert(fabsf(h.height_m-1.0f)<.001f && h.height_target_m==1.0f);
        assert(fabsf(h.thrust_n-FLIGHT_MASS_KG*9.81f)<.001f);
    }
    assert(h.vertical.terrain_changes==2 && h.mode==HOLD_TRACKING);
}

static void landing_plant_test(void)
{
    /* Independent motor lag, drag, contact and thrust error. ToF disappears
     * for 1.6 s, then returns during descent; there is no acceleration input.
     * The real controller must land and keep emitting a valid command. */
    for(int scenario=0;scenario<3;++scenario) {
        PositionHold h={0};float w[3];
        float z=1.0f,vz=0.0f,force=FLIGHT_MASS_KG*9.81f;
        float efficiency=1.0f-.04f*scenario, max_fall=0.0f;
        int landing_seen=0;
        for(unsigned i=0;i<1500;++i) {
            uint64_t t=20000+20*i;MspClient m=ready_msp(t);
            m.accel_valid=0;m.battery_volts=3.5f;
            Mtf02Sample s=sample(t,0,0);s.distance_mm=(int)lroundf(z*1000);
            if(i>=100 && i<180)s.range_quality=0;
            assert(!position_hold_step(&h,&s,t,&m,8,0,w));
            if(h.landing_active)landing_seen=1;
            if(landing_seen)assert(h.mode==HOLD_LANDING && h.target_vertical_speed_m_s<=0.0f);
            if(h.landed)assert(h.landing_active);
            force+=(efficiency*h.thrust_n-force)*.25f;
            vz+=(force/FLIGHT_MASS_KG-9.81f-.3f*vz)*.02f;
            z+=vz*.02f;
            if(z<.02f) {z=.02f;vz=0;}
            max_fall=fmaxf(max_fall,-vz);
            assert(isfinite(h.thrust_n) && h.thrust_n>=0 && z<1.08f);
        }
        printf("landing plant loss=%d%%: z=%.3f max_fall=%.3f landed=%d thrust=%.3f\n",
               scenario*4,z,max_fall,h.landed,h.thrust_n);
        assert(landing_seen && h.landed && h.thrust_n==0 && z==.02f);
        assert(max_fall<.65f);
    }

    /* A short close return, a frozen timestamp, or a stationary car roof at
     * 10 cm is not touchdown. A second request cannot restart the landing. */
    PositionHold h={0};float w[3];
    for(uint64_t t=60000;t<=66000;t+=20) {
        MspClient m=ready_msp(t);Mtf02Sample s=sample(t,0,0);
        if(t>=61000)s.distance_mm=100;
        if(t==64000)s.distance_mm=20;
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        if(t==60500)position_hold_request_landing(&h,t,"safety_landing");
        if(t==65000)position_hold_request_landing(&h,t,"second_fault");
        assert(!h.landed && h.thrust_n>.6f);
    }
    assert(h.landing_started_ms==60500);
    assert(!strcmp(h.landing_reason,"safety_landing"));
    for(uint64_t t=66020;t<=67800;t+=20) {
        MspClient m=ready_msp(t);Mtf02Sample s=sample(66000,0,0);s.distance_mm=20;
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(!h.landed); /* frozen near-ground timestamp is not contact */
    }
    position_hold_reset(&h);
    MspClient m=ready_msp(70000);Mtf02Sample s=sample(70000,0,0);
    assert(!position_hold_step(&h,&s,70000,&m,8,0,w));
    m=ready_msp(70020);m.roll_deg=35;s=sample(70020,0,0);
    assert(!position_hold_step(&h,&s,70020,&m,8,0,w));
    assert(h.landing_active && !strcmp(h.reason,"attitude_landing") && w[0]<0);
    position_hold_reset(&h);m=ready_msp(71000);s=sample(71000,0,0);
    assert(!position_hold_step(&h,&s,71000,&m,8,0,w));
    m=ready_msp(71300);s=sample(71300,0,0);
    assert(!position_hold_step(&h,&s,71300,&m,8,0,w));
    assert(h.landing_active && !strcmp(h.reason,"control_gap_landing"));
    puts("landing latch: no navigation resume or premature motor stop on a close roof/spike PASS");
}

static void gyro_window_test(void)
{
    uint64_t now=1040+POSITION_HOLD_FLOW_DELAY_MS;
    MspClient m=ready_msp(now);Mtf02Sample s=sample(now,-85,50);PositionHold h={0};float w[3];
    s.flow_delta_ms=20;m.gyro_history_count=5;
    for(int i=0;i<5;++i)m.gyro_history[i].time_ms=1000+10*i;
    m.gyro_history[2].rates[0]=.2f;m.gyro_history[2].rates[1]=.3f;
    m.gyro_history[3].rates[0]=.4f;m.gyro_history[3].rates[1]=.5f;
    m.gyro_history[4].rates[0]=m.rates_rad_s[0]=1;
    m.gyro_history[4].rates[1]=m.rates_rad_s[1]=2;
    s.flow_rate_x_rad_s=-.825f; /* trapezoids: (.3+.5+.5+2)/4 */
    assert(!position_hold_step(&h,&s,now,&m,2,0,w));
    assert(h.mode==HOLD_TRACKING && hypotf(h.velocity_north_m_s,h.velocity_east_m_s)<1e-5f);
    position_hold_reset(&h);s.received_ms=now+25;s.range_received_ms=now+25;
    assert(!position_hold_ready(&s,now+25,&m,2,0)); /* no long gyro extrapolation */
}

static void delayed_gyro_flow_test(void)
{
    /* Independent delayed pure-rotation input: angular rates vary linearly, so their
     * exact interval averages are the values at each interval midpoint.
     * Gyro feedback arrives 10 ms behind flow, at 100 Hz vs flow's 50 Hz.
     * Flow describes the interval ending 37 ms before reception. It must be
     * consumed immediately without inventing translation or waiting for gyro. */
    PositionHold h={0};HoldPrefilter pre={0};Mtf02Sample flow={0};float w[3];
    for (uint64_t now=2000;now<=2800;now+=10) {
        MspClient m=ready_msp(now);
        m.gyro_history_count=20;
        for(unsigned i=0;i<20;++i) {
            uint64_t t=now-200+i*10;
            m.gyro_history[i].time_ms=t;
            m.gyro_history[i].rates[0]=.002f*(t-1800);
            m.gyro_history[i].rates[1]=-.003f*(t-1800);
        }
        memcpy(m.rates_rad_s,m.gyro_history[19].rates,sizeof(m.rates_rad_s));
        if(now%20==0) {
            flow=sample(now,0,0);flow.flow_delta_ms=20;
            flow.flow_delta_us=20000;flow.received_us=now*1000;
            flow.flow_rate_x_rad_s=.003f*(now-POSITION_HOLD_FLOW_DELAY_MS-10-1800);
            flow.flow_rate_y_rad_s=-.002f*(now-POSITION_HOLD_FLOW_DELAY_MS-10-1800);
        }
        /* Independent ToF remains current between flow frames. */
        flow.range_received_ms=now;
        position_hold_prefilter_observe(&pre,&flow,now,&m,8,0);
        assert(!position_hold_step_prefiltered(&h,&pre,&flow,now,&m,8,0,w));
        assert(pre.flow_initialized && pre.last_flow_ms==now-now%20);
        assert(hypotf(pre.velocity_north_m_s,pre.velocity_east_m_s)<1e-5f);
        assert(pre.flow_pair_rejected==0);
        if(now>=2320) {
            assert(h.mode==HOLD_TRACKING && !h.horizontal_latched);
            assert(hypotf(h.position_north_m,h.position_east_m)<1e-5f);
            assert(hypotf(h.velocity_north_m_s,h.velocity_east_m_s)<1e-5f);
            assert(h.flow_used_ms==pre.last_flow_ms);
        }
        assert(fabsf(h.height_m-1)<1e-5f);
    }
    printf("delayed gyro/flow: %d ms past interval, immediate 50 Hz flow, zero false translation PASS\n",
           POSITION_HOLD_FLOW_DELAY_MS);
}

static void imperfect_plant_test(void)
{
    /* Independent small-angle dynamics, 60ms motor response, changing motor
     * effectiveness, constant horizontal disturbance, configured CW270_DEG_FLIP
     * (enum 8: X'=-Y, Y'=-X) axes. Deliberately not the controller's model. */
    assert(MTF02_CONFIGURED_ALIGNMENT == 8u);
    for(int scenario=-2;scenario<4;++scenario) for(int heading=0;heading<360;heading+=90) {
        PositionHold h={0};float w[3],z=.8f,vz=0,force=FLIGHT_MASS_KG*9.81f;
        float x=0,y=0,vx=.2f,vy=-.15f,r=0,p=0,wx=0,wy=0,minz=z;
        for(unsigned step=0;step<1500;++step) {
            uint64_t t=10000+step*20;MspClient m=ready_msp(t);
            m.roll_deg=r*57.2957795f;m.pitch_deg=p*57.2957795f;m.battery_volts=3.5f;
            m.yaw_deg=heading;
            m.accel_up_m_s2=force*cosf(r)*cosf(p)/FLIGHT_MASS_KG-9.81f;
            m.rates_rad_s[0]=wx;m.rates_rad_s[1]=wy;
            Mtf02Sample s=sample(t,0,0);s.distance_mm=(int)(z/(cosf(r)*cosf(p))*1000);
            /* CW270_DEG_FLIP (enum 8): sensor_x=-rawY, sensor_y=-rawX.
             * body_forward = -(sensor_y - wy)*z => rawX = vx_body/z - wy
             * body_left    =  (sensor_x - wx)*z => rawY = -(v_left/z + wx) = v_right/z - wx */
            float cy=cosf(heading*.01745329252f),sy=sinf(heading*.01745329252f);
            float v_fwd=cy*vx+sy*vy, v_right=-sy*vx+cy*vy;
            s.flow_rate_x_rad_s=v_fwd/z-wy;
            s.flow_rate_y_rad_s=v_right/z-wx;
            assert(!position_hold_step(&h,&s,t,&m,MTF02_CONFIGURED_ALIGNMENT,0,w));
            assert(h.mode==HOLD_TRACKING && fabsf(h.vertical_integral)<=4.001f);
            wx+=(w[0]-wx)*.25f;wy+=(w[1]-wy)*.25f;r+=wx*.02f;p+=wy*.02f;
            float effectiveness=step<150?1.0f:1.0f-scenario*.08f;
            force+=(h.thrust_n*effectiveness-force)*.25f;
            vz+=(force*cosf(r)*cosf(p)/FLIGHT_MASS_KG-9.81f)*.02f;
            vx+=(9.81f*(cy*p-sy*r)+.08f)*.02f;vy+=(9.81f*(sy*p+cy*r)-.06f)*.02f;
            z+=vz*.02f;x+=vx*.02f;y+=vy*.02f;minz=fminf(z,minz);
            if(!(z>.35f && z<1.1f && fabsf(r)<.18f && fabsf(p)<.18f))
                fprintf(stderr,"plant failure scenario=%d step=%u z=%f vz=%f r=%f p=%f thrust=%f bias=%f\n",
                        scenario,step,z,vz,r,p,h.thrust_n,h.vertical_integral);
            assert(z>.35f && z<1.1f && fabsf(r)<.18f && fabsf(p)<.18f);
        }
        printf("plant loss=%d%% heading=%d min_height=%.3f final_height=%.3f xy=%.3f bias=%.3f\n",
               scenario*8,heading,minz,z,hypotf(x,y),h.vertical_integral);
        assert(fabsf(z-.8f)<.04f && fabsf(vz)<.04f && hypotf(x,y)<.15f);
    }
}

static void real_flight_anomaly_replay_test(void)
{
    /* Flight 5 spike sequence (932->1096->981->956->1210->1139->993->956 mm)
     * and Flight 7 occlusion (824->116->114->331->885 mm): must NEVER ramp
     * thrust to zero, and must return to HOLD_TRACKING on recovery. */
    static const int f5_mm[] = {
        944,954,950,931,932,1096,981,956,956,1210,1139,993,956,950,948
    };
    PositionHold h={0};float w[3];
    for(unsigned i=0;i<sizeof(f5_mm)/sizeof(f5_mm[0]);++i) {
        uint64_t t=1000+i*20;MspClient m=ready_msp(t);
        Mtf02Sample s=sample(t,0,0);s.distance_mm=f5_mm[i];
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(h.thrust_n>0.9f && !h.range_fault);
    }
    assert(h.mode==HOLD_TRACKING);

    position_hold_reset(&h);
    static const int f7_mm[] = {
        824,824,824,116,115,114,114,331,342,885,882,880
    };
    for(unsigned i=0;i<sizeof(f7_mm)/sizeof(f7_mm[0]);++i) {
        uint64_t t=2000+i*20;MspClient m=ready_msp(t);
        Mtf02Sample s=sample(t,0,0);s.distance_mm=f7_mm[i];
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        assert(h.thrust_n>0.85f && !h.range_fault);
    }
    assert(h.mode==HOLD_TRACKING && h.vertical.terrain_changes==0);

    /* Prefilter entry: sub-threshold flow quality (45 < 65) gives explicit
     * flow_not_ready_at_entry, then upgrades to HOLD_TRACKING once flow stays
     * >=65 (e.g. 72 on indoor floor) for 300 ms; hover bias carries over. */
    HoldPrefilter pre={0};
    position_hold_reset(&h);
    for(uint64_t t=3000;t<=3300;t+=20) {
        MspClient m=ready_msp(t);Mtf02Sample s=sample(t,0,0);
        s.flow_quality=(t<3200)?45:72;s.flow_delta_ms=20;
        position_hold_prefilter_observe(&pre,&s,t,&m,8,0);
    }
    MspClient m=ready_msp(3300);Mtf02Sample s=sample(3300,0,0);
    s.flow_quality=72;s.flow_delta_ms=20;
    assert(!position_hold_step_prefiltered(&h,&pre,&s,3300,&m,8,0,w));
    assert(h.mode==HOLD_ALTITUDE_ONLY && !strcmp(h.reason,"flow_not_ready_at_entry"));
    for(uint64_t t=3320;t<=3520;t+=20) {
        m=ready_msp(t);s=sample(t,0,0);s.flow_quality=72;s.flow_delta_ms=20;
        position_hold_prefilter_observe(&pre,&s,t,&m,8,0);
        assert(!position_hold_step_prefiltered(&h,&pre,&s,t,&m,8,0,w));
    }
    assert(h.mode==HOLD_TRACKING && !strcmp(h.reason,"none"));

    /* v3 Flight #1/#2 smoking-gun regression:
     * 1) Hovering at constant 993 mm with +0.45 m/s^2 vibration offset must NOT
     *    wind vertical_integral negative or starve thrust.
     * 2) Closed-loop plant with severe high-throttle MEMS clipping (acc_up = -9.2 m/s^2
     *    whenever thrust_n > 1.30 N) and a -0.45 m/s downward drop must arrest the
     *    drop AND settle back to target height without climbing into the ceiling! */
    position_hold_reset(&h);
    for(unsigned i=0;i<150;++i) {
        uint64_t t=5000+i*20;m=ready_msp(t);m.battery_volts=3.66f;
        m.accel_up_m_s2=0.45f; /* v3 Flight #2 positive vibration offset */
        s=sample(t,0,0);s.distance_mm=993;
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
    }
    assert(fabsf(h.vertical_speed_m_s)<1e-4f && fabsf(h.vertical_integral)<0.01f);
    assert(fabsf(h.thrust_n-FLIGHT_MASS_KG*9.81f)<0.01f);

    position_hold_reset(&h);
    float z=0.941f,vz=0.0f,force=FLIGHT_MASS_KG*9.81f,max_z=z,min_z=z;
    for(unsigned i=0;i<300;++i) {
        uint64_t t=10000+i*20;m=ready_msp(t);
        m.battery_volts=force>1.35f?3.15f:3.65f;
        m.accel_up_m_s2=force>1.30f?-9.20f:0.42f; /* severe clipping at high RPM */
        if(i%5==0)m.accel_valid=0;
        s=sample(t,0,0);s.distance_mm=(int)(z*1000.0f+0.5f);
        assert(!position_hold_step(&h,&s,t,&m,8,0,w));
        if(i==25)vz=-0.45f; /* external downward drop like Flight #1/#2 */
        force+=(h.thrust_n-force)*0.25f;
        vz+=(force/FLIGHT_MASS_KG-9.81f)*0.02f;
        z+=vz*0.02f;
        if(z>max_z)max_z=z;
        if(z<min_z)min_z=z;
    }
    printf("v3 vibration-clipping replay: min_z=%.3f max_z=%.3f final_z=%.3f final_vz=%.4f\n",
           min_z,max_z,z,vz);
    assert(min_z>0.72f && max_z<1.05f && fabsf(z-0.941f)<0.02f && fabsf(vz)<0.02f);

    /* v4 Flight (Boot 8624ef42) horizontal drift regression:
     * Pre-entry LEVEL_RECOVERY followed by POSITION_HOLD on the SAME persistent
     * FlightSafety struct (yaw=58 deg, entry tilt +11.6/-12.7 deg, initial SE
     * drift (-0.35, +0.45) m/s + constant 0.30 m/s^2 (~1.8 deg) CG trim offset):
     * safety layer must pass active braking roll/pitch rates (rc[0]<1430) and
     * horizontal trim integrator must eliminate steady-state drift (<3 cm). */
    FlightSafety persistent_safety={0};
    position_hold_reset(&h);
    {
        uint64_t t0=15892;
        m=ready_msp(t0);m.roll_deg=11.6f;m.pitch_deg=-12.7f;m.yaw_deg=58.0f;m.battery_volts=3.6f;
        m.rc_expo=80;m.deadband=2;
        for(int a=0;a<3;++a)m.rates[a]=70;
        float g[3],uv[2]={0},wait_act[4]={-1,0,0,0},safe_act[4];
        flight_gravity(m.roll_deg,m.pitch_deg,g);
        assert(!flight_safety_apply(&persistent_safety,t0,g,m.rates_rad_s,uv,0,
                                    FLIGHT_SAFETY_LEVEL_RECOVERY,wait_act,safe_act));
        float x=0.0f,y=0.0f,vx=-0.35f,vy=0.45f;
        float r=11.6f*0.01745329252f,p=-12.7f*0.01745329252f,wx=0.0f,wy=0.0f;
        z=0.965f;vz=0.0f;force=FLIGHT_MASS_KG*9.81f;
        unsigned min_roll_rc=1500;
        for(unsigned step=0;step<750;++step) {
            uint64_t t=15912+step*20;
            m=ready_msp(t);m.roll_deg=r*57.2957795f;m.pitch_deg=p*57.2957795f;
            m.yaw_deg=58.0f;m.battery_volts=3.4f;m.rc_expo=80;m.deadband=2;
            for(int a=0;a<3;++a)m.rates[a]=70;
            m.rates_rad_s[0]=wx;m.rates_rad_s[1]=wy;
            s=sample(t,0,0);s.distance_mm=(int)(z/(cosf(r)*cosf(p))*1000.0f+0.5f);
            float cy=cosf(58.0f*0.01745329252f),sy=sinf(58.0f*0.01745329252f);
            float v_fwd=cy*vx+sy*vy,v_right=-sy*vx+cy*vy;
            s.flow_rate_x_rad_s=v_fwd/z-wy;
            s.flow_rate_y_rad_s=v_right/z-wx;
            assert(!position_hold_step(&h,&s,t,&m,8,0,w));
            float hold_act[4]={2.0f*h.thrust_n/FLIGHT_MAX_THRUST_N-1.0f,
                               w[0]/FLIGHT_MAX_RATE_RAD_S,w[1]/FLIGHT_MAX_RATE_RAD_S,
                               w[2]/FLIGHT_MAX_RATE_RAD_S};
            float applied[4];uint16_t rc[4];
            flight_gravity(m.roll_deg,m.pitch_deg,g);
            assert(!flight_safety_apply(&persistent_safety,t,g,m.rates_rad_s,uv,0,
                                        FLIGHT_SAFETY_POSITION_HOLD,hold_act,safe_act));
            assert(!flight_map_action(&m,safe_act,rc,applied));
            if(rc[0]<min_roll_rc)min_roll_rc=rc[0];
            float cmd_wx=applied[1]*FLIGHT_MAX_RATE_RAD_S;
            float cmd_wy=applied[2]*FLIGHT_MAX_RATE_RAD_S;
            wx+=(cmd_wx-wx)*0.30f;wy+=(cmd_wy-wy)*0.30f;
            r+=wx*0.02f;p+=wy*0.02f;
            force+=(h.thrust_n-force)*0.25f;
            vz+=(force*cosf(r)*cosf(p)/FLIGHT_MASS_KG-9.81f)*0.02f;
            vx+=(9.81f*(cy*p-sy*r)-0.20f)*0.02f;
            vy+=(9.81f*(sy*p+cy*r)+0.22f)*0.02f;
            z+=vz*0.02f;x+=vx*0.02f;y+=vy*0.02f;
        }
        printf("v4 drift-fix replay: min_roll_rc=%u final_xy=%.4f hold_pos=%.4f final_v=%.4f z=%.4f trim=(%.3f,%.3f)\n",
               min_roll_rc,hypotf(x,y),hypotf(h.position_north_m,h.position_east_m),
               hypotf(vx,vy),z,h.integral_north_m_s2,h.integral_east_m_s2);
        fflush(stdout);
        assert(min_roll_rc<1380 && hypotf(x,y)<0.065f &&
               hypotf(h.position_north_m,h.position_east_m)<0.035f &&
               hypotf(vx,vy)<0.025f && fabsf(z-0.965f)<0.01f);
    }
}

int main(void)
{
    degradation_tests();height_confidence_test();landing_plant_test();gyro_window_test();delayed_gyro_flow_test();
    imperfect_plant_test();real_flight_anomaly_replay_test();
    PositionHold hold={0};
    MspClient m=ready_msp(1000);
    Mtf02Sample s=sample(1000,0,0);
    float rates[3];
    assert(!position_hold_step(&hold,&s,1000,&m,5,0,rates));
    assert(hold.active && fabsf(rates[0])<1e-6f && fabsf(rates[1])<1e-6f);

    m=ready_msp(1020);s=sample(1020,0,-100);
    assert(!position_hold_step(&hold,&s,1020,&m,5,0,rates));
    assert(hold.velocity_north_m_s>0.24f && hold.position_north_m>0.002f);
    assert(rates[1]<0);

    position_hold_reset(&hold);
    m=ready_msp(2000);m.rates_rad_s[0]=1.0f;m.rates_rad_s[1]=2.0f;
    s=sample(2000,-100,200);
    assert(!position_hold_step(&hold,&s,2000,&m,5,0,rates));
    assert(fabsf(hold.velocity_north_m_s)<1e-6f && fabsf(hold.velocity_east_m_s)<1e-6f);
    assert(rates[0]<0 && rates[1]<0);
    position_hold_reset(&hold);
    s=sample(2000,-200,-100);
    assert(!position_hold_step(&hold,&s,2000,&m,5,90,rates));
    assert(fabsf(hold.velocity_north_m_s)<1e-5f && fabsf(hold.velocity_east_m_s)<1e-5f);

    /* Imported FC alignment 2 (CW90): aligned sensor X=raw Y and
     * aligned sensor Y=-raw X. A pure gyro rotation must cancel exactly. */
    position_hold_reset(&hold);
    m=ready_msp(2050);m.rates_rad_s[0]=0.1f;m.rates_rad_s[1]=0.2f;
    s=sample(2050,-20,10);
    assert(!position_hold_step(&hold,&s,2050,&m,2,0,rates));
    assert(fabsf(hold.velocity_north_m_s)<1e-5f && fabsf(hold.velocity_east_m_s)<1e-5f);

    position_hold_reset(&hold);
    m=ready_msp(2101);s=sample(2000,0,0);
    assert(position_hold_step(&hold,&s,2101,&m,5,0,rates));
    s=sample(2101,0,0);s.flow_quality=20;
    assert(!position_hold_step(&hold,&s,2101,&m,5,0,rates));
    assert(hold.mode==HOLD_ALTITUDE_ONLY); /* independent height entry */
    position_hold_reset(&hold);
    s=sample(2101,0,0);s.distance_mm=50;
    assert(position_hold_step(&hold,&s,2101,&m,5,0,rates));
    s=sample(2101,0,0);s.distance_mm=-1;
    assert(position_hold_step(&hold,&s,2101,&m,5,0,rates));
    s=sample(2101,0,0);s.range_quality=0;
    assert(position_hold_step(&hold,&s,2101,&m,5,0,rates));
    s=sample(2101,0,0);s.range_received_ms=2000;
    assert(position_hold_step(&hold,&s,2101,&m,5,0,rates));
    s=sample(2101,0,0);s.flow_rate_x_rad_s=NAN;
    assert(!position_hold_step(&hold,&s,2101,&m,5,0,rates));
    assert(hold.mode==HOLD_ALTITUDE_ONLY);

    position_hold_reset(&hold);
    m=ready_msp(3000);m.yaw_deg=90;
    s=sample(3000,0,0);
    assert(!position_hold_step(&hold,&s,3000,&m,5,0,rates));
    m=ready_msp(3020);m.yaw_deg=90;
    s=sample(3020,0,-100);
    assert(!position_hold_step(&hold,&s,3020,&m,5,0,rates));
    assert(hold.position_east_m>0.002f && rates[1]<0);

    position_hold_reset(&hold);m=ready_msp(4000);s=sample(4000,0,0);
    assert(!position_hold_step(&hold,&s,4000,&m,5,0,rates));
    assert(fabsf(hold.height_target_m-1)<1e-6f);
    assert(fabsf(hold.thrust_n-FLIGHT_MASS_KG*9.81f)<1e-5f);
    m=ready_msp(4020);s=sample(4020,0,0);s.distance_mm=1020;m.yaw_deg=10;
    assert(!position_hold_step(&hold,&s,4020,&m,5,0,rates));
    assert(hold.thrust_n<FLIGHT_MASS_KG*9.81f && rates[2]>0);
    float vz=hold.vertical_speed_m_s,integral=hold.vertical_integral;
    assert(!position_hold_step(&hold,&s,4021,&m,5,0,rates));
    assert(fabsf(hold.vertical_speed_m_s-vz)<1e-3f && hold.vertical_integral==integral);
    s=sample(4040,0,0);s.distance_mm=1500;m=ready_msp(4040);
    assert(!position_hold_step(&hold,&s,4040,&m,5,0,rates)); /* surface jump */
    assert(hold.mode==HOLD_HEIGHT_PREDICTING && !strcmp(hold.reason,"terrain_candidate"));
    position_hold_reset(&hold);s=sample(5000,0,0);m=ready_msp(5000);m.roll_deg=20;
    assert(!position_hold_step(&hold,&s,5000,&m,5,0,rates));
    assert(fabsf(hold.height_m-cosf(20*0.01745329252f))<1e-6f);
    assert(hold.thrust_n>FLIGHT_MASS_KG*9.81f);

    HoldSwitch sw={0};
    assert(!position_hold_select(&sw,1000,1,0,0,1,0));
    assert(!position_hold_select(&sw,1299,1,0,0,1,0));
    assert(position_hold_select(&sw,1300,1,0,0,1,0)==1); /* never saw a target */
    assert(position_hold_select(&sw,1400,1,1,0,1,1)==1); /* transient target */
    assert(!position_hold_select(&sw,1600,1,1,1,1,1)); /* stable -> vision */
    assert(!position_hold_select(&sw,2000,1,0,0,1,0));
    assert(position_hold_select(&sw,2300,1,0,0,1,0)==1);
    assert(position_hold_select(&sw,2400,1,0,0,0,1)==1); /* controller handles degradation */
    sw.failed=1; /* hard command failure is still latched */
    assert(position_hold_select(&sw,2500,1,0,0,1,0)==-1); /* no re-lock at drifted point */
    assert(!position_hold_select(&sw,2600,0,0,0,1,0)); /* manual/disarm/failsafe */
    assert(!position_hold_select(&sw,2700,1,0,0,0,0));
    assert(!position_hold_select(&sw,3000,1,0,0,0,0));
    assert(!position_hold_select(&sw,3100,1,0,0,1,0));
    assert(position_hold_select(&sw,3400,1,0,0,1,0)==1);

    /* Small-angle plant independent of controller implementation. Start with
     * forward/right drift and disturb height after the reference is locked. */
    position_hold_reset(&hold);
    float x=0,y=0,z=1,vx=.25f,vy=.2f,vzplant=0,r=0,p=0,wx=0,wy=0;
    for(unsigned step=0;step<600;++step) {
        uint64_t now=10000+step*20;
        m=ready_msp(now);m.roll_deg=r*57.2957795f;m.pitch_deg=p*57.2957795f;
        m.accel_up_m_s2=step?hold.thrust_n*cosf(r)*cosf(p)/FLIGHT_MASS_KG-9.81f:0;
        if(step==101)m.accel_up_m_s2+=15; /* measured impulse from the disturbance */
        m.rates_rad_s[0]=wx;m.rates_rad_s[1]=wy;
        s=sample(now,0,0);s.distance_mm=(int)(z/(cosf(r)*cosf(p))*1000);
        s.flow_rate_x_rad_s=vy/z-wx;s.flow_rate_y_rad_s=-vx/z+wy;
        assert(!position_hold_step(&hold,&s,now,&m,5,0,rates));
        wx=rates[0];wy=rates[1];r+=wx*.02f;p+=wy*.02f;
        vx+=9.81f*p*.02f;vy+=9.81f*r*.02f;
        vzplant+=(hold.thrust_n*cosf(r)*cosf(p)/FLIGHT_MASS_KG-9.81f)*.02f;
        x+=vx*.02f;y+=vy*.02f;z+=vzplant*.02f;
        if(step==100)vzplant+=.3f;
        assert(fabsf(r)<.2f && fabsf(p)<.2f && z>.7f && z<1.3f);
    }
    assert(hypotf(x,y)<.08f && hypotf(vx,vy)<.05f && fabsf(z-1)<.05f);
    puts("position hold: physical directions, rotated gyro cancellation, NEU/yaw, height PID, transitions, faults and 12s plant PASS");
    return 0;
}
