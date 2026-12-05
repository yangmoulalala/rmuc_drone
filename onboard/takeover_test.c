#include "control_guard.h"
#include "flight_control.h"
#include "flight_safety.h"
#include "position_hold.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static MspClient feedback(uint64_t now)
{
    MspClient m={0};
    memcpy(m.fc_variant,"BTFL",5);
    m.fc_major=26;m.fc_minor=6;m.fc_patch=2;m.api_major=1;m.api_minor=48;
    m.attitude_valid=m.imu_valid=m.snapshot_supported=m.bf_custom_snapshot=1;
    m.last_attitude_ms=m.last_imu_ms=m.last_snapshot_ms=m.last_modes_ms=now;
    m.box_count=2;m.box_ids[0]=0;m.box_ids[1]=50;m.active_modes[0]=3;m.active_modes_length=1;
    m.tuning_valid=m.deadband_valid=m.bf_rx_valid=m.battery_valid=1;
    m.last_tuning_ms=m.last_deadband_ms=m.last_bf_rx_ms=m.last_battery_ms=now;
    m.bf_midrc=1500;m.bf_rates_type=3;m.bf_throttle_limit_percent=100;
    m.bf_thr_mid=m.bf_thr_hover=50;m.battery_cells=1;m.battery_volts=3.5f;
    for(int a=0;a<3;++a){m.bf_rc_rates[a]=7;m.rates[a]=67;m.bf_rate_limit[a]=1998;}
    return m;
}

static void delayed_startup_test(void)
{
    /* Startup snapshot absent; later telemetry first appears while armed,
     * then while disarmed with takeover on. Neither may enable output.
     * Only an observed healthy disarmed/manual interval may prepare it. */
    int enabled=0;uint64_t ready_at=0;unsigned sends=0;
    HoldSwitch sw={0};PositionHold hold={0};HoldPrefilter pre={0};
    FlightSafety safety={0};ControlHandoff handoff={0};
    for(uint64_t now=1000;now<=3800;now+=20) {
        MspClient m=feedback(now);
        m.rc_count=m.rc_map_count=8;m.last_rc_ms=now;
        const uint8_t map[8]={0,1,3,2,4,5,6,7};memcpy(m.rc_map,map,sizeof(map));
        m.snapshot_count=1;
        if(now<1600) {m.bf_custom_snapshot=0;m.snapshot_count=0;m.attitude_valid=m.imu_valid=0;}
        m.active_modes[0]=now<2200?3:now<2600?2:now<2800?0:now<3000?1:3;
        if(!enabled && control_output_recoverable(&m,now)) {enabled=1;ready_at=now;}
        assert(enabled==(now>=2600));
        int eligible=enabled && !control_block_reason(&m,5,now,1);
        Mtf02Sample sample={.valid=1,.received_ms=now,.range_received_ms=now,
            .distance_mm=1000,.range_quality=255,.flow_quality=110,.flow_delta_ms=20};
        position_hold_prefilter_observe(&pre,&sample,now,&m,8,0);
        int request=position_hold_select(&sw,now,eligible,0,0,
            position_hold_height_ready(&sample,now,&m),hold.active);
        int valid=0;
        if(eligible && request==1) {
            float w[3],g[3],action[4],safe[4],applied[4];uint16_t rc[4];
            assert(!position_hold_step_prefiltered(&hold,&pre,&sample,now,&m,8,0,w));
            action[0]=2*hold.thrust_n/FLIGHT_MAX_THRUST_N-1;
            for(int a=0;a<3;++a)action[a+1]=w[a]/FLIGHT_MAX_RATE_RAD_S;
            flight_gravity(m.roll_deg,m.pitch_deg,g);
            assert(!flight_safety_apply(&safety,now,g,m.rates_rad_s,(float[2]){0},0,
                                       FLIGHT_SAFETY_POSITION_HOLD,action,safe));
            assert(!flight_map_action(&m,safe,rc,applied));
            assert(rc[3]>1400);valid=1;
        }
        if(control_handoff_allow(&handoff,valid)) {++sends;handoff.commanded=1;}
        if(now<3300)assert(!sends && !handoff.released);
    }
    assert(ready_at==2600 && sends>10 && hold.active);

    MspClient m=feedback(5000);
    m.active_modes[0]=0;m.snapshot_count=1;m.rc_count=m.rc_map_count=8;m.last_rc_ms=5000;
    for(unsigned i=0;i<8;++i)m.rc_map[i]=i;
    assert(control_output_recoverable(&m,5000));
    m.last_snapshot_ms=4900;assert(!control_output_recoverable(&m,5000));m.last_snapshot_ms=5000;
    m.last_rc_ms=3000;assert(!control_output_recoverable(&m,5000));m.last_rc_ms=5000;
    m.rc_map[3]=2;assert(!control_output_recoverable(&m,5000));m.rc_map[3]=3;
    m.last_modes_ms=4000;assert(!control_output_recoverable(&m,5000));m.last_modes_ms=5000;
    m.box_ids[0]=99;assert(!control_output_recoverable(&m,5000));m.box_ids[0]=0;
    m.arming_disabled_flags=4;assert(!control_output_recoverable(&m,5000));
    puts("late startup PASS: no enable while armed/takeover; disarmed/manual recovery then mapped hold; stale/incomplete feedback rejected");
}

static void low_quality_hover_test(void)
{
    /* Fresh ToF with rejected flow must keep hover output for a prolonged gap.
     * Cover no initial flow, loss after tracking, short recovery, a brief good
     * burst below qualification, and invalid flow with fresh range. */
    for(unsigned scenario=0;scenario<5;++scenario) {
        PositionHold hold={0};HoldPrefilter pre={0};FlightSafety safety={0};ControlHandoff handoff={0};
        unsigned sends=0;
        for(uint64_t now=1000;now<=14000;now+=20) {
            MspClient m=feedback(now);float w[3],g[3],action[4],safe[4],applied[4];uint16_t rc[4];
            m.roll_deg=2.0f;m.yaw_deg=now<1200?3.0f:6.0f;
            int low=scenario==0?now<13200:
                    scenario==1?(now>=2020 && now<13200):
                    scenario==2?(now>=2020 && now<2400):
                    scenario==3?(now<13200 && !(now>=1400 && now<1600)):
                    now<13200;
            Mtf02Sample s={.valid=!(scenario==4 && low),.received_ms=now,.range_received_ms=now,
                .distance_mm=1000,.range_quality=255,.flow_quality=low?36:120,.flow_delta_ms=20,
                .flow_rate_x_rad_s=low?100.0f:0.0f};
            assert(position_hold_height_ready(&s,now,&m));
            position_hold_prefilter_observe(&pre,&s,now,&m,8,0);
            assert(!position_hold_step_prefiltered(&hold,&pre,&s,now,&m,8,0,w));
            assert(hold.active && !hold.landing_active && !hold.range_fault && !hold.landed);
            assert(fabsf(hold.height_target_m-hold.height_m)<.001f);
            assert(fabsf(hold.target_vertical_speed_m_s)<.001f);
            assert(hypotf(hold.velocity_north_m_s,hold.velocity_east_m_s)<.001f);
            if(low && now>=3000) {
                assert(hold.horizontal_mode==HOLD_HORIZONTAL_LEVEL);
                assert(fabsf(hold.target_tilt_rad[0])+fabsf(hold.target_tilt_rad[1])<.001f);
                /* FC heading and body gyro Z have opposite signs. */
                assert(w[0]<0 && w[2]>0);
            }
            if(now==12000 && scenario!=2) {
                assert(hold.horizontal_unavailable_since_ms &&
                       now-hold.horizontal_unavailable_since_ms>=9000);
            }
            flight_gravity(m.roll_deg,m.pitch_deg,g);
            action[0]=2*hold.thrust_n/FLIGHT_MAX_THRUST_N-1;
            for(int a=0;a<3;++a)action[a+1]=w[a]/FLIGHT_MAX_RATE_RAD_S;
            assert(!flight_safety_apply(&safety,now,g,m.rates_rad_s,(float[2]){0},0,
                                       FLIGHT_SAFETY_POSITION_HOLD,action,safe));
            assert(!flight_map_action(&m,safe,rc,applied));
            assert(control_handoff_allow(&handoff,1));handoff.commanded=1;
            assert(!handoff.released && rc[3]>1400);++sends;
        }
        assert(sends>600 && hold.horizontal_unavailable_since_ms==0);
        /* After flow recovery and >=500 ms settled velocity braking, non-landing
         * hover safely re-anchors at the current spot in HOLD_HORIZONTAL_POSITION. */
        assert(hold.horizontal_mode==HOLD_HORIZONTAL_POSITION);
    }
    puts("low-quality hover PASS: prolonged rejected/invalid flow keeps height/yaw/level output; qualified recovery, no descent or handback");
}

int main(void)
{
    delayed_startup_test();
    low_quality_hover_test();
    /* Reproduce 123..226 ms old images with a visible target. The real visual
     * alignment must reject them, while a moving flow/range hold must enter,
     * retain its original reference, and issue thrust through the real mapper. */
    HoldSwitch sw={0};PositionHold hold={0};HoldPrefilter pre={0};
    FlightAlignment alignment={0};FlightSafety safety={0};ControlHandoff handoff={0};
    for(unsigned step=0;step<104;++step) {
        uint64_t now=1000+20*step;
        MspClient m=feedback(now);
        Mtf02Sample s={.valid=1,.received_ms=now,.range_received_ms=now,
            .distance_mm=1000,.range_quality=255,.flow_quality=110,
            .flow_delta_ms=20,.flow_rate_x_rad_s=.10f};
        float uv[2]={.2f,.1f},g[3],aligned[2],w[3],action[4],safe[4],applied[4];
        uint16_t rc[4];
        unsigned age=123+step%104;
        assert(flight_align(&alignment,&m,now,now-age,uv,g,aligned));
        assert(control_visual_block_reason(0,1,0,0));
        assert(!control_block_reason(&m,5,now,1));
        assert(!flight_mapping_block_reason(&m,now));
        position_hold_prefilter_observe(&pre,&s,now,&m,8,0);
        int ready=position_hold_height_ready(&s,now,&m);
        /* A stale visible target is absent for switching purposes. */
        int request=position_hold_select(&sw,now,1,0,0,ready,hold.active);
        if(!request)continue;
        assert(!position_hold_step_prefiltered(&hold,&pre,&s,now,&m,8,0,w));
        assert(hold.active && fabsf(hold.height_target_m-1)<.001f);
        flight_gravity(m.roll_deg,m.pitch_deg,g);
        const float no_target[2]={0,0};
        action[0]=2*hold.thrust_n/FLIGHT_MAX_THRUST_N-1;
        for(int a=0;a<3;++a)action[a+1]=w[a]/FLIGHT_MAX_RATE_RAD_S;
        assert(!flight_safety_apply(&safety,now,g,m.rates_rad_s,no_target,0,
                                   FLIGHT_SAFETY_POSITION_HOLD,action,safe));
        assert(!flight_map_action(&m,safe,rc,applied));
        assert(rc[3]>1400);
        assert(control_handoff_allow(&handoff,1));handoff.commanded=1;
    }
    assert(hold.active && fabsf(hold.position_east_m)+fabsf(hold.position_north_m)>.05f);
    /* A sustained new surface and its departure retain automatic control. */
    unsigned sends=0;
    for(uint64_t now=3080;now<=3880;now+=20) {
        MspClient m=feedback(now);
        Mtf02Sample s={.valid=1,.received_ms=now,.range_received_ms=now,
            .distance_mm=now<3500?600:1000,.range_quality=255,.flow_quality=110,
            .flow_delta_ms=20};
        int request=position_hold_select(&sw,now,1,0,0,1,hold.active);
        int valid=request==1 && !position_hold_step_prefiltered(&hold,&pre,&s,now,&m,8,0,(float[3]){0});
        assert(valid && control_handoff_allow(&handoff,valid));
        assert(!hold.landing_active && !handoff.released);
        ++sends;
    }
    assert(sends==41 && hold.vertical.terrain_changes==2);
    /* Truly absent ToF transitions into latched landing through the real
     * safety/RC mapping. Successful sends must continue after the deadline. */
    for(uint64_t now=3900;now<=5500;now+=20) {
        MspClient m=feedback(now);float w[3],g[3],action[4],safe[4],applied[4];uint16_t rc[4];
        Mtf02Sample s={.valid=1,.received_ms=now,.range_received_ms=now,
            .distance_mm=1000,.range_quality=0,.flow_quality=110,.flow_delta_ms=20};
        assert(!position_hold_step_prefiltered(&hold,&pre,&s,now,&m,8,0,w));
        flight_gravity(m.roll_deg,m.pitch_deg,g);
        action[0]=2*hold.thrust_n/FLIGHT_MAX_THRUST_N-1;
        for(int a=0;a<3;++a)action[a+1]=w[a]/FLIGHT_MAX_RATE_RAD_S;
        assert(!flight_safety_apply(&safety,now,g,m.rates_rad_s,(float[2]){0},0,
                                   FLIGHT_SAFETY_POSITION_HOLD,action,safe));
        assert(!flight_map_action(&m,safe,rc,applied));
        assert(control_handoff_allow(&handoff,1) && !handoff.released);
        assert(rc[3]>1400);
        ++sends;
    }
    assert(hold.range_fault && hold.landing_active && !sw.failed && !handoff.released);
    unsigned final_throttle=2000;
    for(uint64_t now=5520;now<=11520;now+=20) {
        MspClient m=feedback(now);float w[3],g[3],action[4],safe[4],applied[4];uint16_t rc[4];
        Mtf02Sample s={.valid=1,.received_ms=now,.range_received_ms=now,
            .distance_mm=20,.range_quality=255,.flow_quality=110,.flow_delta_ms=20};
        assert(!position_hold_step_prefiltered(&hold,&pre,&s,now,&m,8,0,w));
        flight_gravity(m.roll_deg,m.pitch_deg,g);
        action[0]=2*hold.thrust_n/FLIGHT_MAX_THRUST_N-1;
        for(int a=0;a<3;++a)action[a+1]=w[a]/FLIGHT_MAX_RATE_RAD_S;
        assert(!flight_safety_apply(&safety,now,g,m.rates_rad_s,(float[2]){0},0,
                                   FLIGHT_SAFETY_POSITION_HOLD,action,safe));
        assert(!flight_map_action(&m,safe,rc,applied));
        assert(control_handoff_allow(&handoff,1) && !handoff.released);
        final_throttle=rc[3];
    }
    assert(hold.landed && final_throttle==1000 && !handoff.released);

    /* Fault before first successful command may recover; fault after a send
     * releases and cannot silently resume until the operator resets session. */
    ControlHandoff startup={0};
    assert(!control_handoff_allow(&startup,0));assert(!startup.released);
    assert(control_handoff_allow(&startup,1));
    assert(!control_handoff_allow(&handoff,0) && handoff.released);
    for(int i=0;i<20;++i)assert(!control_handoff_allow(&handoff,1));
    memset(&handoff,0,sizeof(handoff));assert(control_handoff_allow(&handoff,1));
    MspClient m=feedback(5000);
    m.last_tuning_ms=1000;assert(flight_mapping_block_reason(&m,5000));
    m=feedback(5000);m.arming_disabled_flags=4;assert(control_block_reason(&m,5,5000,1));
    m=feedback(5000);m.last_snapshot_ms=4900;assert(control_block_reason(&m,5,5000,1));
    m=feedback(5000);assert(control_block_reason(&m,5,5000,0));
    m.battery_cells=0;assert(flight_mapping_block_reason(&m,5000));
    assert(!control_visual_block_reason(0,1,1,1));
    assert(control_visual_block_reason(0,0,1,1));
    assert(control_visual_block_reason(1,1,1,1));
    puts("takeover PASS: surface steps keep output; range loss latches descent; landed minimum throttle stays automatic; unusable-FC guards");
    return 0;
}
