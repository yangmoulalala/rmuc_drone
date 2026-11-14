#include "flight_control.h"
#include "flight_policy.h"
#include "policy_runtime.h"
#include "thrust_map.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Independent forward oracle transcribed from maintenance-10.x:
 * fc_core/getAxisRcCommand, maths/applyDeadbandRescaled, rc_curves/rcLookup,
 * fc_core yaw negation, pid/pidRcCommandToRate. */
static float oracle(const MspClient *m,int axis,int pwm)
{
    int d=axis==2?m->yaw_deadband:m->deadband;
    int v=pwm-1500;
    float t;
    if(v<0 && -v<d)v=0;
    else if(v>0 && v<d)v=0;
    else if(v>0)v=(v-d)*500/(500-d);
    else if(v<0)v=(v+500)*500/(500-d)-500;
    t=v*0.01f;
    v=(int)lrintf((2500+(axis==2?m->yaw_expo:m->rc_expo)*(t*t-25))*t/25);
    if(axis==2)v=-v;
    return v*(m->rates[axis]*0.02f)*0.01745329251994329577f;
}

static MspClient ready(void)
{
    MspClient m;
    memset(&m,0,sizeof(m));strcpy(m.fc_variant,"INAV");m.fc_major=10;
    m.rc_expo=m.yaw_expo=80;m.rates[0]=m.rates[1]=70;m.rates[2]=60;
    m.deadband=5;m.yaw_deadband=7;
    m.tuning_valid=m.deadband_valid=m.dynamics_valid=m.battery_valid=1;
    m.last_tuning_ms=m.last_deadband_ms=m.last_dynamics_ms=m.last_battery_ms=1000;
    m.rate_dynamics[0]=m.rate_dynamics[1]=100;
    m.battery_volts=3.2f;m.battery_cells=1;
    m.box_count=3;m.box_ids[0]=0;m.box_ids[1]=50;m.box_ids[2]=27;
    m.active_modes_length=1;
    return m;
}

int main(void)
{
    MspClient m=ready();
    static FlightPolicy state, fresh;
    float a[4]={-0.23620714f,0.2f,-0.3f,0.4f},applied[4],g[3],out[4],expected[4];
    const float rate[3]={0,0,0},uv[2]={0.1f,-0.2f};
    uint16_t rc[4];
    int axis,pwm,k,expo;
    assert(policy_hardware_matches(FLIGHT_MASS_KG,CAMERA_TILT_DEG));
    assert(!policy_hardware_matches(FLIGHT_MASS_KG,12.0f));
    assert(!policy_hardware_matches(0.109f,CAMERA_TILT_DEG));
    assert(flight_mapping_block_reason(&m,1000)==NULL);
    for(expo=0;expo<=100;expo+=20) {
        m.rc_expo=m.yaw_expo=(uint8_t)expo;
        for(axis=0;axis<3;++axis) {
            for(pwm=1000;pwm<=2000;++pwm)
                assert(fabsf(flight_rc_rate(&m,axis,(unsigned)pwm)-oracle(&m,axis,pwm))<3e-6f);
            for(k=-1000;k<=1000;++k) {
                float wanted=k*0.012f;
                unsigned chosen=flight_rate_rc(&m,axis,wanted);
                float error=fabsf(oracle(&m,axis,(int)chosen)-wanted);
                if(chosen>1000)assert(error<=fabsf(oracle(&m,axis,(int)chosen-1)-wanted)+3e-6f);
                if(chosen<2000)assert(error<=fabsf(oracle(&m,axis,(int)chosen+1)-wanted)+3e-6f);
            }
            assert(flight_rate_rc(&m,axis,0)==1500);
        }
    }
    m=ready();
    assert(flight_map_action(&m,a,rc,applied)==0);
    assert(rc[0]>1500 && rc[1]<1500 && rc[2]<1500);
    assert(rc[3]>1670 && rc[3]<1674);
    assert(fabsf(applied[0]-a[0])<1e-6f);
    for(k=1;k<4;++k)assert(fabsf(applied[k]-a[k])<0.004f);
    a[0]=1;assert(flight_map_action(&m,a,rc,applied)==0);
    assert(rc[3]==2000 && fabsf(applied[0]-(2*powf(3.2f/3.5f,2)-1))<2e-6f);
    a[1]=NAN;assert(flight_map_action(&m,a,rc,applied)==-1);
    assert(!strcmp(flight_mapping_block_reason(&m,2501),"battery_stale"));
    m.battery_volts=0.66f;m.battery_cells=0;
    assert(!strcmp(flight_mapping_block_reason(&m,1000),"battery_invalid"));
    m=ready();m.rate_dynamics[4]=1;
    assert(!strcmp(flight_mapping_block_reason(&m,1000),"rate_dynamics_active"));
    m=ready();m.last_tuning_ms=1;
    assert(!strcmp(flight_mapping_block_reason(&m,3002),"rc_profile_stale"));

    flight_gravity(0,0,g);assert(g[0]==0 && g[1]==0 && g[2]==-1);
    flight_gravity(30,20,g);
    assert(fabsf(g[0]-0.34202014f)<1e-6f && fabsf(g[1]+0.46984631f)<1e-6f);
    assert(fabsf(g[0]*g[0]+g[1]*g[1]+g[2]*g[2]-1)<1e-6f);
    m=ready();flight_policy_reset(&state);
    for(k=0;k<200;++k) {
        assert(flight_policy_step(&state,&m,k/70.0,g,rate,uv,1,2,out)==0);
        flight_policy_sent(&state,applied);
    }
    assert(state.temporal.count==200 && state.resets==0);
    m.active_modes[0]=3; /* arm and takeover: reset both histories */
    flight_policy_reset(&fresh);
    assert(flight_policy_step(&state,&m,3,g,rate,uv,1,2,out)==0);
    assert(flight_policy_step(&fresh,&m,3,g,rate,uv,1,2,expected)==0);
    assert(state.resets==1 && state.temporal.count==1 && state.observations.count==1);
    assert(!memcmp(out,expected,sizeof(out)));
    assert(flight_policy_step(&state,&m,4,g,rate,uv,1,2,out)==0);
    assert(state.resets==2 && state.temporal.count==1);
    g[0]=NAN;assert(flight_policy_step(&state,&m,4.01,g,rate,uv,1,2,out)==-1);
    puts("flight mapping: source oracle, closest PWM, yaw sign, voltage/saturation, guards and session resets PASS");
    return 0;
}
