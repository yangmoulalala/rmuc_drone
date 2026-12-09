#include "flight_safety.h"
#include "flight_control.h"
#include "hardware_config.h"
#include "vision.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void close_to(float a,float b,float tolerance) {assert(isfinite(a) && fabsf(a-b)<=tolerance);}
static void test_alignment(void)
{
    MspClient m={0};FlightAlignment a={0};float g[3],uv[2],input[2]={0,0};
    m.imu_valid=m.attitude_valid=1;m.last_imu_ms=m.last_attitude_ms=1000;
    m.rates_rad_s[1]=1;
    assert(!flight_align(&a,&m,1100,1000,input,g,uv));
    close_to(g[0],sinf(.1f),1e-6f);close_to(g[2],-cosf(.1f),1e-6f);
    close_to(uv[0],0,1e-6f);close_to(uv[1],tanf(.1f)/.4804207761f,2e-6f);
    /* The second gyro interval is twice as fast; do not use it for the first. */
    m.last_imu_ms=1100;m.rates_rad_s[1]=2;
    assert(!flight_align(&a,&m,1150,1050,input,g,uv));
    close_to(g[0],sinf(.2f),1e-6f);close_to(g[2],-cosf(.2f),1e-6f);
    close_to(uv[1],tanf(.15f)/.4804207761f,3e-6f);
    close_to(g[0]*g[0]+g[1]*g[1]+g[2]*g[2],1,2e-6f);
    assert(flight_align(&a,&m,1201,1200,input,g,uv)); /* actual attitude age */
    m.last_attitude_ms=1201;
    assert(flight_align(&a,&m,1251,1200,input,g,uv)); /* actual gyro age */
    m.last_imu_ms=1251;
    assert(flight_align(&a,&m,1251,1130,input,g,uv)); /* capture age */
    assert(flight_align(&a,&m,1251,1252,input,g,uv));
    m.last_imu_ms=1252;assert(flight_align(&a,&m,1251,1251,input,g,uv));
    m.last_imu_ms=1251;m.rates_rad_s[0]=NAN;
    assert(flight_align(&a,&m,1251,1251,input,g,uv));
    puts("alignment: signed analytic/piecewise gyro rotation, unit norm and real age/future/NaN rejection PASS");
}

/* Independent double precision optical projection and Rodrigues formula. */
static void prediction(const float uv[2],const float rates[3],double pos[2])
{
    double x=uv[0]*.8540813798,y=-uv[1]*.4804207761;
    double ray[3]={CAMERA_TILT_SIN*y+CAMERA_TILT_COS,-x,-CAMERA_TILT_COS*y+CAMERA_TILT_SIN};
    double norm=0,dot=0,axis[3],cross[3];
    for(int i=0;i<3;++i){axis[i]=rates[i];norm+=axis[i]*axis[i];dot+=axis[i]*ray[i];}
    norm=sqrt(norm);double c=cos(norm*.18),s=norm>1e-10?sin(norm*.18)/norm:.18;
    double k=norm>1e-10?(1-c)/(norm*norm):.18*.18/2;
    cross[0]=axis[1]*ray[2]-axis[2]*ray[1];cross[1]=axis[2]*ray[0]-axis[0]*ray[2];cross[2]=axis[0]*ray[1]-axis[1]*ray[0];
    for(int i=0;i<3;++i)ray[i]=c*ray[i]-s*cross[i]+k*axis[i]*dot;
    double z=CAMERA_TILT_COS*ray[0]+CAMERA_TILT_SIN*ray[2];
    x=-ray[1]/z;y=(CAMERA_TILT_SIN*ray[0]-CAMERA_TILT_COS*ray[2])/z;
    double r=x*x+y*y,rad=1+r*(CAMERA_K1+r*(CAMERA_K2+r*CAMERA_K3));
    pos[0]=CAMERA_FX*(x*rad+2*CAMERA_P1*x*y+CAMERA_P2*(r+2*x*x))+CAMERA_CX;
    pos[1]=CAMERA_FY*(y*rad+CAMERA_P1*(r+2*y*y)+2*CAMERA_P2*x*y)+CAMERA_CY;
}
static void test_safety(void)
{
    FlightSafety s={0};float g[3]={0,0,-1},rates[3]={0,0,0},uv[2]={.2455f,-.1101f},out[4];
    float proposed[4]={-.0219365f,0,.625145f,0}; /* measured initial ~358 deg/s */
    assert(!flight_safety_apply(&s,1000,g,rates,uv,20,0,proposed,out));
    float previous=out[2]*10;
    for(unsigned t=1014;t<1800;t+=14) {
        assert(!flight_safety_apply(&s,t,g,rates,uv,20,0,proposed,out));
        assert(out[2]*10<=SAFETY_VISION_RATE_LIMIT+1e-6f);
        assert(fabsf(out[2]*10-previous)<=3*.014f+1e-4f);previous=out[2]*10;
    }
    assert(s.limited);
    /* Every edge/corner under each requested rotation: finite rotation must
     * stay within the existing clipping error or the chosen pixel margin. */
    unsigned cases=0;
    for(int u=-4;u<=4;++u)for(int v=-3;v<=3;++v)for(int axis=0;axis<3;++axis)for(int sign=-1;sign<=1;sign+=2) {
        float edge[2]={u*.12f,v*.18f},p[4]={-.5f,0,0,0},zero[3]={0,0,0};double before[2],after[2];
        p[axis+1]=sign;flight_safety_reset(&s);s.active=1;s.last_ms=2000;s.engaged_ms=1000;
        for(int i=0;i<3;++i)s.previous_rates[i]=p[i+1]*SAFETY_VISION_RATE_LIMIT;
        assert(!flight_safety_apply(&s,2014,g,rates,edge,20,0,p,out));
        float applied[3];for(int i=0;i<3;++i){applied[i]=out[i+1]*10;float lim=(i==2)?SAFETY_VISION_YAW_RATE_LIMIT:SAFETY_VISION_RATE_LIMIT;assert(fabsf(applied[i])<=lim+1e-5f);}
        prediction(edge,zero,before);prediction(edge,applied,after);
        for(int i=0;i<2;++i){assert(after[i]>=fmin(28,before[i])-.15);assert(after[i]<=fmax((i?VISION_HEIGHT:VISION_WIDTH)-28,before[i])+.15);}
        ++cases;
    }
    /* Recovery counters both bank/pitch and measured rates; no network coast.
     * Its thrust is a model value, not a measured hover/height controller. */
    flight_gravity(10,12,g);float stopped[4]={-1,1,1,1};uv[0]=1000;uv[1]=-1000;
    flight_safety_reset(&s);
    assert(!flight_safety_apply(&s,3000,g,rates,uv,0,1,stopped,out));
    assert(out[1]<0 && out[2]<0);close_to((out[0]+1)*FLIGHT_MAX_THRUST_N/2,FLIGHT_MASS_KG*9.81f/-g[2],2e-6f);
    float tilt=sqrtf(g[0]*g[0]+g[1]*g[1]);assert(tilt>0);
    rates[2]=1;assert(!flight_safety_apply(&s,3014,g,rates,uv,0,1,stopped,out));assert(out[3]<0);
    flight_gravity(65,0,g);assert(flight_safety_apply(&s,3028,g,rates,uv,0,1,stopped,out));
    /* Impact arrest tolerates up to 75 deg tilt for active leveling without cutting RC. */
    flight_gravity(72,0,g);
    assert(!flight_safety_apply(&s,3028,g,rates,uv,0,FLIGHT_SAFETY_IMPACT_ARREST,stopped,out));
    assert(out[1]<0);
    flight_gravity(85,0,g);
    assert(flight_safety_apply(&s,3042,g,rates,uv,0,FLIGHT_SAFETY_IMPACT_ARREST,stopped,out));
    g[0]=NAN;assert(flight_safety_apply(&s,3028,g,rates,uv,0,1,stopped,out));
    flight_safety_reset(&s);assert(!s.active);
    {
        FlightSafety hold={.active=1,.engaged_ms=4000,.last_ms=5000,
                           .previous_rates={1.0f,-1.0f,1.0f}};
        float hold_action[4]={0.0f,0.1f,-0.1f,0.1f};
        float hold_out[4],far_uv[2]={1000.0f,-1000.0f};
        float level_g[3]={0,0,-1};
        assert(!flight_safety_apply(&hold,5014,level_g,rates,far_uv,0,
                    FLIGHT_SAFETY_POSITION_HOLD,hold_action,hold_out));
        close_to(hold_out[1],hold_action[1],1e-6f);
        close_to(hold_out[2],hold_action[2],1e-6f);
        close_to(hold_out[3],hold_action[3],1e-6f);
        /* A rising vehicle needs below-hover thrust even during startup. */
        flight_safety_reset(&hold);
        hold_action[0]=2*(FLIGHT_MASS_KG*8.0f)/FLIGHT_MAX_THRUST_N-1;
        assert(!flight_safety_apply(&hold,6000,level_g,rates,far_uv,0,
                    FLIGHT_SAFETY_POSITION_HOLD,hold_action,hold_out));
        close_to(hold_out[0],hold_action[0],1e-6f);
    }
    printf("safety: measured takeover startup/slew/rate bound, %u finite rotation edge/corner cases, damped level recovery and invalid rejection PASS\n",cases);
}
static void test_transport_history(void)
{
    MspClient m={.imu_valid=1,.attitude_valid=1,.last_attitude_ms=1000,.last_imu_ms=1020};
    m.gyro_history_count=3;
    for(unsigned i=0;i<3;++i)m.gyro_history[i].time_ms=1000+10*i;
    m.gyro_history[1].rates[2]=10; /* Only the intermediate 100 Hz sample rotates. */
    FlightAlignment a={0};float uv[2]={0,0},g[3],aligned[2];
    assert(flight_align(&a,&m,1020,1000,uv,g,aligned)==0);
    assert(a.count==3 && a.times[1]==1010 && fabsf(aligned[0])>.05f);
    puts("alignment transport: intermediate 100 Hz gyro samples survive 70 Hz caller snapshots PASS");
}
static void test_rolling_shutter_midpoint(void)
{
    /* SC3336 VGA70: 27.777778 us/row, 70 exposure lines -> 1.9444 ms exposure. */
    uint64_t sof_us = 1000000ULL;
    double now_ms = 1025.0;
    double top_ms = flight_camera_exposure_midpoint_ms(
        sof_us, 0.0f, 480, CAMERA_RAW10_ROW_PERIOD_US, CAMERA_RAW10_EXPOSURE_LINES, now_ms);
    double mid_ms = flight_camera_exposure_midpoint_ms(
        sof_us, 240.0f, 480, CAMERA_RAW10_ROW_PERIOD_US, CAMERA_RAW10_EXPOSURE_LINES, now_ms);
    double bot_ms = flight_camera_exposure_midpoint_ms(
        sof_us, 479.0f, 480, CAMERA_RAW10_ROW_PERIOD_US, CAMERA_RAW10_EXPOSURE_LINES, now_ms);
    /* Top row exposes 0.5*T_exp before SOF+0; bottom row is ~13.306 ms later. */
    assert(fabs((mid_ms - top_ms) - 240.0 * CAMERA_RAW10_ROW_PERIOD_US * 0.001) < 1e-6);
    assert(fabs((bot_ms - top_ms) - 479.0 * CAMERA_RAW10_ROW_PERIOD_US * 0.001) < 1e-6);
    /* Out-of-bounds row & future clock clamping stay safe and finite. */
    double clamped = flight_camera_exposure_midpoint_ms(
        sof_us, 9999.0f, 480, CAMERA_RAW10_ROW_PERIOD_US, CAMERA_RAW10_EXPOSURE_LINES, 1005.0);
    assert(clamped == 1005.0);
    /* Under 2.0 rad/s pitch rotation, fractional-ms rolling-shutter midpoint
     * yields distinct, exact compensation for top vs bottom rows. */
    MspClient m = {0};
    m.imu_valid = m.attitude_valid = 1;
    m.last_imu_ms = m.last_attitude_ms = 1025;
    m.rates_rad_s[1] = 2.0f;
    FlightAlignment a1 = {0}, a2 = {0};
    float g1[3], g2[3], uv1[2], uv2[2], in[2] = {0.0f, 0.0f};
    assert(flight_align_ms(&a1, &m, now_ms, top_ms, in, g1, uv1) == 0);
    assert(flight_align_ms(&a2, &m, now_ms, bot_ms, in, g2, uv2) == 0);
    double dt_top = (now_ms - top_ms) * 0.001;
    double dt_bot = (now_ms - bot_ms) * 0.001;
    close_to(uv1[1], (float)(tan(2.0 * dt_top) / 0.4804207761), 5e-5f);
    close_to(uv2[1], (float)(tan(2.0 * dt_bot) / 0.4804207761), 5e-5f);
    assert(uv1[1] > uv2[1] + 0.04f);
    puts("rolling shutter midpoint: SC3336 row phase, bounds clamp and fractional-ms alignment PASS");
}
int main(void) {test_alignment();test_transport_history();test_rolling_shutter_midpoint();test_safety();return 0;}
