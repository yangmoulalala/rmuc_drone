#include "flight_safety.h"
#include "flight_control.h"
#include "hardware_config.h"
#include "vision.h"
#include <math.h>
#include <string.h>

static float clip(float x,float lo,float hi) {return fminf(hi,fmaxf(lo,x));}
static void rotate(float v[3],const float w[3],float dt)
{
    float n=sqrtf(w[0]*w[0]+w[1]*w[1]+w[2]*w[2]);
    float a=n*dt,c=cosf(a),s=n>1e-7f?sinf(a)/n:dt;
    float k=n>1e-7f?(1-c)/(n*n):dt*dt*.5f;
    float cross[3]={w[1]*v[2]-w[2]*v[1],w[2]*v[0]-w[0]*v[2],w[0]*v[1]-w[1]*v[0]};
    float dot=w[0]*v[0]+w[1]*v[1]+w[2]*v[2];
    for(int i=0;i<3;++i)v[i]=c*v[i]-s*cross[i]+k*w[i]*dot;
}
static void integrate(const FlightAlignment *a,float v[3],double from,double to)
{
    unsigned index=0;
    while(index+1<a->count && a->times[index+1]<=from)++index;
    while(from<to) {
        double end=to;
        if(index+1<a->count && a->times[index+1]<end)end=a->times[index+1];
        if(end>from)rotate(v,a->rates[index],(end-from)*.001f);
        from=end;
        if(index+1<a->count && a->times[index+1]<=from)++index;
    }
}
static void body_ray(const float uv[2],float r[3])
{
    float x=uv[0]*.8540813798f,y=-uv[1]*.4804207761f;
    r[0]=CAMERA_TILT_SIN*y+CAMERA_TILT_COS;
    r[1]=-x;r[2]=-CAMERA_TILT_COS*y+CAMERA_TILT_SIN;
}
double flight_camera_exposure_midpoint_ms(uint64_t sof_us, float row_px,
                                          int image_height, double row_period_us,
                                          double exposure_lines, double now_ms)
{
    double height = image_height > 1 ? (double)image_height : 1.0;
    double row = isfinite(row_px) ? (double)row_px : 0.5 * height;
    if (row < 0.0) row = 0.0;
    if (row > height - 1.0) row = height - 1.0;
    if (!isfinite(row_period_us) || row_period_us < 0.0) row_period_us = 0.0;
    if (!isfinite(exposure_lines) || exposure_lines < 0.0) exposure_lines = 0.0;
    double exp_us = (double)sof_us + row * row_period_us - 0.5 * exposure_lines * row_period_us;
    if (exp_us < 0.0) exp_us = 0.0;
    double exp_ms = exp_us * 0.001;
    if (isfinite(now_ms) && exp_ms > now_ms) exp_ms = now_ms;
    return exp_ms;
}

int flight_align_ms(FlightAlignment *a,const MspClient *m,double now,double image,
                    const float uv[2],float g[3],float aligned[2])
{
    float ray[3],x,y,z;
    if(!isfinite(now) || !isfinite(image) ||
       !m->imu_valid || !m->attitude_valid || !m->last_imu_ms || !m->last_attitude_ms ||
       image>now || now-image>120.0 || (double)m->last_imu_ms>now+1.0 ||
       (double)m->last_attitude_ms>now+1.0 ||
       now-(double)m->last_imu_ms>150.0 || now-(double)m->last_attitude_ms>200.0)return -1;
    if(m->gyro_history_count) {
        a->count=m->gyro_history_count;
        for(unsigned i=0;i<a->count;++i) {
            a->times[i]=m->gyro_history[i].time_ms;
            memcpy(a->rates[i],m->gyro_history[i].rates,sizeof(a->rates[i]));
        }
    }
    double gyro_ms=msp_gyro_sample_ms(m);
    if(a->count && (gyro_ms<a->times[a->count-1] ||
                   now-a->times[a->count-1]>250.0))a->count=0;
    if(!a->count || gyro_ms!=a->times[a->count-1]) {
        if(a->count==ALIGNMENT_HISTORY) {
            memmove(a->times,a->times+1,sizeof(a->times)-sizeof(a->times[0]));
            memmove(a->rates,a->rates+1,sizeof(a->rates)-sizeof(a->rates[0]));--a->count;
        }
        a->times[a->count]=gyro_ms;
        for(int i=0;i<3;++i) {
            if(!isfinite(m->rates_rad_s[i]) || fabsf(m->rates_rad_s[i])>30)return -1;
            a->rates[a->count][i]=m->rates_rad_s[i];
        }
        ++a->count;
    }
    if(!isfinite(uv[0]) || !isfinite(uv[1]) || !isfinite(m->roll_deg) || !isfinite(m->pitch_deg))return -1;
    flight_gravity(m->roll_deg,m->pitch_deg,g);
    integrate(a,g,msp_attitude_sample_ms(m),now);
    body_ray(uv,ray);integrate(a,ray,image,now);
    x=-ray[1];y=CAMERA_TILT_SIN*ray[0]-CAMERA_TILT_COS*ray[2];
    z=CAMERA_TILT_COS*ray[0]+CAMERA_TILT_SIN*ray[2];
    if(z<.05f)return -1;
    aligned[0]=x/z/.8540813798f;aligned[1]=-y/z/.4804207761f;
    return 0;
}

int flight_align(FlightAlignment *a,const MspClient *m,uint64_t now,uint64_t image,
                 const float uv[2],float g[3],float aligned[2])
{
    if(image>now || m->last_imu_ms>now || m->last_attitude_ms>now)return -1;
    return flight_align_ms(a,m,(double)now,(double)image,uv,g,aligned);
}
void flight_safety_reset(FlightSafety *s) {memset(s,0,sizeof(*s));}

static int pixels(const float ray[3],float xy[2])
{
    float z=CAMERA_TILT_COS*ray[0]+CAMERA_TILT_SIN*ray[2];
    float x=-ray[1]/z,y=(CAMERA_TILT_SIN*ray[0]-CAMERA_TILT_COS*ray[2])/z;
    float r2=x*x+y*y,radial=1+r2*(CAMERA_K1+r2*(CAMERA_K2+r2*CAMERA_K3));
    if(z<.05f)return -1;
    xy[0]=CAMERA_FX*(x*radial+2*CAMERA_P1*x*y+CAMERA_P2*(r2+2*x*x))+CAMERA_CX;
    xy[1]=CAMERA_FY*(y*radial+CAMERA_P1*(r2+2*y*y)+2*CAMERA_P2*x*y)+CAMERA_CY;
    return isfinite(xy[0]) && isfinite(xy[1])?0:-1;
}
/* Project onto one linear half-space J*w <= bound. Braking constraints take
 * priority over the startup slew limiter; small commands cannot stop momentum. */
static void constrain(float w[3],const float j[3],float bound)
{
    float dot=0,n=0;
    for(int i=0;i<3;++i){dot+=j[i]*w[i];n+=j[i]*j[i];}
    if(dot>bound && n>1e-8f)for(int i=0;i<3;++i)w[i]-=(dot-bound)*j[i]/n;
}
int flight_safety_apply(FlightSafety *s,uint64_t now,const float g[3],const float rates[3],
                        const float uv[2],float lamp,FlightSafetyMode mode,const float proposed[4],float out[4])
{
    float ray[3]={0,0,0},xy[2]={0,0},jac[2][3]={{0}},w[3],force,dt,ramp,margin;
    const int level_recovery = mode == FLIGHT_SAFETY_LEVEL_RECOVERY;
    const int impact_arrest = mode == FLIGHT_SAFETY_IMPACT_ARREST;
    const int continuous_strike = mode == FLIGHT_SAFETY_CONTINUOUS_STRIKE;
    const int no_visual_target = mode != FLIGHT_SAFETY_VISION;
    const float min_cos_tilt = impact_arrest ? 0.25f : 0.50f; /* 75.5 deg arrest vs 60 deg normal */
    if(!isfinite(lamp))return -1;
    for(int i=0;i<4;++i)if(!isfinite(proposed[i]))return -1;
    for(int i=0;i<3;++i)if(!isfinite(g[i]) || !isfinite(rates[i]))return -1;
    if(!isfinite(uv[0]) || !isfinite(uv[1]) || -g[2]<min_cos_tilt)return -1;
    if(!s->active || now<s->last_ms || now-s->last_ms>250) {
        flight_safety_reset(s);s->active=1;s->engaged_ms=now;s->last_ms=now;
    }
    dt=clip((now-s->last_ms)*.001f,0,.05f);
    ramp=clip((now-s->engaged_ms)/(float)SAFETY_STARTUP_MS,0,1);
    float norm=g[0]*g[0]+g[1]*g[1]+g[2]*g[2];
    if(fabsf(norm-1)>0.02f)return -1;
    force=(clip(proposed[0],-1,1)+1)*.5f*FLIGHT_MAX_THRUST_N;
    const float tilt_limit = impact_arrest ? 1.31f :
        ((mode == FLIGHT_SAFETY_VISION || continuous_strike) ? SAFETY_VISION_TILT_LIMIT : SAFETY_TILT_LIMIT);
    for(int i=0;i<3;++i) {
        float desired=level_recovery?(i==0?3*g[1]-.3f*rates[0]:
                         i==1?-3*g[0]-.3f*rates[1]:-.4f*rates[2]):
                      impact_arrest?(i==0?4.8f*g[1]-.22f*rates[0]:
                         i==1?-4.8f*g[0]-.22f*rates[1]:-.35f*rates[2]):
                      proposed[i+1]*FLIGHT_MAX_RATE_RAD_S;
        float max_rate = (mode==FLIGHT_SAFETY_VISION) ?
            (i==2 ? SAFETY_VISION_YAW_RATE_LIMIT : SAFETY_VISION_RATE_LIMIT) :
            (impact_arrest ? (i==2 ? 2.5f : 4.5f) :
             (continuous_strike ? (i==2 ? 1.4f : 2.2f) : SAFETY_RATE_LIMIT));
        float limit=(level_recovery || impact_arrest || mode==FLIGHT_SAFETY_POSITION_HOLD || continuous_strike)?
                    max_rate:(0.25f+(max_rate-0.25f)*ramp);
        w[i]=clip(desired,-limit,limit);
        /* Keep fast 60 rad/s^2 slew for position_hold (no phase lag); 25 rad/s^2 for
         * continuous-strike homing/rebound; preserve 3.0 rad/s^2 for legacy vision mode. */
        if(!level_recovery && !impact_arrest && dt>0.0f) {
            float slew=mode==FLIGHT_SAFETY_POSITION_HOLD?60.0f:(continuous_strike?25.0f:3.0f);
            w[i]=clip(w[i],s->previous_rates[i]-slew*dt,s->previous_rates[i]+slew*dt);
        }
    }
    /* A bounded model-based level/tilt-compensated thrust command. It is not
     * an altitude controller: no uncalibrated height/velocity is invented. */
    /* Range-based height hold and continuous-strike retreat must be able to command below-hover thrust. */
    if(mode!=FLIGHT_SAFETY_POSITION_HOLD && !continuous_strike && !impact_arrest && (no_visual_target || ramp<1))
        force=fmaxf(force,FLIGHT_MASS_KG*9.81f/clip(-g[2],.65f,1));
    if(level_recovery)force=FLIGHT_MASS_KG*9.81f/clip(-g[2],.65f,1);
    if(impact_arrest)force=clip(force,FLIGHT_MASS_KG*9.81f*0.65f,FLIGHT_MAX_THRUST_N*0.92f);
    if(!no_visual_target) {
        body_ray(uv,ray);
        if(pixels(ray,xy))return -1;
        for(int i=0;i<3;++i) {
            float turned[3],axis[3]={0,0,0},pos[2];
            memcpy(turned,ray,sizeof(turned));axis[i]=1;rotate(turned,axis,.001f);
            if(pixels(turned,pos))return -1;
            for(int j=0;j<2;++j)jac[j][i]=(pos[j]-xy[j])*1000;
        }
    }
    margin=clip(16+lamp*.6f,28,100);
    for(int pass=0;pass<6;++pass) {
        float j[3];
        /* Image constraints apply only with a current detection. During loss
         * the stale ray must not override the deterministic level recovery. */
        if(!no_visual_target)for(int dim=0;dim<2;++dim) {
            float high=(float)(dim?VISION_HEIGHT:VISION_WIDTH)-margin;
            constrain(w,jac[dim],(high-xy[dim])/.18f);
            for(int i=0;i<3;++i)j[i]=-jac[dim][i];
            constrain(w,j,(xy[dim]-margin)/.18f);
        }
        float sin_tilt=sqrtf(g[0]*g[0]+g[1]*g[1]);
        if(sin_tilt>1e-5f) {
            float tilt=atan2f(sin_tilt,-g[2]);
            float tilt_j[3]={-g[1]/sin_tilt,g[0]/sin_tilt,0};
            constrain(w,tilt_j,(tilt_limit-tilt)/.18f);
        }
        for(int i=0;i<3;++i) {
            float max_rate = (mode==FLIGHT_SAFETY_VISION) ?
                (i==2 ? SAFETY_VISION_YAW_RATE_LIMIT : SAFETY_VISION_RATE_LIMIT) :
                (impact_arrest ? (i==2 ? 2.5f : 4.5f) :
                 (continuous_strike ? (i==2 ? 1.4f : 2.2f) : SAFETY_RATE_LIMIT));
            w[i]=clip(w[i],-max_rate,max_rate);
        }
    }
    /* Check the full finite rotation, including lens distortion and the tilt
     * cone. Scaling toward hold is feasible even at an already-clipped edge.
     * This predicts commanded rotation only, not actuator delay or translation. */
    for(int pass=0;pass<14;++pass) {
        float predicted_g[3],predicted_ray[3],pos[2];
        memcpy(predicted_g,g,sizeof(predicted_g));rotate(predicted_g,w,.18f);
        int allowed=-predicted_g[2]>=fminf(-g[2],cosf(tilt_limit))-1e-5f;
        if(!no_visual_target) {
            memcpy(predicted_ray,ray,sizeof(predicted_ray));rotate(predicted_ray,w,.18f);
            allowed=allowed && !pixels(predicted_ray,pos);
            for(int dim=0;dim<2 && allowed;++dim) {
                float low=fminf(margin,xy[dim]),high=fmaxf((float)(dim?VISION_HEIGHT:VISION_WIDTH)-margin,xy[dim]);
                allowed=pos[dim]>=low-.1f && pos[dim]<=high+.1f;
            }
        }
        if(allowed)break;
        for(int i=0;i<3;++i)w[i]=pass==13?0:w[i]*.5f;
    }
    out[0]=clip(2*force/FLIGHT_MAX_THRUST_N-1,-1,1);s->limited=fabsf(out[0]-proposed[0])>1e-5f;
    for(int i=0;i<3;++i) {
        out[i+1]=w[i]/FLIGHT_MAX_RATE_RAD_S;
        if(fabsf(out[i+1]-proposed[i+1])>1e-5f)s->limited=1;
        s->previous_rates[i]=w[i];
    }
    s->last_ms=now;return 0;
}
