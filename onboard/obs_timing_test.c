#include "obs.h"
#include "hardware_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const float g[3]={0,0,-1}, rates[3]={0,0,0}, normal[3]={-1,0,0};

int main(void)
{
    ObsState trained;
    ObsTimeline fast;
    float expected[OBS_DIM], actual[OBS_DIM], a[4], uv[2];
    float worst=0;
    int i,j;
    obs_reset(&trained,0.06f,2.8f);
    obs_timeline_reset(&fast,0.06f,2.8f);
    /* At shared sample times a 120 Hz trajectory must retain the trained
     * 30 Hz previous image, derivative/filter and four command intervals. */
    for(i=0;i<1200;++i) {
        double t=i/120.0;
        uv[0]=0.08f*sinf((float)t);uv[1]=0.1f*cosf((float)t);
        for(j=0;j<4;++j)a[j]=0.1f*sinf((float)(i/4)*0.1f+j);
        obs_frame_at(&fast,t,g,rates,uv,1,0,2+0.1f*(float)t,1,normal,1,actual);
        if(i%4==0) {
            obs_frame(&trained,g,rates,uv,1,0,2+0.1f*(float)t,1,normal,1,1.0f/30,expected);
            for(j=0;j<OBS_DIM;++j) {
                float error=fabsf(expected[j]-actual[j]);
                if(error>worst)worst=error;
                if(error>0.0002f) {
                    fprintf(stderr,"frame=%d index=%d expected=%f actual=%f\n",i,j,expected[j],actual[j]);
                    return 1;
                }
            }
            obs_push_action(&trained,a);
        }
        obs_action_at(&fast,a);
    }
    /* A lost target holds the latest measurement, and ages in milliseconds,
     * independent of camera rate. Neutral guard output is the stored action. */
    obs_timeline_reset(&fast,0.06f,2.8f);
    uv[0]=0.2f;uv[1]=0.3f;
    for(i=0;i<40;++i) {
        int valid=i<8;
        float stopped[4]={-1,0,0,0};
        obs_frame_at(&fast,i/120.0,g,rates,uv,valid,0,2,1,normal,1,actual);
        assert(fabsf(actual[6]-0.2f)<1e-6f && fabsf(actual[7]-0.3f)<1e-6f);
        assert(actual[8]==(float)valid);
        if(i==11)assert(fabsf(actual[18]-0.2f)<1e-5f);
        if(i>=27)assert(fabsf(actual[18]-1)<1e-5f);
        if(i>4)assert(actual[31]==-1);
        obs_action_at(&fast,stopped);
    }
    /* Irregular capture times retain a physical 33 ms image interval; command
     * history is causal even when sending at a different rate from inference. */
    obs_timeline_reset(&fast,0.06f,2.8f);
    {
        double times[300], t=100, next_send=100;
        float sent[300][4], held[4]={-1,0,0,0};
        for(i=0;i<300;++i) {
            t += i%3==0 ? 0.009 : 0.008;
            times[i]=t;uv[0]=(float)((t-100)*0.05);uv[1]=0;
            obs_frame_at(&fast,t,g,rates,uv,1,0,expf((float)((t-100)*0.02)),1,normal,1,actual);
            if(i>20) {
                assert(fabsf(actual[15]-(float)((t-100-OBS_TRAIN_PERIOD)*0.05))<1e-6f);
                assert(fabsf(actual[17]-(float)(OBS_TRAIN_PERIOD*0.02))<1e-6f);
                for(j=0;j<4;++j) {
                    int k=i-1;
                    while(k>0 && times[k]>t-(4-j)*OBS_TRAIN_PERIOD+1e-8)--k;
                    assert(fabsf(actual[19+4*j]-sent[k][0])<1e-6f);
                }
            }
            if(t>=next_send) {held[0]=sinf((float)t);next_send+=1.0/70;}
            memcpy(sent[i],held,sizeof(held));obs_action_at(&fast,held);
        }
    }
    /* A 200 ms acquisition gap uses elapsed time for the derivative. */
    obs_timeline_reset(&fast,0.06f,2.8f);uv[0]=uv[1]=0;
    obs_frame_at(&fast,0,g,rates,uv,1,0,2,1,normal,1,actual);
    obs_frame_at(&fast,0.2,g,rates,uv,1,0,2.1f,1,normal,1,actual);
    assert(fabsf(actual[38]-0.4f*CAMERA_TILT_COS*0.1f/0.2f)<1e-4f);
    printf("observation timing: 30/120 Hz trajectory, loss, guard history, gap passed; max_error=%g\n",worst);
    return 0;
}
