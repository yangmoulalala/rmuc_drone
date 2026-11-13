#include "temporal_obs.h"
#include <math.h>
#include <string.h>

static const int indices[20]={0,1,2,3,4,5,6,7,9,17,35,36,37,38,39,40,19,20,21,22};
static const int delays[5]={2,4,8,16,32};

void temporal_obs_reset(TemporalObs *s) { memset(s,0,sizeof(*s)); }

int temporal_obs_encode(TemporalObs *s, double time_s, const float raw[TEMPORAL_RAW_DIM],
                        float out[TEMPORAL_ENCODED_DIM])
{
    int i,j,slot;
    if(!isfinite(time_s))return -1;
    for(i=0;i<42;++i)if(!isfinite(raw[i]))return -1;
    if(s->count && time_s<=s->times[(s->start+s->count-1)%TEMPORAL_CAPACITY])return -1;
    memcpy(out,raw,42*sizeof(float));
    for(i=0;i<5;++i) {
        double target=time_s-delays[i]/30.0;
        int chosen=s->start;
        if(!s->count) {
            for(j=0;j<20;++j)out[42+i*20+j]=raw[indices[j]];
            continue;
        }
        for(j=0;j<s->count;++j) {
            int k=(s->start+j)%TEMPORAL_CAPACITY;
            if(s->times[k]>target+1e-9)break;
            chosen=k;
        }
        memcpy(out+42+i*20,s->values[chosen],20*sizeof(float));
    }
    if(s->count==TEMPORAL_CAPACITY) {
        s->start=(s->start+1)%TEMPORAL_CAPACITY;
        --s->count;
    }
    slot=(s->start+s->count)%TEMPORAL_CAPACITY;
    s->times[slot]=time_s;
    for(i=0;i<20;++i)s->values[slot][i]=raw[indices[i]];
    ++s->count;
    return 0;
}
