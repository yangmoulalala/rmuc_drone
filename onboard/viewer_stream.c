/* Read-only shared-frame relay. No camera, UART or policy lifecycle access. */
#define _GNU_SOURCE
#include "viewer_ipc.h"
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <string.h>

#define DET_QUAL_WIN 60
typedef struct {
    uint8_t valid[DET_QUAL_WIN];
    float cx[DET_QUAL_WIN];
    float cy[DET_QUAL_WIN];
    float lamp_px[DET_QUAL_WIN];
    int head;
    int count;
    int streak;
    int miss;
} DetQualTracker;

static void det_qual_push_header(DetQualTracker *t, const char *hdr)
{
    unsigned num = 0;
    int valid = 0, x0 = 0, y0 = 0, x1 = 0, y1 = 0, area = 0, bytes = 0, lp = 0;
    float cx = 0.0f, cy = 0.0f, fill = 0.0f, yellow = 0.0f, contrast = 0.0f, lpx = 0.0f;
    int got = sscanf(hdr, "FRAME %u %d %d %d %d %d %f %f %d %f %f %f %d %d %f",
                     &num, &valid, &x0, &y0, &x1, &y1, &cx, &cy, &area,
                     &fill, &yellow, &contrast, &bytes, &lp, &lpx);
    if (got < 9) return;
    int v = valid ? 1 : 0;
    t->valid[t->head] = (uint8_t)v;
    t->cx[t->head] = cx;
    t->cy[t->head] = cy;
    t->lamp_px[t->head] = (got >= 15) ? lpx : 0.0f;
    t->head = (t->head + 1) % DET_QUAL_WIN;
    if (t->count < DET_QUAL_WIN) ++t->count;
    if (v) {
        ++t->streak;
        t->miss = 0;
    } else {
        ++t->miss;
        t->streak = 0;
    }
}

static void det_qual_summary(const DetQualTracker *t, int *flicker_out,
                             float *pos_jit_out, float *len_jit_out)
{
    int n = t->count, start = (t->head - n + DET_QUAL_WIN) % DET_QUAL_WIN;
    int flicker = 0, pos_n = 0, len_n = 0;
    float pos_sum = 0.0f, len_sum = 0.0f;
    int i = 0;
    while (i < n) {
        int idx = (start + i) % DET_QUAL_WIN;
        if (!t->valid[idx]) {
            int j = i;
            while (j < n && !t->valid[(start + j) % DET_QUAL_WIN]) ++j;
            if (i > 0 && j < n && (j - i) <= 4) ++flicker;
            i = j;
        } else {
            ++i;
        }
    }
    for (int k = 1; k < n; ++k) {
        int i0 = (start + k - 1) % DET_QUAL_WIN;
        int i1 = (start + k) % DET_QUAL_WIN;
        if (t->valid[i0] && t->valid[i1]) {
            float dx = t->cx[i1] - t->cx[i0];
            float dy = t->cy[i1] - t->cy[i0];
            pos_sum += sqrtf(dx * dx + dy * dy);
            ++pos_n;
            if (t->lamp_px[i0] > 0.0f && t->lamp_px[i1] > 0.0f) {
                len_sum += fabsf(t->lamp_px[i1] - t->lamp_px[i0]);
                ++len_n;
            }
        }
    }
    *flicker_out = flicker;
    *pos_jit_out = pos_n > 0 ? pos_sum / pos_n : 0.0f;
    *len_jit_out = len_n > 0 ? len_sum / len_n : 0.0f;
}

static int inject_det_q(char *out, size_t cap, const char *in, size_t in_len,
                        const DetQualTracker *t)
{
    const char *dbg = strstr(in, " DEBUG1 ");
    const char *brace = dbg ? strrchr(dbg, '}') : NULL;
    if (!brace || (size_t)(brace - in) >= in_len) {
        if (in_len >= cap) return -1;
        memcpy(out, in, in_len);
        out[in_len] = '\0';
        return (int)in_len;
    }
    int flicker = 0;
    float pos_jit = 0.0f, len_jit = 0.0f;
    det_qual_summary(t, &flicker, &pos_jit, &len_jit);
    size_t prefix = (size_t)(brace - in);
    int n = snprintf(out, cap, "%.*s,\"det_q\":[%d,%d,%d,%.2f,%.2f,%d]%s",
                     (int)prefix, in,
                     t->streak, t->miss, flicker, pos_jit, len_jit, t->count,
                     brace);
    if (n < 0 || (size_t)n >= cap) return -1;
    return n;
}

static unsigned long long milliseconds(void)
{
    struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);
    return (unsigned long long)t.tv_sec*1000+t.tv_nsec/1000000;
}

static void thumbnail_nv12(const unsigned char *source,unsigned char *target)
{
    int x,y;
    const int width=VISION_WIDTH,height=VISION_HEIGHT,half=VISION_WIDTH/2;
    for(y=0;y<height/2;++y)for(x=0;x<half;++x) {
        int k=2*y*width+2*x;
        target[y*half+x]=(source[k]+source[k+1]+source[k+width]+source[k+width+1]+2)/4;
    }
    source+=width*height;target+=width*height/4;
    for(y=0;y<height/4;++y)for(x=0;x<half;x+=2) {
        int k=2*y*width+2*x;
        target[y*half+x]=(source[k]+source[k+2]+source[k+width]+source[k+width+2]+2)/4;
        target[y*half+x+1]=(source[k+1]+source[k+3]+source[k+width+1]+source[k+width+3]+2)/4;
    }
}

static int thumbnail_header(char *output,size_t capacity,char *input)
{
    char *debug=strstr(input," DEBUG1 "),*token,*save=NULL;
    size_t used=0;
    int index=0,n;
    if(debug) {*debug=0;debug+=8;debug[strcspn(debug,"\r\n")]=0;}
    for(token=strtok_r(input," \n",&save);token;token=strtok_r(NULL," \n",&save),++index) {
        if(index==13)n=snprintf(output+used,capacity-used," %d",VIEWER_FRAME_BYTES/4);
        else if((index>=3 && index<=6) || (index>=20 && index<=27))
            n=snprintf(output+used,capacity-used," %d",atoi(token)/2);
        else if(index==9)n=snprintf(output+used,capacity-used," %d",atoi(token)/4);
        else if(index==7 || index==8 || (index>=15 && index<=19) || index>=29)
            n=snprintf(output+used,capacity-used," %.3f",strtod(token,NULL)/2);
        else n=snprintf(output+used,capacity-used,"%s%s",index?" ":"",token);
        if(n<0 || (size_t)n>=capacity-used)return -1;
        used+=(size_t)n;
    }
    if(index!=53)return -1;
    n=snprintf(output+used,capacity-used,"%s%s\n",debug?" DEBUG1 ":"",debug?debug:"");
    if(n<0 || (size_t)n>=capacity-used)return -1;
    return (int)(used+(size_t)n);
}

static int stream_flow(const char *path)
{
    int fd=-1,waited=0;
    struct stat st;
    const FlowCalibShared *shared=NULL;
    uint32_t owner_pid=0,next_idx=0;
    if(setpriority(PRIO_PROCESS,0,10))perror("viewer scheduling priority");
    while(waited<300) {
        fd=open(path,O_RDONLY);
        if(fd>=0 && !fstat(fd,&st) && st.st_size==(off_t)sizeof(FlowCalibShared)) {
            shared=mmap(NULL,sizeof(FlowCalibShared),PROT_READ,MAP_SHARED,fd,0);
            if(shared!=MAP_FAILED && shared->magic==FLOW_SHM_MAGIC &&
               shared->version==FLOW_SHM_VERSION && shared->owner_pid &&
               !kill((pid_t)shared->owner_pid,0)) break;
            if(shared!=MAP_FAILED)munmap((void *)shared,sizeof(FlowCalibShared));
            shared=NULL;
        }
        if(fd>=0) {close(fd);fd=-1;}
        usleep(10000);
        ++waited;
    }
    if(!shared) {
        fprintf(stderr,"No flow calibration publisher at %s\n",path);
        return 1;
    }
    owner_pid=shared->owner_pid;
    next_idx=shared->write_seq;
    setvbuf(stdout,NULL,_IOLBF,0);
    if(printf("FLOW_CFG align=%u scale=%.6f rot=%.4f delay=%.3f\n",
              shared->configured_alignment,shared->configured_flow_scale,
              shared->configured_rotation_deg,shared->configured_delay_ms)<0) {
        munmap((void *)shared,sizeof(FlowCalibShared));close(fd);return 1;
    }
    for(;;) {
        if(!shared->owner_pid || shared->owner_pid!=owner_pid || kill((pid_t)owner_pid,0))break;
        uint32_t avail=shared->write_seq;
        if(avail<next_idx)next_idx=avail;
        if(avail-next_idx>FLOW_SHM_RING_SIZE)next_idx=avail-FLOW_SHM_RING_SIZE;
        int emitted=0;
        while(next_idx<avail) {
            const FlowCalibSample *slot=&shared->ring[next_idx % FLOW_SHM_RING_SIZE];
            uint32_t s1=slot->seq,s2;
            FlowCalibSample copy;
            __sync_synchronize();
            copy=*slot;
            __sync_synchronize();
            s2=slot->seq;
            if(s1!=s2 || (s1&1U) || s1!=(next_idx+1U)*2U)break;
            if(printf("FLOW %u %llu %llu %llu %llu %.3f %d %d %d %u %u %u %.5f %.5f %.5f %.2f %.2f %.2f\n",
                      next_idx,(unsigned long long)copy.t_us,
                      (unsigned long long)copy.flow_rx_us,(unsigned long long)copy.flow_delta_us,
                      (unsigned long long)copy.range_rx_ms,copy.gyro_sample_ms,
                      copy.flow_x,copy.flow_y,copy.distance_mm,
                      (unsigned)copy.flow_quality,(unsigned)copy.range_quality,(unsigned)copy.flags,
                      copy.gyro_rad_s[0],copy.gyro_rad_s[1],copy.gyro_rad_s[2],
                      copy.att_deg[0],copy.att_deg[1],copy.att_deg[2])<0) {
                munmap((void *)shared,sizeof(FlowCalibShared));close(fd);return 1;
            }
            ++next_idx;
            ++emitted;
        }
        if(!emitted)usleep(2000);
    }
    munmap((void *)shared,sizeof(FlowCalibShared));close(fd);
    return 0;
}

int main(int argc,char **argv)
{
    if(argc>=2 && !strcmp(argv[1],"--flow")) {
        if(argc>3)return 2;
        return stream_flow(argc==3?argv[2]:"/tmp/drone-flow.shm");
    }
    const char *path=argc>1?argv[1]:"/tmp/drone-viewer.shm";
    char *end;
    long every=argc>2?strtol(argv[2],&end,10):8;
    int full=argc>3 && !strcmp(argv[3],"full");
    int fd;
    struct stat st;
    const ViewerShared *shared;
    ViewerShared *copy;
    unsigned char *thumbnail;
    char header[VIEWER_HEADER_BYTES];
    char out_header[VIEWER_HEADER_BYTES];
    DetQualTracker det_qual;
    memset(&det_qual, 0, sizeof(det_qual));
    uint32_t previous=0;
    unsigned seen_frames=0;
    unsigned long long received=milliseconds();
    if(argc>4 || (argc>3 && !full) || every<1 || every>1000 || (argc>2 && *end))return 2;
    if(setpriority(PRIO_PROCESS,0,10))perror("viewer scheduling priority");
    fd=open(path,O_RDONLY);
    if(fd<0 || fstat(fd,&st) || st.st_size!=(off_t)sizeof(ViewerShared)) {
        fprintf(stderr,"No policy viewer publisher; start the updated policy service first\n");return 1;
    }
    shared=mmap(NULL,sizeof(ViewerShared),PROT_READ,MAP_SHARED,fd,0);
    if(shared==MAP_FAILED)return 1;
    if(!shared->owner_pid || kill((pid_t)shared->owner_pid,0)) {
        fprintf(stderr,"Policy viewer owner is not running (pid=%u)\n",shared->owner_pid);
        munmap((void *)shared,sizeof(ViewerShared));close(fd);return 1;
    }
    copy=malloc(sizeof(*copy));if(!copy)return 1;
    thumbnail=malloc(VIEWER_FRAME_BYTES/4);if(!thumbnail)return 1;
    setvbuf(stdout,NULL,_IONBF,0);
    for(;;) {
        uint32_t before=shared->sequence,after;
        if(before && !(before&1) && before!=previous) {
            __sync_synchronize();
            memcpy(copy,shared,sizeof(*copy));
            __sync_synchronize();after=shared->sequence;
            if(before!=after || (after&1))continue;
            if(!copy->owner_pid || kill((pid_t)copy->owner_pid,0)) {
                fprintf(stderr,"Policy viewer owner stopped (pid=%u)\n",copy->owner_pid);break;
            }
            previous=before;received=milliseconds();
            if(copy->header_bytes>=VIEWER_HEADER_BYTES || copy->frame_bytes!=VIEWER_FRAME_BYTES ||
               !copy->header_bytes || copy->header[copy->header_bytes-1]!='\n')break;
            copy->header[copy->header_bytes]='\0';
            det_qual_push_header(&det_qual, copy->header);
            if((seen_frames++)%(unsigned)every==0) {
                if(full) {
                    int hn=inject_det_q(out_header,sizeof(out_header),copy->header,copy->header_bytes,&det_qual);
                    if(hn<0)break;
                    if(fwrite(out_header,1,(size_t)hn,stdout)!=(size_t)hn ||
                       fwrite(copy->frame,1,copy->frame_bytes,stdout)!=copy->frame_bytes)break;
                } else {
                    int n=thumbnail_header(header,sizeof(header),copy->header);
                    if(n<0)break;
                    int hn=inject_det_q(out_header,sizeof(out_header),header,(size_t)n,&det_qual);
                    if(hn<0)break;
                    thumbnail_nv12(copy->frame,thumbnail);
                    if(fwrite(out_header,1,(size_t)hn,stdout)!=(size_t)hn ||
                       fwrite(thumbnail,1,VIEWER_FRAME_BYTES/4,stdout)!=VIEWER_FRAME_BYTES/4)break;
                }
            }
        }
        if(milliseconds()-received>3000) {
            fprintf(stderr,"Policy viewer frames are stale; camera/control not restarted\n");break;
        }
        usleep(5000);
    }
    free(thumbnail);free(copy);munmap((void *)shared,sizeof(ViewerShared));close(fd);
    return 1;
}
