#define _GNU_SOURCE
#include "viewer_ipc.h"
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

int viewer_publisher_open(ViewerPublisher *p, const char *path)
{
    p->fd=-1; p->shared=NULL;
    if(!path)return 0;
    p->fd=open(path,O_CREAT | O_RDWR,0600);
    if(p->fd<0)return -1;
    if(ftruncate(p->fd,sizeof(ViewerShared))) {close(p->fd);p->fd=-1;return -1;}
    p->shared=mmap(NULL,sizeof(ViewerShared),PROT_READ | PROT_WRITE,MAP_SHARED,p->fd,0);
    if(p->shared==MAP_FAILED) {p->shared=NULL;close(p->fd);p->fd=-1;return -1;}
    memset(p->shared,0,sizeof(*p->shared));
    p->shared->owner_pid=(uint32_t)getpid();
    return 0;
}

void viewer_publisher_close(ViewerPublisher *p)
{
    if(p->shared) {
        p->shared->owner_pid=0;
        __sync_synchronize();
        munmap(p->shared,sizeof(ViewerShared));p->shared=NULL;
    }
    if(p->fd>=0)close(p->fd);
    p->fd=-1;
}

int viewer_frame_header(char *header, size_t size, unsigned number,
                        const VisionDetection *d, const char *debug_json)
{
    int i,n;
    size_t used;
    n=snprintf(header,size,
        "FRAME %u %d %d %d %d %d %.3f %.3f %d %.4f %.4f %.3f %d"
        " %d %.3f %.3f %.3f %.3f %.3f %d %d %d %d %d %d %d %d GEOM2",
        number,d->valid,d->x0,d->y0,d->x1,d->y1,d->cx,d->cy,d->area,d->fill,
        d->yellow_ratio,d->contrast,VIEWER_FRAME_BYTES,d->lamp_pair,d->lamp_length_px,
        d->lamp_centers[0],d->lamp_centers[1],d->lamp_centers[2],d->lamp_centers[3],
        d->lamp_boxes[0],d->lamp_boxes[1],d->lamp_boxes[2],d->lamp_boxes[3],
        d->lamp_boxes[4],d->lamp_boxes[5],d->lamp_boxes[6],d->lamp_boxes[7]);
    if(n<0 || (size_t)n>=size)return -1;
    used=(size_t)n;
    for(i=0;i<24;++i) {
        float value=i<16?d->lamp_quads[i]:d->board_quad[i-16];
        n=snprintf(header+used,size-used," %.3f",value);
        if(n<0 || (size_t)n>=size-used)return -1;
        used+=(size_t)n;
    }
    n=snprintf(header+used,size-used,"%s%s\n",debug_json?" DEBUG1 ":"",debug_json?debug_json:"");
    if(n<0 || (size_t)n>=size-used)return -1;
    return (int)(used+(size_t)n);
}

void viewer_publish(ViewerPublisher *p, const unsigned char *data,
                    unsigned number, const VisionDetection *d, const char *debug_json)
{
    char header[VIEWER_HEADER_BYTES];
    int n;
    uint32_t sequence;
    if(!p->shared)return;
    n=viewer_frame_header(header,sizeof(header),number,d,debug_json);
    if(n<0)return;
    sequence=p->shared->sequence;
    p->shared->sequence=sequence+1;
    __sync_synchronize();
    memcpy(p->shared->header,header,(size_t)n);
    memcpy(p->shared->frame,data,VIEWER_FRAME_BYTES);
    p->shared->header_bytes=(uint32_t)n;
    p->shared->frame_bytes=VIEWER_FRAME_BYTES;
    p->shared->frame_number=number;
    __sync_synchronize();
    p->shared->sequence=sequence+2;
}

int flow_calib_publisher_open(FlowCalibPublisher *p, const char *path,
                              uint32_t alignment, float flow_scale,
                              float rotation_deg, float delay_ms)
{
    p->fd=-1; p->shared=NULL;
    if(!path)return 0;
    p->fd=open(path,O_CREAT | O_RDWR,0600);
    if(p->fd<0)return -1;
    if(ftruncate(p->fd,sizeof(FlowCalibShared))) {close(p->fd);p->fd=-1;return -1;}
    p->shared=mmap(NULL,sizeof(FlowCalibShared),PROT_READ | PROT_WRITE,MAP_SHARED,p->fd,0);
    if(p->shared==MAP_FAILED) {p->shared=NULL;close(p->fd);p->fd=-1;return -1;}
    memset(p->shared,0,sizeof(*p->shared));
    p->shared->magic=FLOW_SHM_MAGIC;
    p->shared->version=FLOW_SHM_VERSION;
    p->shared->configured_alignment=alignment;
    p->shared->configured_flow_scale=flow_scale;
    p->shared->configured_rotation_deg=rotation_deg;
    p->shared->configured_delay_ms=delay_ms;
    __sync_synchronize();
    p->shared->owner_pid=(uint32_t)getpid();
    return 0;
}

void flow_calib_publisher_close(FlowCalibPublisher *p)
{
    if(p->shared) {
        p->shared->owner_pid=0;
        __sync_synchronize();
        munmap(p->shared,sizeof(FlowCalibShared));p->shared=NULL;
    }
    if(p->fd>=0)close(p->fd);
    p->fd=-1;
}

void flow_calib_publish(FlowCalibPublisher *p, const FlowCalibSample *sample)
{
    uint32_t idx;
    FlowCalibSample *slot;
    uint32_t base_seq;
    if(!p->shared || !sample)return;
    idx=p->shared->write_seq;
    slot=&p->shared->ring[idx % FLOW_SHM_RING_SIZE];
    base_seq=(idx+1U)*2U;
    slot->seq=base_seq-1U;
    __sync_synchronize();
    *slot=*sample;
    slot->seq=base_seq-1U;
    __sync_synchronize();
    slot->seq=base_seq;
    __sync_synchronize();
    p->shared->write_seq=idx+1U;
}
