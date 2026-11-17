/* Read-only shared-frame relay. No camera, UART or policy lifecycle access. */
#define _GNU_SOURCE
#include "viewer_ipc.h"
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <string.h>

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

int main(int argc,char **argv)
{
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
    uint32_t previous=0;
    unsigned long long received=milliseconds();
    if(argc>4 || (argc>3 && !full) || every<1 || every>1000 || (argc>2 && *end))return 2;
    if(setpriority(PRIO_PROCESS,0,10))perror("viewer scheduling priority");
    fd=open(path,O_RDONLY);
    if(fd<0 || fstat(fd,&st) || st.st_size!=(off_t)sizeof(ViewerShared)) {
        fprintf(stderr,"No policy viewer publisher; start the updated policy service first\n");return 1;
    }
    shared=mmap(NULL,sizeof(ViewerShared),PROT_READ,MAP_SHARED,fd,0);
    if(shared==MAP_FAILED)return 1;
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
            if(!copy->owner_pid || kill((pid_t)copy->owner_pid,0))break;
            previous=before;received=milliseconds();
            if(copy->header_bytes>=VIEWER_HEADER_BYTES || copy->frame_bytes!=VIEWER_FRAME_BYTES ||
               !copy->header_bytes || copy->header[copy->header_bytes-1]!='\n')break;
            if(copy->frame_number%(unsigned)every==0) {
                if(full) {
                    if(fwrite(copy->header,1,copy->header_bytes,stdout)!=copy->header_bytes ||
                       fwrite(copy->frame,1,copy->frame_bytes,stdout)!=copy->frame_bytes)break;
                } else {
                    int n=thumbnail_header(header,sizeof(header),copy->header);
                    if(n<0)break;
                    thumbnail_nv12(copy->frame,thumbnail);
                    if(fwrite(header,1,(size_t)n,stdout)!=(size_t)n ||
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
