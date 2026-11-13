#include <fcntl.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <linux/videodev2.h>
int main(int argc,char **argv) {
 int fd=open(argc>1?argv[1]:"/dev/video12",O_RDWR|O_NONBLOCK);
 enum v4l2_buf_type t=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
 struct v4l2_requestbuffers r;
 if(fd<0){perror("open"); return 1;}
 if(ioctl(fd,VIDIOC_STREAMOFF,&t)<0 && errno!=EINVAL){perror("streamoff");close(fd);return 1;}
 memset(&r,0,sizeof(r)); r.type=t; r.memory=V4L2_MEMORY_MMAP;
 if(ioctl(fd,VIDIOC_REQBUFS,&r)<0){perror("reqbufs");close(fd);return 1;}
 close(fd); return 0;
}
