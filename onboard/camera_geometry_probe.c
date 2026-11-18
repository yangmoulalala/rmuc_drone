/* Offline geometry probe: never opens the camera, UART or flight controller. */
#include "camera_model.h"
#include <stdio.h>
#include <string.h>

int main(int argc,char **argv)
{
    CameraModel model;
    CameraMeasurement result;
    VisionConfig config;
    VisionDetection detection;
    static unsigned char frame[VISION_WIDTH*VISION_HEIGHT*3/2];
    FILE *file;
    int valid;
    if(argc!=4 || camera_model_load(&model,argv[1],argv[2],VISION_WIDTH,VISION_HEIGHT)) {
        fprintf(stderr,"Usage: camera_geometry_probe BENCH_MODEL raw10|nv12 FRAME.nv12\n");return 2;
    }
    file=fopen(argv[3],"rb");
    if(!file)return 2;
    valid=fread(frame,1,sizeof(frame),file)==sizeof(frame) && fgetc(file)==EOF;
    fclose(file);
    if(!valid)return 2;
    vision_default_config(&config);
    vision_detect_nv12(frame,VISION_WIDTH,VISION_HEIGHT,&config,&detection);
    valid=camera_measure_target(&model,&detection,config.lamp_length_m,config.board_width_m,&result)==0;
    printf("{\"target_valid\":%d,\"geometry_valid\":%d,\"camera_calibrated\":false,"
           "\"stage\":\"bench\",\"point_only\":%d,\"raw_center\":[%.6f,%.6f]",
           detection.valid,valid,detection.lamp_pair==VISION_POINT_PAIR,detection.cx,detection.cy);
    if(valid)printf(",\"ray_xy\":[%.9g,%.9g],\"uv\":[%.9g,%.9g],\"range_m\":%.9g",
                    result.xy[0],result.xy[1],result.uv[0],result.uv[1],result.range_m);
    printf("}\n");
    return 0;
}
