#include "camera_model.h"
#include "hardware_config.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

void camera_sensor_to_policy_uv(const float sensor_uv[2], float policy_uv[2])
{
#if CAMERA_SENSOR_ROLL_DEG == 180
    policy_uv[0]=-sensor_uv[0]; policy_uv[1]=-sensor_uv[1];
#elif CAMERA_SENSOR_ROLL_DEG == 0
    policy_uv[0]=sensor_uv[0]; policy_uv[1]=sensor_uv[1];
#else
#error "Unsupported camera sensor roll"
#endif
}

/* Rotate undistorted normalized ray from raw sensor coordinates into upright
 * OpenCV camera coordinates (+X right, +Y down) matching target_eskf.c R_bc. */
static void apply_sensor_roll_xy(float xy[2])
{
#if CAMERA_SENSOR_ROLL_DEG == 180
    xy[0] = -xy[0];
    xy[1] = -xy[1];
#elif CAMERA_SENSOR_ROLL_DEG == 0
    (void)xy;
#else
#error "Unsupported camera sensor roll"
#endif
}

static void project(const CameraModel *m, float x, float y, float p[2], float j[3])
{
    const float *d=m->distortion;
    float r2=x*x+y*y, r4=r2*r2, radial=1+d[0]*r2+d[1]*r4+d[4]*r4*r2;
    float gradient=d[0]+2*d[1]*r2+3*d[4]*r4;
    p[0]=x*radial+2*d[2]*x*y+d[3]*(r2+2*x*x);
    p[1]=y*radial+d[2]*(r2+2*y*y)+2*d[3]*x*y;
    j[0]=radial+2*x*x*gradient+2*d[2]*y+6*d[3]*x;
    j[1]=2*x*y*gradient+2*d[2]*x+2*d[3]*y;
    j[2]=radial+2*y*y*gradient+6*d[2]*y+2*d[3]*x;
}

int camera_unproject(const CameraModel *m, float px, float py, float xy[2])
{
    float xd,yd,x,y;
    int iteration;
    if(!isfinite(px) || !isfinite(py) || px<0 || px>m->width-1 ||
       py<0 || py>m->height-1 || !isfinite(m->fx) || !isfinite(m->fy) ||
       m->fx<=0 || m->fy<=0) return -1;
    xd=(px-m->cx)/m->fx;yd=(py-m->cy)/m->fy;
    x=xd;y=yd;
    for(iteration=0;iteration<24;++iteration) {
        float p[2],j[3],ex,ey,error,det,sx,sy,scale=1;
        int step;
        project(m,x,y,p,j);
        ex=p[0]-xd;ey=p[1]-yd;error=ex*ex+ey*ey;
        det=j[0]*j[2]-j[1]*j[1];
        /* A folded/singular mapping has no trustworthy local camera ray. */
        if(!isfinite(error) || !isfinite(det) || det<=1e-8f || j[0]<=0 || j[2]<=0) return -1;
        if(error<1e-14f) {xy[0]=x;xy[1]=y;return 0;}
        sx=(j[2]*ex-j[1]*ey)/det;sy=(j[0]*ey-j[1]*ex)/det;
        for(step=0;step<12;++step) {
            float nx=x-scale*sx,ny=y-scale*sy,np[2],nj[3],ne;
            project(m,nx,ny,np,nj);
            ne=(np[0]-xd)*(np[0]-xd)+(np[1]-yd)*(np[1]-yd);
            if(isfinite(ne) && nx*nx+ny*ny<16 && ne<error) {x=nx;y=ny;break;}
            scale*=0.5f;
        }
        if(step==12)return -1;
    }
    return -1;
}

int camera_model_validate(const CameraModel *m)
{
    int i,x,y;
    if(m->width<2 || m->height<2 || !isfinite(m->fx) || !isfinite(m->fy) ||
       !isfinite(m->cx) || !isfinite(m->cy) ||
       m->fx<=m->width*.15f || m->fx>=m->width*5.0f ||
       m->fy<=m->height*.15f || m->fy>=m->height*5.0f ||
       m->cx<0 || m->cx>=m->width || m->cy<0 || m->cy>=m->height) return -1;
    for(i=0;i<5;++i)if(!isfinite(m->distortion[i]))return -1;
    for(y=0;y<=12;++y)for(x=0;x<=16;++x) {
        float xy[2];
        if(camera_unproject(m,(m->width-1)*x/16.0f,(m->height-1)*y/12.0f,xy))return -1;
    }
    return 0;
}

int camera_model_load(CameraModel *model,const char *path,const char *mode,int width,int height)
{
    CameraModel candidate;
    char magic[32],source_mode[16],stage[16],extra;
    FILE *file=fopen(path,"r");
    int count,trailing;
    if(!file)return -1;
    count=fscanf(file,"%31s %15s %d %d %15s %f %f %f %f %f %f %f %f %f",
                 magic,source_mode,&candidate.width,&candidate.height,stage,
                 &candidate.fx,&candidate.fy,&candidate.cx,&candidate.cy,
                 &candidate.distortion[0],&candidate.distortion[1],&candidate.distortion[2],
                 &candidate.distortion[3],&candidate.distortion[4]);
    trailing=fscanf(file," %c",&extra);
    fclose(file);
    if(count!=14 || trailing!=EOF || strcmp(magic,"DRONE_CAMERA_V1") ||
       (strcmp(source_mode,"raw10") && strcmp(source_mode,"nv12")) ||
       strcmp(source_mode,mode) || strcmp(stage,"bench") ||
       candidate.width!=width || candidate.height!=height || camera_model_validate(&candidate))return -1;
    *model=candidate;
    return 0;
}

static float cross(float ax,float ay,float bx,float by) {return ax*by-ay*bx;}

int camera_measure_lamps(const CameraModel *m,const VisionDetection *d,
                         float lamp_length_m,CameraMeasurement *measurement)
{
    /* Recover the two centreline endpoints of each unchanged detector quad. */
    float e[4][2],length=0,ax,ay,bx,by,det,t,s,cx,cy,depth;
    int lamp,end,i;
    if(!d->valid || d->lamp_pair!=VISION_LAMP_PAIR || !isfinite(lamp_length_m) || lamp_length_m<=0)return -1;
    for(lamp=0;lamp<2;++lamp)for(end=0;end<2;++end) {
        const float *q=d->lamp_quads+8*lamp;
        int a=end?2:0,b=end?4:6;
        if(camera_unproject(m,(q[a]+q[b])*.5f,(q[a+1]+q[b+1])*.5f,e[2*lamp+end]))return -1;
    }
    ax=e[1][0]-e[0][0];ay=e[1][1]-e[0][1];
    bx=e[3][0]-e[2][0];by=e[3][1]-e[2][1];
    if(ax*bx+ay*by<0)for(i=0;i<2;++i) {float tmp=e[2][i];e[2][i]=e[3][i];e[3][i]=tmp;}
    /* Intersect the two diagonals after undistortion. Undistorting the raw
     * detector's already-interpolated centre would retain a distortion bias. */
    ax=e[3][0]-e[0][0];ay=e[3][1]-e[0][1];
    bx=e[1][0]-e[2][0];by=e[1][1]-e[2][1];
    det=cross(ax,ay,bx,by);
    if(!isfinite(det) || fabsf(det)<1e-10f)return -1;
    t=cross(e[2][0]-e[0][0],e[2][1]-e[0][1],bx,by)/det;
    s=cross(e[2][0]-e[0][0],e[2][1]-e[0][1],ax,ay)/det;
    if(t<=0 || t>=1 || s<=0 || s>=1)return -1;
    cx=e[0][0]+t*ax;cy=e[0][1]+t*ay;
    for(lamp=0;lamp<2;++lamp) {
        float dx=e[2*lamp+1][0]-e[2*lamp][0],dy=e[2*lamp+1][1]-e[2*lamp][1];
        float span=sqrtf(dx*dx+dy*dy);
        if(!isfinite(span) || span<1e-6f)return -1;
        length+=span*.5f;
    }
    depth=lamp_length_m/length;
    measurement->xy[0]=cx;measurement->xy[1]=cy;
    measurement->uv[0]=cx/.8540813798f;measurement->uv[1]=-cy/.4804207761f;
    measurement->range_m=depth*sqrtf(1+cx*cx+cy*cy);
    return isfinite(measurement->range_m) && measurement->range_m>0?0:-1;
}

int camera_measure_target(const CameraModel *m,const VisionDetection *d,
                          float lamp_length_m,float board_width_m,CameraMeasurement *out)
{
    float a[2],b[2],span,x,y;
    if(d->lamp_pair!=VISION_POINT_PAIR)return camera_measure_lamps(m,d,lamp_length_m,out);
    if(!d->valid || !isfinite(board_width_m) || board_width_m<=0 ||
       camera_unproject(m,d->lamp_centers[0],d->lamp_centers[1],a) ||
       camera_unproject(m,d->lamp_centers[2],d->lamp_centers[3],b))return -1;
    span=hypotf(a[0]-b[0],a[1]-b[1]);
    if(!isfinite(span) || span<1e-6f)return -1;
    x=(a[0]+b[0])*.5f;y=(a[1]+b[1])*.5f;
    out->xy[0]=x;out->xy[1]=y;
    out->uv[0]=x/.8540813798f;out->uv[1]=-y/.4804207761f;
    out->range_m=board_width_m/span*sqrtf(1+x*x+y*y);
    return isfinite(out->range_m) && out->range_m>0?0:-1;
}

int camera_build_target_measurement(const CameraModel *m,
                                    const VisionDetection *d,
                                    float lamp_length_m, float board_width_m,
                                    double t_exp_ms, float gyro_norm_rad_s,
                                    TargetMeasurement *out)
{
    CameraMeasurement cm;
    if (!m || !d || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->t_exp_ms = t_exp_ms;

    /* Populate Base green guide beacon ray even when red/blue armor is not yet resolved */
    if (d->green_valid) {
        float gxy[2];
        if (camera_unproject(m, d->green_cx, d->green_cy, gxy) == 0) {
            apply_sensor_roll_xy(gxy);
            out->green_valid = 1;
            out->green_norm[0] = gxy[0];
            out->green_norm[1] = gxy[1];
            out->green_px[0] = d->green_cx;
            out->green_px[1] = d->green_cy;
            out->green_box[0] = (float)d->green_x0;
            out->green_box[1] = (float)d->green_y0;
            out->green_box[2] = (float)d->green_x1;
            out->green_box[3] = (float)d->green_y1;
            out->green_area_px = (float)d->green_area;
        }
    }

    if (!d->valid || (d->lamp_pair != VISION_LAMP_PAIR && d->lamp_pair != VISION_POINT_PAIR))
        return out->green_valid ? 0 : -1;
    if (camera_measure_target(m, d, lamp_length_m, board_width_m, &cm) != 0)
        return out->green_valid ? 0 : -1;

    float blur_extra = 1.2f * fmaxf(0.0f, fabsf(gyro_norm_rad_s) - 0.5f);

    if (d->lamp_pair == VISION_LAMP_PAIR) {
        /* Extract undistorted 4 endpoints ordered: [0]=L-top, [1]=L-bot, [2]=R-top, [3]=R-bot
         * in upright OpenCV camera coords (+X right, +Y down). */
        float ep[2][2][2]; /* [lamp][end][xy] */
        float lamp_cx[2];
        for (int lamp = 0; lamp < 2; ++lamp) {
            const float *q = d->lamp_quads + 8 * lamp;
            for (int end = 0; end < 2; ++end) {
                int a = end ? 2 : 0, b = end ? 4 : 6;
                if (camera_unproject(m, (q[a] + q[b]) * 0.5f, (q[a + 1] + q[b + 1]) * 0.5f, ep[lamp][end]) != 0)
                    return -1;
                apply_sensor_roll_xy(ep[lamp][end]);
            }
            /* Ensure end 0 is top (smaller y_cam) and end 1 is bottom (larger y_cam). */
            if (ep[lamp][0][1] > ep[lamp][1][1]) {
                float tx = ep[lamp][0][0], ty = ep[lamp][0][1];
                ep[lamp][0][0] = ep[lamp][1][0]; ep[lamp][0][1] = ep[lamp][1][1];
                ep[lamp][1][0] = tx; ep[lamp][1][1] = ty;
            }
            lamp_cx[lamp] = 0.5f * (ep[lamp][0][0] + ep[lamp][1][0]);
        }
        int li = (lamp_cx[0] <= lamp_cx[1]) ? 0 : 1;
        int ri = 1 - li;
        out->pts_norm[0][0] = ep[li][0][0]; out->pts_norm[0][1] = ep[li][0][1]; /* L-top */
        out->pts_norm[1][0] = ep[li][1][0]; out->pts_norm[1][1] = ep[li][1][1]; /* L-bot */
        out->pts_norm[2][0] = ep[ri][0][0]; out->pts_norm[2][1] = ep[ri][0][1]; /* R-top */
        out->pts_norm[3][0] = ep[ri][1][0]; out->pts_norm[3][1] = ep[ri][1][1]; /* R-bot */

        float sep_dx = d->lamp_centers[2] - d->lamp_centers[0];
        float sep_dy = (d->lamp_centers[3] - d->lamp_centers[1]) * VISION_Y_SCALE;
        float sep_px = hypotf(sep_dx, sep_dy);
        float len_px = d->lamp_length_px;
        /* Rigid aspect ratio gate: 135mm / 56mm = 2.41; allow foreshortening up to ~58 deg */
        if (!(len_px >= 5.0f) || !(sep_px >= 6.0f)) return out->green_valid ? 0 : -1;
        float ratio = sep_px / len_px;
        if (VISION_Y_SCALE > 1.2f && (ratio < 0.95f || ratio > 3.60f)) return out->green_valid ? 0 : -1;

        out->kind = VISION_LAMP_PAIR;
        out->lamp_len_px = len_px;
        out->sep_px = sep_px;
        out->sigma_px = 1.6f + blur_extra;
    } else {
        float a[2], b[2];
        if (camera_unproject(m, d->lamp_centers[0], d->lamp_centers[1], a) != 0 ||
            camera_unproject(m, d->lamp_centers[2], d->lamp_centers[3], b) != 0)
            return -1;
        apply_sensor_roll_xy(a);
        apply_sensor_roll_xy(b);
        if (a[0] <= b[0]) {
            out->pts_norm[0][0] = a[0]; out->pts_norm[0][1] = a[1];
            out->pts_norm[1][0] = b[0]; out->pts_norm[1][1] = b[1];
        } else {
            out->pts_norm[0][0] = b[0]; out->pts_norm[0][1] = b[1];
            out->pts_norm[1][0] = a[0]; out->pts_norm[1][1] = a[1];
        }
        float sep_dx = d->lamp_centers[2] - d->lamp_centers[0];
        float sep_dy = (d->lamp_centers[3] - d->lamp_centers[1]) * VISION_Y_SCALE;
        out->kind = VISION_POINT_PAIR;
        out->lamp_len_px = 0.0f;
        out->sep_px = hypotf(sep_dx, sep_dy);
        out->sigma_px = 3.2f + 1.5f * blur_extra;
    }

    out->valid = 1;
    out->center_norm[0] = cm.xy[0];
    out->center_norm[1] = cm.xy[1];
    apply_sensor_roll_xy(out->center_norm);
    camera_sensor_to_policy_uv(cm.uv, out->uv);
    out->range_m = cm.range_m;
    out->score = d->score;
    out->armor_box[0] = (float)d->x0;
    out->armor_box[1] = (float)d->y0;
    out->armor_box[2] = (float)d->x1;
    out->armor_box[3] = (float)d->y1;
    return 0;
}
