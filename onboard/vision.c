#include "vision.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#define PIXELS (VISION_WIDTH * VISION_HEIGHT)
#define FALLBACK_ERODE 9
#define FALLBACK_WINDOW (FALLBACK_ERODE * 2 + 1)

static uint8_t mask_buf[PIXELS];
static uint8_t seen_buf[PIXELS];
static uint32_t queue_buf[PIXELS];

static int clamp_i(int value, int lo, int hi)
{
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

static void erode_mask_fallback(int width, int height)
{
    int x, y;
    memset(seen_buf, 0, (size_t)width * (size_t)height);
    for (y = 0; y < height; ++y) {
        int count = 0;
        for (x = 0; x < width; ++x) {
            count += mask_buf[(size_t)y * (size_t)width + (size_t)x];
            if (x >= FALLBACK_WINDOW)
                count -= mask_buf[(size_t)y * (size_t)width +
                                  (size_t)(x - FALLBACK_WINDOW)];
            if (x >= FALLBACK_WINDOW - 1)
                seen_buf[(size_t)y * (size_t)width +
                         (size_t)(x - FALLBACK_ERODE)] =
                    (uint8_t)(count == FALLBACK_WINDOW);
        }
    }
    memset(mask_buf, 0, (size_t)width * (size_t)height);
    for (x = 0; x < width; ++x) {
        int count = 0;
        for (y = 0; y < height; ++y) {
            count += seen_buf[(size_t)y * (size_t)width + (size_t)x];
            if (y >= FALLBACK_WINDOW)
                count -= seen_buf[(size_t)(y - FALLBACK_WINDOW) *
                                  (size_t)width + (size_t)x];
            if (y >= FALLBACK_WINDOW - 1)
                mask_buf[(size_t)(y - FALLBACK_ERODE) *
                         (size_t)width + (size_t)x] =
                    (uint8_t)(count == FALLBACK_WINDOW);
        }
    }
}

static int is_yellow(const uint8_t *nv12, int width, int height,
                     int x, int y, float component_mean, const VisionConfig *cfg)
{
    size_t y_size = (size_t)width * (size_t)height;
    size_t uv = y_size + (size_t)(y >> 1) * (size_t)width + (size_t)(x & ~1);
    int yy = nv12[(size_t)y * (size_t)width + (size_t)x];
    int u = nv12[uv];
    int v = nv12[uv + 1];
    return yy >= cfg->yellow_y_min && yy >= component_mean + 10.0f &&
           u <= cfg->yellow_u_max && v >= cfg->yellow_v_min &&
           (v - u) >= -4;
}

void vision_default_config(VisionConfig *cfg)
{
    cfg->dark_y_max = 78;
    cfg->yellow_y_min = 25;
    cfg->yellow_u_max = 130;
    cfg->yellow_v_min = 112;
    cfg->min_area = 90;
    cfg->max_area = PIXELS * 55 / 100;
    cfg->min_aspect = 0.55f;
    cfg->max_aspect = 1.80f;
    cfg->min_fill = 0.72f;
    cfg->min_yellow_ratio = 0.20f;
    cfg->min_contrast = 12.0f;
    cfg->require_lamps = 1;
    cfg->board_width_m = 0.135f;
    cfg->board_height_m = 0.125f;
    cfg->lamp_length_m = 0.056f;
}

typedef struct {
    int x0, y0, x1, y1, area;
    float cx, cy, vx, vy, length, width, mean, purple;
    float quad[8], ends[4];
} Lamp;

/* Project a unit square through the measured four light endpoints. Extrapolate
 * to the board edges using the centred 56mm lights on the 125mm board. */
static int board_geometry(const Lamp *l,const Lamp *r,const VisionConfig *cfg,
                          float board[8],float *cx,float *cy)
{
    float x[4],y[4],dx1,dx2,dy1,dy2,dx3,dy3,det,g=0,h=0,a,b,c,d,e,f;
    float v0,v1,uv[10];
    int k,rev=l->vx*r->vx+l->vy*r->vy<0;
    x[0]=l->ends[0]; y[0]=l->ends[1];
    x[1]=r->ends[rev?2:0]; y[1]=r->ends[rev?3:1];
    x[2]=r->ends[rev?0:2]; y[2]=r->ends[rev?1:3];
    x[3]=l->ends[2]; y[3]=l->ends[3];
    dx1=x[1]-x[2]; dx2=x[3]-x[2]; dx3=x[0]-x[1]+x[2]-x[3];
    dy1=y[1]-y[2]; dy2=y[3]-y[2]; dy3=y[0]-y[1]+y[2]-y[3];
    det=dx1*dy2-dx2*dy1;
    if(fabsf(det)<1.0f || cfg->lamp_length_m<=0 || cfg->board_height_m<=0 ||
       cfg->board_width_m<=0) return 0;
    g=(dx3*dy2-dx2*dy3)/det;
    h=(dx1*dy3-dx3*dy1)/det;
    a=x[1]-x[0]+g*x[1]; b=x[3]-x[0]+h*x[3]; c=x[0];
    d=y[1]-y[0]+g*y[1]; e=y[3]-y[0]+h*y[3]; f=y[0];
    v0=0.5f-cfg->board_height_m/(2*cfg->lamp_length_m);
    v1=1-v0;
    uv[0]=0;uv[1]=v0;uv[2]=1;uv[3]=v0;
    uv[4]=1;uv[5]=v1;uv[6]=0;uv[7]=v1;uv[8]=uv[9]=0.5f;
    for(k=0;k<5;++k) {
        float u=uv[2*k],v=uv[2*k+1],w=g*u+h*v+1;
        float px,py;
        if(w<0.25f || w>4.0f) return 0;
        px=(a*u+b*v+c)/w; py=(d*u+e*v+f)/w;
        if(!isfinite(px) || !isfinite(py))return 0;
        if(k<4){board[2*k]=px;board[2*k+1]=py;}
        else {*cx=px;*cy=py;}
    }
    return 1;
}

/* Bright white cores plus purple/blue halos. Chroma belongs to a 2x2 block. */
static int purple_pixel(const uint8_t *p, int x, int y)
{
    int uv = PIXELS + (y / 2) * VISION_WIDTH + (x & ~1);
    return p[y * VISION_WIDTH + x] >= 45 && p[uv] >= 145 &&
           p[uv + 1] >= 105 && p[uv] - p[uv + 1] >= 15;
}

static int detect_lamp_pair(const uint8_t *p, const VisionConfig *cfg, VisionDetection *out)
{
    Lamp lamps[32];
    int count=0, x, y, i, j;
    float best=0.0f;
    /* NV12 chroma is shared by four pixels. Read and classify it once per
     * cell; retain the original per-pixel luma threshold and scan order. */
    for(y=0;y<VISION_HEIGHT;y+=2) {
        x=0;
#ifdef __ARM_NEON
        for(;x+16<=VISION_WIDTH;x+=16) {
            int at=y*VISION_WIDTH+x,uv=PIXELS+(y/2)*VISION_WIDTH+x;
            uint8x8x2_t chroma=vld2_u8(p+uv);
            uint8x8_t colour=vand_u8(vcge_u8(chroma.val[0],vdup_n_u8(122)),
                                       vcge_u8(chroma.val[1],vdup_n_u8(108)));
            uint8x8x2_t repeated=vzip_u8(colour,colour);
            uint8x16_t mask=vcombine_u8(repeated.val[0],repeated.val[1]);
            vst1q_u8(mask_buf+at,vshrq_n_u8(vandq_u8(mask,
                vcgeq_u8(vld1q_u8(p+at),vdupq_n_u8(190))),7));
            vst1q_u8(mask_buf+at+VISION_WIDTH,vshrq_n_u8(vandq_u8(mask,
                vcgeq_u8(vld1q_u8(p+at+VISION_WIDTH),vdupq_n_u8(190))),7));
        }
#endif
        for(;x<VISION_WIDTH;x+=2) {
            int at=y*VISION_WIDTH+x,uv=PIXELS+(y/2)*VISION_WIDTH+x;
            int colour=p[uv]>=122 && p[uv+1]>=108;
            mask_buf[at] = colour && p[at]>=190;
            mask_buf[at+1] = colour && p[at+1]>=190;
            mask_buf[at+VISION_WIDTH] = colour && p[at+VISION_WIDTH]>=190;
            mask_buf[at+VISION_WIDTH+1] = colour && p[at+VISION_WIDTH+1]>=190;
        }
    }
    for(y=1;y<VISION_HEIGHT-1;++y) for(x=1;x<VISION_WIDTH-1;++x) {
        int start=y*VISION_WIDTH+x, hot=0, n=0;
        /* Most of the image is not a white core. Skip empty runs before
         * setting up component accumulators, without discarding any pixel. */
        if(x+4<=VISION_WIDTH-1) {
            uint32_t four;
            memcpy(&four,mask_buf+start,sizeof(four));
            if(!four){x+=3;continue;}
        }
        if(!mask_buf[start]) continue;
        int x0=x,x1=x,y0=y,y1=y;
        unsigned head=0,tail=0;
        float sx=0,sy=0,sxx=0,syy=0,sxy=0,sum=0;
        float cx,cy,a,b,c,angle,major,minor,length,width,purple=0;
        float t0=1e9f,t1=-1e9f,w0=1e9f,w1=-1e9f,vx,vy;
        Lamp lamp;
        mask_buf[start]=0; queue_buf[tail++]=(uint32_t)start;
        while(head<tail) {
            int q=(int)queue_buf[head++],px=q%VISION_WIDTH,py=q/VISION_WIDTH,k;
            int neighbors[4]={q-1,q+1,q-VISION_WIDTH,q+VISION_WIDTH};
            ++n; sx+=px; sy+=py; sxx+=px*px; syy+=py*py; sxy+=px*py;
            sum+=p[q]; hot+=p[q]>=235;
            if(px<x0)x0=px;
            if(px>x1)x1=px;
            if(py<y0)y0=py;
            if(py>y1)y1=py;
            for(k=0;k<4;++k) {
                int nq=neighbors[k];
                if(nq<0 || nq>=PIXELS || (k==0 && px==0) ||
                   (k==1 && px==VISION_WIDTH-1)) continue;
                if(mask_buf[nq]) {
                    mask_buf[nq]=0; queue_buf[tail++]=(uint32_t)nq;
                }
            }
        }
        if(n<8 || n>2500 || x0<2 || y0<2 || x1>VISION_WIDTH-3 || y1>VISION_HEIGHT-3)
            continue;
        /* Reflections have purple colour but lack a sufficiently bright core. */
        if(sum/n<225.0f || (float)hot/n<0.35f) continue;
        cx=sx/n; cy=sy/n;
        a=fmaxf(0.0f,sxx/n-cx*cx); c=fmaxf(0.0f,syy/n-cy*cy); b=sxy/n-cx*cy;
        major=(a+c+sqrtf((a-c)*(a-c)+4*b*b))*0.5f;
        minor=fmaxf(0.0f,a+c-major);
        length=sqrtf(12.0f*major+1.0f); width=sqrtf(12.0f*minor+1.0f);
        if(length<6.0f || length>145.0f || length/width<2.5f || length/width>35.0f)
            continue;
        for(i=clamp_i(y0-4,0,VISION_HEIGHT-1);i<=clamp_i(y1+4,0,VISION_HEIGHT-1);++i)
            for(j=clamp_i(x0-4,0,VISION_WIDTH-1);j<=clamp_i(x1+4,0,VISION_WIDTH-1);++j)
                purple+=purple_pixel(p,j,i);
        if(purple/length<0.8f) continue;
        angle=0.5f*atan2f(2*b,a-c);
        vx=cosf(angle);vy=sinf(angle);
        if(vy<0 || (fabsf(vy)<0.001f && vx<0)){vx=-vx;vy=-vy;}
        /* Actual projection extrema of core pixels, not an axis-aligned bbox or
         * covariance-derived length, define the rotated corners/endpoints. */
        for(head=0;head<tail;++head) {
            int q=(int)queue_buf[head];
            float px=q%VISION_WIDTH-cx,py=q/VISION_WIDTH-cy;
            float t=px*vx+py*vy,w=-px*vy+py*vx;
            if(t<t0)t0=t;
            if(t>t1)t1=t;
            if(w<w0)w0=w;
            if(w>w1)w1=w;
        }
        t0-=0.5f;t1+=0.5f;w0-=0.5f;w1+=0.5f;
        length=t1-t0;width=w1-w0;
        lamp=(Lamp){x0,y0,x1,y1,n,cx,cy,vx,vy,length,width,sum/n,purple/length,{0},{0}};
        for(i=0;i<4;++i){
            float t=(i==0||i==3)?t0:t1,w=i<2?w0:w1;
            lamp.quad[2*i]=cx+t*vx-w*vy;
            lamp.quad[2*i+1]=cy+t*vy+w*vx;
        }
        for(i=0;i<2;++i){
            float t=i?t1:t0,w=(w0+w1)*0.5f;
            lamp.ends[2*i]=cx+t*vx-w*vy;
            lamp.ends[2*i+1]=cy+t*vy+w*vx;
        }
        if(count<32) lamps[count++]=lamp;
        else {
            int weakest=0;
            for(i=1;i<32;++i) if(lamps[i].area<lamps[weakest].area) weakest=i;
            if(n>lamps[weakest].area) lamps[weakest]=lamp;
        }
    }
    for(i=0;i<count;++i) for(j=i+1;j<count;++j) {
        Lamp *l=&lamps[i],*r=&lamps[j];
        float dx=r->cx-l->cx,dy=r->cy-l->cy,dist=sqrtf(dx*dx+dy*dy);
        float length=(l->length+r->length)*0.5f;
        float ratio=l->length/r->length, align,core,score;
        int dark=0,total=0,k,m;
        float dark_sum=0;
        float board[8],board_cx,board_cy,area=0;
        if(ratio<0.65f || ratio>1.54f || dist/length<0.65f || dist/length>4.0f) continue;
        align=fabsf(l->vx*r->vx+l->vy*r->vy);
        /* Perspective can shear the centre baseline relative to both lamps.
         * Bound this angle using centre distance, not the much shorter light
         * length, so valid slanted pairs do not fail as image roll increases. */
        if(align<0.94f || fabsf(dx*l->vx+dy*l->vy)>0.42f*dist ||
           fabsf(dx*r->vx+dy*r->vy)>0.42f*dist) continue;
        /* Sample a dark rectangle between the lights; never accept lights alone. */
        for(k=0;k<7;++k) for(m=0;m<7;++m) {
            float t=0.2f+0.6f*k/6.0f, along=(m/6.0f-0.5f)*0.8f*length;
            int px=(int)lroundf(l->cx+t*dx+along*l->vx);
            int py=(int)lroundf(l->cy+t*dy+along*l->vy);
            if(px<0 || px>=VISION_WIDTH || py<0 || py>=VISION_HEIGHT) continue;
            ++total; dark+=p[py*VISION_WIDTH+px]<90;
            dark_sum+=p[py*VISION_WIDTH+px];
        }
        if(total<40 || (float)dark/total<0.78f || dark_sum/total>75.0f) continue;
        core=(l->mean+r->mean)*0.5f;
        if(core-dark_sum/total<130.0f) continue;
        if(!board_geometry(l,r,cfg,board,&board_cx,&board_cy))continue;
        score=length*dist*align*(core-dark_sum/total);
        if(score<=best) continue;
        best=score;
        memset(out,0,sizeof(*out)); out->valid=1; out->lamp_pair=1;
        /* A light pair locates a marker centre; it does not prove four board edges. */
        out->quad_ok=0; out->cx=board_cx; out->cy=board_cy;
        out->x0=l->x0<r->x0?l->x0:r->x0; out->y0=l->y0<r->y0?l->y0:r->y0;
        out->x1=l->x1>r->x1?l->x1:r->x1; out->y1=l->y1>r->y1?l->y1:r->y1;
        for(k=0;k<4;++k){
            int next=(k+1)%4;
            area+=board[2*k]*board[2*next+1]-board[2*next]*board[2*k+1];
        }
        out->area=(int)(fabsf(area)*0.5f); out->fill=(float)dark/total;
        memcpy(out->board_quad,board,sizeof(board));
        memcpy(out->lamp_quads,l->quad,sizeof(l->quad));
        memcpy(out->lamp_quads+8,r->quad,sizeof(r->quad));
        out->x0=out->x1=(int)lroundf(board[0]);
        out->y0=out->y1=(int)lroundf(board[1]);
        for(k=1;k<4;++k){
            int bx=(int)lroundf(board[2*k]),by=(int)lroundf(board[2*k+1]);
            if(bx<out->x0)out->x0=bx;
            if(bx>out->x1)out->x1=bx;
            if(by<out->y0)out->y0=by;
            if(by>out->y1)out->y1=by;
        }
        out->contrast=core-dark_sum/total; out->score=score; out->lamp_length_px=length;
        out->lamp_centers[0]=l->cx; out->lamp_centers[1]=l->cy;
        out->lamp_centers[2]=r->cx; out->lamp_centers[3]=r->cy;
        out->lamp_boxes[0]=l->x0; out->lamp_boxes[1]=l->y0;
        out->lamp_boxes[2]=l->x1; out->lamp_boxes[3]=l->y1;
        out->lamp_boxes[4]=r->x0; out->lamp_boxes[5]=r->y0;
        out->lamp_boxes[6]=r->x1; out->lamp_boxes[7]=r->y1;
    }
    return out->valid;
}

static void measure_ring(const uint8_t *nv12, int width, int height,
                         const VisionConfig *cfg, int x0, int y0, int x1, int y1,
                         float component_mean, float *yellow_ratio, float *contrast)
{
    int pad = (x1 - x0 + 1 < y1 - y0 + 1 ? x1 - x0 + 1 : y1 - y0 + 1) / 4;
    int ex0, ey0, ex1, ey1;
    int yellow = 0, count = 0;
    unsigned long sum_y = 0;
    int x, y;

    if (pad < 4) pad = 4;
    if (pad > 24) pad = 24;
    ex0 = clamp_i(x0 - pad, 0, width - 1);
    ey0 = clamp_i(y0 - pad, 0, height - 1);
    ex1 = clamp_i(x1 + pad, 0, width - 1);
    ey1 = clamp_i(y1 + pad, 0, height - 1);

    for (y = ey0; y <= ey1; ++y) {
        for (x = ex0; x <= ex1; ++x) {
            if (x >= x0 && x <= x1 && y >= y0 && y <= y1)
                continue;
            ++count;
            sum_y += nv12[(size_t)y * (size_t)width + (size_t)x];
            yellow += is_yellow(nv12, width, height, x, y, component_mean, cfg);
        }
    }

    if (count == 0) {
        *yellow_ratio = 0.0f;
        *contrast = 0.0f;
    } else {
        *yellow_ratio = (float)yellow / (float)count;
        *contrast = (float)sum_y / (float)count - component_mean;
    }
}

int vision_detect_nv12(const uint8_t *nv12, int width, int height,
                       const VisionConfig *cfg, VisionDetection *out)
{
    size_t n;
    int x, y;
    int histogram[256];
    int cumulative, percentile_target, dynamic_threshold;
    int pass = 0;
    float best_score = 0.0f;
    VisionDetection best;

    memset(out, 0, sizeof(*out));
    memset(&best, 0, sizeof(best));
    if (!nv12 || width != VISION_WIDTH || height != VISION_HEIGHT)
        return -1;

    if(detect_lamp_pair(nv12,cfg,out)) return 0;
    if(cfg->require_lamps) return 0;

    n = (size_t)width * (size_t)height;
    memset(histogram, 0, sizeof(histogram));
    for (y = 0; y < height; ++y)
        for (x = 0; x < width; ++x)
            ++histogram[nv12[(size_t)y * (size_t)width + (size_t)x]];
    percentile_target = (int)(n * 15 / 100);
    cumulative = 0;
    dynamic_threshold = 0;
    for (x = 0; x < 256; ++x) {
        cumulative += histogram[x];
        if (cumulative >= percentile_target) {
            dynamic_threshold = x + 6;
            break;
        }
    }
    if (dynamic_threshold < 24) dynamic_threshold = 24;
    if (dynamic_threshold > cfg->dark_y_max) dynamic_threshold = cfg->dark_y_max;
    for (y = 0; y < height; ++y) {
        for (x = 0; x < width; ++x) {
            size_t i = (size_t)y * (size_t)width + (size_t)x;
            mask_buf[i] = nv12[i] <= dynamic_threshold;
        }
    }
scan_components:
    memset(seen_buf, 0, n);

    for (y = 1; y < height - 1; ++y) {
        for (x = 1; x < width - 1; ++x) {
            size_t start = (size_t)y * (size_t)width + (size_t)x;
            uint32_t head = 0, tail = 0;
            int x0, y0, x1, y1, area = 0;
            unsigned long sum_x = 0, sum_y = 0, sum_luma = 0;
            int bbox_area, bw, bh;
            float fill, yellow_ratio, contrast, score, component_mean;

            if (!mask_buf[start] || seen_buf[start])
                continue;
            seen_buf[start] = 1;
            queue_buf[tail++] = (uint32_t)start;
            x0 = x1 = x;
            y0 = y1 = y;

            while (head < tail) {
                uint32_t p = queue_buf[head++];
                int px = (int)(p % (uint32_t)width);
                int py = (int)(p / (uint32_t)width);
                const int dx[4] = {-1, 1, 0, 0};
                const int dy[4] = {0, 0, -1, 1};
                int k;

                ++area;
                sum_x += (unsigned long)px;
                sum_y += (unsigned long)py;
                sum_luma += nv12[p];
                if (px < x0) x0 = px;
                if (px > x1) x1 = px;
                if (py < y0) y0 = py;
                if (py > y1) y1 = py;

                for (k = 0; k < 4; ++k) {
                    int nx = px + dx[k], ny = py + dy[k];
                    size_t ni;
                    if (nx < 0 || nx >= width || ny < 0 || ny >= height)
                        continue;
                    ni = (size_t)ny * (size_t)width + (size_t)nx;
                    if (mask_buf[ni] && !seen_buf[ni]) {
                        seen_buf[ni] = 1;
                        queue_buf[tail++] = (uint32_t)ni;
                    }
                }
            }

            if (area < cfg->min_area || area > cfg->max_area)
                continue;
            bw = x1 - x0 + 1;
            bh = y1 - y0 + 1;
            if (bw < 8 || bh < 8 || x0 <= 1 || y0 <= 1 ||
                x1 >= width - 2 || y1 >= height - 2)
                continue;
            if ((float)bw / (float)bh < cfg->min_aspect ||
                (float)bw / (float)bh > cfg->max_aspect)
                continue;
            bbox_area = bw * bh;
            fill = (float)area / (float)bbox_area;
            if (fill < cfg->min_fill)
                continue;

            if (pass) {
                int px, py;
                x0 = clamp_i(x0 - FALLBACK_ERODE, 1, width - 2);
                y0 = clamp_i(y0 - FALLBACK_ERODE, 1, height - 2);
                x1 = clamp_i(x1 + FALLBACK_ERODE, 1, width - 2);
                y1 = clamp_i(y1 + FALLBACK_ERODE, 1, height - 2);
                area = 0;
                sum_x = sum_y = sum_luma = 0;
                for (py = y0; py <= y1; ++py) {
                    for (px = x0; px <= x1; ++px) {
                        size_t pi = (size_t)py * (size_t)width + (size_t)px;
                        if (nv12[pi] > dynamic_threshold)
                            continue;
                        ++area;
                        sum_x += (unsigned long)px;
                        sum_y += (unsigned long)py;
                        sum_luma += nv12[pi];
                    }
                }
                bw = x1 - x0 + 1;
                bh = y1 - y0 + 1;
                bbox_area = bw * bh;
                fill = (float)area / (float)bbox_area;
                if (area < cfg->min_area || fill < cfg->min_fill)
                    continue;
            }

            component_mean = (float)sum_luma / (float)area;
            measure_ring(nv12, width, height, cfg, x0, y0, x1, y1,
                         component_mean, &yellow_ratio, &contrast);
            if (yellow_ratio < cfg->min_yellow_ratio ||
                contrast < cfg->min_contrast)
                continue;

            {
                float nx = ((float)(x0 + x1) * 0.5f - (float)width * 0.5f) /
                           ((float)width * 0.5f);
                float ny = ((float)(y0 + y1) * 0.5f - (float)height * 0.5f) /
                           ((float)height * 0.5f);
                float distance = sqrtf(nx * nx + ny * ny);
                float center_weight = 1.0f - 0.35f * (distance > 1.0f ? 1.0f : distance);
                score = (float)area * fill * (0.5f + yellow_ratio) *
                        (contrast > 80.0f ? 80.0f : contrast) * center_weight;
            }
            if (score > best_score) {
                best_score = score;
                best.valid = 1;
                best.quad_ok = fill >= 0.72f && bw >= 15 && bh >= 15;
                best.x0 = x0; best.y0 = y0; best.x1 = x1; best.y1 = y1;
                best.area = area;
                best.cx = (float)sum_x / (float)area;
                best.cy = (float)sum_y / (float)area;
                best.fill = fill;
                best.yellow_ratio = yellow_ratio;
                best.contrast = contrast;
                best.score = score;
            }
        }
    }

    if (pass == 0) {
        erode_mask_fallback(width, height);
        pass = 1;
        goto scan_components;
    }

    *out = best;
    return 0;
}
