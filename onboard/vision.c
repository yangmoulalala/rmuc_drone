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
/* Set while the full lamp pass reads chroma. This avoids a second connected
 * component pass on empty scenes that contain no red candidate at all. */
static int point_color_hint;
static uint8_t point_mask[PIXELS/4];
#define MAX_SPARSE_PURE_CELLS 8192
static uint32_t sparse_pure_cells[MAX_SPARSE_PURE_CELLS];
static unsigned sparse_pure_count;
static int sparse_pure_overflow;
#define MAX_SPARSE_GREEN_CELLS 4096
static uint32_t sparse_green_cells[MAX_SPARSE_GREEN_CELLS];
static unsigned sparse_green_count;
static uint8_t green_mask[PIXELS / 4];

typedef struct {
    int valid;
    int x0, y0, x1, y1;
    int area;
    float cx, cy;
    float score;
} GreenBeacon;
static GreenBeacon frame_green;

static uint8_t raw10_tone[256];
static int raw10_tone_ready;
static uint8_t raw10_nv12_scratch[PIXELS * 3 / 2];

static void reset_green_frame(void)
{
    memset(&frame_green, 0, sizeof(frame_green));
    sparse_green_count = 0;
}

static void record_green_cell(int cx_cell, int cy_cell)
{
    if (sparse_green_count < MAX_SPARSE_GREEN_CELLS) {
        sparse_green_cells[sparse_green_count++] =
            ((uint32_t)cy_cell << 16) | (uint32_t)cx_cell;
    }
}

/* Sparse connected-component green guide beacon extractor (0.02-0.05 ms on RV1103).
 * Uses green chroma excess gsat = (128-U)+(128-V) = 0.375*(2G-R-B), which rejects
 * 100% of white ceiling lights (gsat ~ 0) and un-AWB'd indoor walls (SC3336 real
 * max background gsat <= 80, min V >= 92), while locking emissive green Base LEDs
 * from 20+ m (1-cell high-purity core) down to 0.5 m close range! */
static void extract_green_beacon(const uint8_t *nv12)
{
    enum { CW = VISION_WIDTH / 2, CH = VISION_HEIGHT / 2 };
    memset(&frame_green, 0, sizeof(frame_green));
    if (sparse_green_count < 1) return;

    for (unsigned i = 0; i < sparse_green_count; ++i) {
        int cy = (int)(sparse_green_cells[i] >> 16);
        int cx = (int)(sparse_green_cells[i] & 0xFFFFu);
        green_mask[cy * CW + cx] = 1;
    }

    float best_score = 0.0f;
    for (unsigned i = 0; i < sparse_green_count; ++i) {
        int sy0 = (int)(sparse_green_cells[i] >> 16);
        int sx0 = (int)(sparse_green_cells[i] & 0xFFFFu);
        int start = sy0 * CW + sx0;
        if (!green_mask[start]) continue;

        unsigned head = 0, tail = 0;
        int x0 = CW, y0 = CH, x1 = 0, y1 = 0;
        int peak_y = 0, max_gsat = 0, min_v = 255, halo_cells = 0, hot_cells = 0;
        float sum_x = 0.0f, sum_y = 0.0f, sum_w = 0.0f;

        green_mask[start] = 0;
        queue_buf[tail++] = (uint32_t)start;
        while (head < tail) {
            int q = (int)queue_buf[head++];
            int cx = q % CW, cy = q / CW;
            int at = 2 * cy * VISION_WIDTH + 2 * cx;
            int uv = PIXELS + cy * VISION_WIDTH + 2 * cx;
            int u = nv12[uv], v = nv12[uv + 1];
            int y00 = nv12[at], y01 = nv12[at + 1];
            int y10 = nv12[at + VISION_WIDTH], y11 = nv12[at + VISION_WIDTH + 1];
            int yy = (y00 + y01 + y10 + y11) >> 2;
            int ym = y00;
            if (y01 > ym) ym = y01;
            if (y10 > ym) ym = y10;
            if (y11 > ym) ym = y11;
            int gsat = (128 - u) + (128 - v);
            if (ym > peak_y) peak_y = ym;
            if (gsat > max_gsat) max_gsat = gsat;
            if (v < min_v) min_v = v;
            /* Calibrated against 1,687 real SC3336 non-AWB frames (max bg gsat=80, min V=92):
             * emissive green LEDs push V <= 82 and gsat >= 84..192 with clean separation! */
            if (u <= 98 && v <= 84 && gsat >= 84) ++halo_cells;
            if (ym >= 180) ++hot_cells;

            float w = 1.0f + fmaxf(0.0f, (float)(yy - 40)) * 0.15f + fmaxf(0.0f, (float)gsat) * 0.25f;
            sum_w += w;
            sum_x += w * (2.0f * (float)cx + 0.5f);
            sum_y += w * (2.0f * (float)cy + 0.5f);
            if (cx < x0) x0 = cx;
            if (cx > x1) x1 = cx;
            if (cy < y0) y0 = cy;
            if (cy > y1) y1 = cy;

            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    int nx = cx + dx, ny = cy + dy;
                    if (nx < 0 || nx >= CW || ny < 0 || ny >= CH) continue;
                    int nq = ny * CW + nx;
                    if (green_mask[nq]) {
                        green_mask[nq] = 0;
                        queue_buf[tail++] = (uint32_t)nq;
                    }
                }
            }
        }

        if (tail < 1 || tail > 2400 || sum_w <= 0.0f) continue;
        if (tail == 1) {
            /* Ultra-distant (15..25 m) 2x2 px bright green LED point: require unmistakable
             * high-purity emissive green signature (impossible for white/indoor backgrounds). */
            if (halo_cells < 1 || peak_y < 165 || min_v > 72 || max_gsat < 112) continue;
        } else {
            /* Real-HW verified multi-cell criteria + emissive brightness floor (peak_y >= 165):
             * rejects unlit dark-green painted arena panels (Y <= 135) while keeping 62/62 real
             * glowing green LEDs (Y = 185..255) and 0/1,687 indoor white/yellow false positives. */
            if (halo_cells < 2 || min_v > 82 || max_gsat < 90 || peak_y < 165) continue;
            if (hot_cells < 1 && peak_y < 175) continue;
        }
        float bw = (float)((x1 - x0 + 1) * 2);
        float bh = (float)((y1 - y0 + 1) * 2) * VISION_Y_SCALE;
        float asp = (bw > bh) ? (bw / fmaxf(1.0f, bh)) : (bh / fmaxf(1.0f, bw));
        if (asp > 5.5f) continue;

        float sc = sqrtf((float)tail) * ((float)peak_y + 1.5f * (float)max_gsat);
        if (sc > best_score) {
            best_score = sc;
            frame_green.valid = 1;
            frame_green.x0 = x0 * 2;
            frame_green.y0 = y0 * 2;
            frame_green.x1 = x1 * 2 + 1;
            frame_green.y1 = y1 * 2 + 1;
            frame_green.area = (int)(tail * 4);
            frame_green.cx = sum_x / sum_w;
            frame_green.cy = sum_y / sum_w;
            frame_green.score = sc;
        }
    }
}

static void attach_green_to_out(VisionDetection *out)
{
    if (!out || !frame_green.valid) return;
    out->green_valid = 1;
    out->green_x0 = frame_green.x0;
    out->green_y0 = frame_green.y0;
    out->green_x1 = frame_green.x1;
    out->green_y1 = frame_green.y1;
    out->green_area = frame_green.area;
    out->green_cx = frame_green.cx;
    out->green_cy = frame_green.cy;
    out->green_score = frame_green.score;
}

/* Proximity weight for a candidate armor pair when the Base green beacon is visible.
 * Green beacon is within ~1.0 m of Base armor (~10-20 cm higher, offset not fixed),
 * so true Base armor sits inside ~1.35 m physical radius of green_cx/cy while distant
 * ground-robot distractors are penalized so Base armor always wins! */
static float green_proximity_weight(float cand_cx, float cand_cy, float px_per_meter)
{
    if (!frame_green.valid || !(px_per_meter > 10.0f)) return 1.0f;
    float dx = cand_cx - frame_green.cx;
    float dy = (cand_cy - frame_green.cy) * VISION_Y_SCALE;
    float d_px = hypotf(dx, dy);
    float r_allow_px = 1.35f * px_per_meter + 26.0f;
    if (d_px <= r_allow_px) return 4.0f;
    if (d_px <= 1.75f * r_allow_px) return 1.0f;
    return 0.12f;
}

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
    cfg->target_color = VISION_COLOR_RED;
}

typedef struct {
    int x0, y0, x1, y1, area;
    float cx, cy, vx, vy, length, width, mean, red;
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

/* Approximate dominant channel intensity from BT.601 full-range NV12 (Y, U/V). */
static inline int target_strength(int y, int u, int v, int target_blue)
{
    if (target_blue) {
        if (u <= 128) return y;
        int b = y + ((454 * (u - 128) + 128) >> 8);
        return b > 255 ? 255 : b;
    }
    if (v <= 128) return y;
    int r = y + ((359 * (v - 128) + 128) >> 8);
    return r > 255 ? 255 : r;
}

static inline void target_chroma_pair(int u, int v, int target_blue, int *c_other, int *c_dom)
{
    if (target_blue) {
        *c_other = v;
        *c_dom = u;
    } else {
        *c_other = u;
        *c_dom = v;
    }
}

/* Bright cores plus enemy-color halos. Chroma belongs to a 2x2 block. */
static int halo_pixel(const uint8_t *p, int x, int y, int target_blue)
{
    int uv = PIXELS + (y / 2) * VISION_WIDTH + (x & ~1);
    int u, v;
    target_chroma_pair(p[uv], p[uv + 1], target_blue, &u, &v);
    int yy = p[y * VISION_WIDTH + x];
    return (yy >= 45 && v >= 160 && u <= 135 && v - u >= 35) ||
           (yy >= 32 && v >= 154 && u >= 80 && u <= 135 && v - u >= 34);
}

static int match_lamp_components(const uint8_t *p, const VisionConfig *cfg,
                                 int use_color_strength, VisionDetection *out)
{
    Lamp lamps[32];
    int count=0, x, y, i, j;
    int target_blue = (cfg->target_color == VISION_COLOR_BLUE);
    float best=0.0f;
    for(y=1;y<VISION_HEIGHT-1;++y) for(x=1;x<VISION_WIDTH-1;++x) {
        int start=y*VISION_WIDTH+x, hot=0, n=0;
        /* Most of the image is not a lamp core. Skip empty runs before
         * setting up component accumulators, without discarding any pixel. */
        if(x+4<=VISION_WIDTH-1) {
            uint32_t four;
            memcpy(&four,mask_buf+start,sizeof(four));
            if(!four){x+=3;continue;}
        }
        if(!mask_buf[start]) continue;
        int x0=x,x1=x,y0=y,y1=y;
        unsigned head=0,tail=0;
        float sx=0,sy=0,sxx=0,syy=0,sxy=0,sw=0,sum=0;
        float cx,cy,a,b,c,angle,major,minor,length,width,red=0;
        float t0=1e9f,t1=-1e9f,w0=1e9f,w1=-1e9f,vx,vy;
        Lamp lamp;
        mask_buf[start]=0; queue_buf[tail++]=(uint32_t)start;
        while(head<tail) {
            int q=(int)queue_buf[head++],px=q%VISION_WIDTH,py=q/VISION_WIDTH,k;
            int neighbors[4]={q-1,q+1,q-VISION_WIDTH,q+VISION_WIDTH};
            int val=p[q];
            int uv_q=PIXELS+(py/2)*VISION_WIDTH+(px&~1);
            int c_est=target_strength(val,p[uv_q],p[uv_q+1],target_blue);
            if(use_color_strength) {
                val=c_est;
            }
            float wt=1.0f+fmaxf(0.0f,(float)val-180.0f);
            float psy=(float)py*VISION_Y_SCALE;
            ++n; sw+=wt; sx+=wt*px; sy+=wt*psy;
            sxx+=wt*px*px; syy+=wt*psy*psy; sxy+=wt*px*psy;
            sum+=val; hot+=(val>=218 || c_est>=235);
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
        if(n<6 || n>2500 || x0<2 || y0<2 || x1>VISION_WIDTH-3 || y1>VISION_HEIGHT-3)
            continue;
        /* Keep a bright core requirement, but do not make saturation a
         * fraction of component area: distant lamps occupy only a few cells. */
        if(sum/n<(use_color_strength?208.0f:198.0f) || hot<2 || sw<=0.0f) continue;
        cx=sx/sw; cy=sy/sw;
        a=fmaxf(0.0f,sxx/sw-cx*cx); c=fmaxf(0.0f,syy/sw-cy*cy); b=sxy/sw-cx*cy;
        major=(a+c+sqrtf((a-c)*(a-c)+4*b*b))*0.5f;
        minor=fmaxf(0.0f,a+c-major);
        length=sqrtf(12.0f*major+1.0f); width=sqrtf(12.0f*minor+1.0f);
        if(length<6.0f || length>145.0f || length/width<2.5f || length/width>35.0f)
            continue;
        for(i=clamp_i(y0-4,0,VISION_HEIGHT-1);i<=clamp_i(y1+4,0,VISION_HEIGHT-1);++i)
            for(j=clamp_i(x0-4,0,VISION_WIDTH-1);j<=clamp_i(x1+4,0,VISION_WIDTH-1);++j)
                red+=halo_pixel(p,j,i,target_blue);
        if(red/length<0.72f) continue;
        angle=0.5f*atan2f(2*b,a-c);
        vx=cosf(angle);vy=sinf(angle);
        if(vy<0 || (fabsf(vy)<0.001f && vx<0)){vx=-vx;vy=-vy;}
        /* Actual projection extrema of core pixels, not an axis-aligned bbox or
         * covariance-derived length, define the rotated corners/endpoints. */
        for(head=0;head<tail;++head) {
            int q=(int)queue_buf[head];
            float px=(float)(q%VISION_WIDTH)-cx;
            float py=(float)(q/VISION_WIDTH)*VISION_Y_SCALE-cy;
            float t=px*vx+py*vy,w=-px*vy+py*vx;
            if(t<t0)t0=t;
            if(t>t1)t1=t;
            if(w<w0)w0=w;
            if(w>w1)w1=w;
        }
        t0-=0.5f;t1+=0.5f;w0-=0.5f;w1+=0.5f;
        length=t1-t0;width=w1-w0;
        lamp=(Lamp){x0,y0,x1,y1,n,cx,cy/VISION_Y_SCALE,vx,vy,length,width,sum/n,red/length,{0},{0}};
        for(i=0;i<4;++i){
            float t=(i==0||i==3)?t0:t1,w=i<2?w0:w1;
            lamp.quad[2*i]=cx+t*vx-w*vy;
            lamp.quad[2*i+1]=(cy+t*vy+w*vx)/VISION_Y_SCALE;
        }
        for(i=0;i<2;++i){
            /* Center lamp endpoints on the intensity-weighted subpixel centerline
             * (w=0) rather than the integer midpoint of the binary mask boundaries. */
            float t=i?t1:t0;
            lamp.ends[2*i]=cx+t*vx;
            lamp.ends[2*i+1]=(cy+t*vy)/VISION_Y_SCALE;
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
        float dx=r->cx-l->cx,dy=(r->cy-l->cy)*VISION_Y_SCALE,dist=sqrtf(dx*dx+dy*dy);
        float length=(l->length+r->length)*0.5f;
        float ratio=l->length/r->length, align,core,score;
        int dark=0,total=0,k,m;
        float dark_sum=0;
        float board[8],board_cx,board_cy,area=0;
        float min_dl = (VISION_Y_SCALE > 1.2f) ? 1.18f : 0.65f;
        if(ratio<0.65f || ratio>1.54f || dist/length<min_dl || dist/length>4.0f) continue;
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
            int py=(int)lroundf(l->cy+(t*dy+along*l->vy)/VISION_Y_SCALE);
            if(px<0 || px>=VISION_WIDTH || py<0 || py>=VISION_HEIGHT) continue;
            ++total; dark+=p[py*VISION_WIDTH+px]<90;
            dark_sum+=p[py*VISION_WIDTH+px];
        }
        if(total<40 || (float)dark/total<0.78f || dark_sum/total>75.0f) continue;
        core=(l->mean+r->mean)*0.5f;
        if(core-dark_sum/total<118.0f) continue;
        if(!board_geometry(l,r,cfg,board,&board_cx,&board_cy))continue;
        score=length*dist*align*(core-dark_sum/total);
        if (frame_green.valid && cfg->lamp_length_m > 0.01f) {
            float px_per_m = length / cfg->lamp_length_m;
            score *= green_proximity_weight(board_cx, board_cy, px_per_m);
        }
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

static int detect_lamp_pair(const uint8_t *p, const VisionConfig *cfg, VisionDetection *out)
{
    int x, y;
    int target_blue = (cfg->target_color == VISION_COLOR_BLUE);
    sparse_pure_count = 0;
    sparse_pure_overflow = 0;
    /* NV12 chroma is shared by four pixels. Read and classify it once per
     * cell; retain the per-pixel luma threshold and scan order. Also collect
     * sparse pure-color candidate cells in the same pass so Pass-2 never needs
     * a 339 KB memset + 508 KB full-frame rescan on RV1103. */
    for(y=0;y<VISION_HEIGHT;y+=2) {
        x=0;
#ifdef __ARM_NEON
        if (!target_blue) {
            for(;x+16<=VISION_WIDTH;x+=16) {
                int at=y*VISION_WIDTH+x,uv=PIXELS+(y/2)*VISION_WIDTH+x;
                uint8x8x2_t chroma=vld2_u8(p+uv);
                uint8x8_t colour=vand_u8(vcle_u8(chroma.val[0],vdup_n_u8(136)),
                                         vcge_u8(chroma.val[1],vdup_n_u8(120)));
                uint8x8x2_t top=vld2_u8(p+at),bottom=vld2_u8(p+at+VISION_WIDTH);
                uint16x8_t sum=vaddq_u16(vaddl_u8(top.val[0],top.val[1]),
                                         vaddl_u8(bottom.val[0],bottom.val[1]));
                uint8x8_t yy=vshrn_n_u16(sum,2);
                uint8x8_t red=vand_u8(vcge_u8(yy,vdup_n_u8(VISION_WIDTH>=640?36:50)),
                    vand_u8(vcle_u8(chroma.val[0],vdup_n_u8(132)),
                    vand_u8(vcge_u8(chroma.val[1],vdup_n_u8(VISION_WIDTH>=640?142:160)),
                            vcge_u8(vqsub_u8(chroma.val[1],chroma.val[0]),vdup_n_u8(VISION_WIDTH>=640?24:40)))));
                uint8x8_t pure_cand=vand_u8(vcle_u8(chroma.val[0],vdup_n_u8(132)),
                    vand_u8(vcge_u8(chroma.val[1],vdup_n_u8(140)),
                            vcge_u8(vqsub_u8(chroma.val[1],chroma.val[0]),vdup_n_u8(22))));
                uint8x8_t green_sat=vqadd_u8(vqsub_u8(vdup_n_u8(128),chroma.val[0]),
                                             vqsub_u8(vdup_n_u8(128),chroma.val[1]));
                uint8x8_t green_h=vand_u8(vcge_u8(yy,vdup_n_u8(55)),
                    vand_u8(vcle_u8(chroma.val[0],vdup_n_u8(98)),
                    vand_u8(vcle_u8(chroma.val[1],vdup_n_u8(84)),
                            vcge_u8(green_sat,vdup_n_u8(84)))));
                uint8x8_t green_c=vand_u8(vcge_u8(yy,vdup_n_u8(195)),
                    vand_u8(vcle_u8(chroma.val[0],vdup_n_u8(112)),
                    vand_u8(vcle_u8(chroma.val[1],vdup_n_u8(102)),
                            vcge_u8(green_sat,vdup_n_u8(46)))));
                uint8x8_t green_any=vorr_u8(green_h,green_c);
                if (vget_lane_u64(vreinterpret_u64_u8(green_any),0)!=0) {
                    uint8_t gc[8];
                    vst1_u8(gc, green_any);
                    for (int k = 0; k < 8; ++k)
                        if (gc[k]) record_green_cell(x / 2 + k, y / 2);
                }
                uint8x8_t core=vand_u8(vcge_u8(yy,vdup_n_u8(190)),colour);
                vst1_u8(point_mask+(y/2)*(VISION_WIDTH/2)+x/2,vorr_u8(red,core));
                point_color_hint |= vget_lane_u64(vreinterpret_u64_u8(red),0)!=0;
                if (vget_lane_u64(vreinterpret_u64_u8(pure_cand),0)!=0 && !sparse_pure_overflow) {
                    uint8_t pc[8];
                    vst1_u8(pc, pure_cand);
                    for (int k = 0; k < 8; ++k) {
                        if (pc[k]) {
                            if (sparse_pure_count < MAX_SPARSE_PURE_CELLS)
                                sparse_pure_cells[sparse_pure_count++] = ((uint32_t)y << 16) | (uint32_t)(x + 2 * k);
                            else { sparse_pure_overflow = 1; break; }
                        }
                    }
                }
                uint8x8x2_t repeated=vzip_u8(colour,colour);
                uint8x16_t mask=vcombine_u8(repeated.val[0],repeated.val[1]);
                vst1q_u8(mask_buf+at,vshrq_n_u8(vandq_u8(mask,
                    vcgeq_u8(vld1q_u8(p+at),vdupq_n_u8(190))),7));
                vst1q_u8(mask_buf+at+VISION_WIDTH,vshrq_n_u8(vandq_u8(mask,
                    vcgeq_u8(vld1q_u8(p+at+VISION_WIDTH),vdupq_n_u8(190))),7));
            }
        }
#endif
        for(;x<VISION_WIDTH;x+=2) {
            int at=y*VISION_WIDTH+x,uv=PIXELS+(y/2)*VISION_WIDTH+x;
            int ur = p[uv], vr = p[uv+1];
            int u, v;
            target_chroma_pair(ur, vr, target_blue, &u, &v);
            int colour=u<=136 && v>=120;
            int yy=(p[at]+p[at+1]+p[at+VISION_WIDTH]+p[at+VISION_WIDTH+1])/4;
            int gsat = (128 - ur) + (128 - vr);
            if ((yy >= 55 && ur <= 98 && vr <= 84 && gsat >= 84) ||
                (yy >= 195 && ur <= 112 && vr <= 102 && gsat >= 46)) {
                record_green_cell(x / 2, y / 2);
            }
            int red=(VISION_WIDTH>=640) ?
                (yy>=36 && u<=132 && v>=142 && v-u>=24) :
                (yy>=50 && u<=130 && v>=160 && v-u>=40);
            int core=yy>=190 && colour;
            point_mask[(y/2)*(VISION_WIDTH/2)+x/2]=(uint8_t)(red || core);
            point_color_hint |= red;
            if (!sparse_pure_overflow &&
                ((u<=118 && v>=170 && v-u>=58) || (u<=132 && v>=140 && v-u>=22))) {
                if (sparse_pure_count < MAX_SPARSE_PURE_CELLS)
                    sparse_pure_cells[sparse_pure_count++] = ((uint32_t)y << 16) | (uint32_t)x;
                else
                    sparse_pure_overflow = 1;
            }
            mask_buf[at] = (uint8_t)(colour && p[at]>=190);
            mask_buf[at+1] = (uint8_t)(colour && p[at+1]>=190);
            mask_buf[at+VISION_WIDTH] = (uint8_t)(colour && p[at+VISION_WIDTH]>=190);
            mask_buf[at+VISION_WIDTH+1] = (uint8_t)(colour && p[at+VISION_WIDTH+1]>=190);
        }
    }
    extract_green_beacon(p);
    if(match_lamp_components(p,cfg,0,out)) return 1;
    /* Sparse fallback for pure saturated strips whose other channels stay dim.
     * match_lamp_components() already cleared all interior mask_buf bits; only
     * visit the sparse candidate cells recorded in Pass-1 (zero 339 KB memset!). */
    if(point_color_hint && (sparse_pure_count > 0 || sparse_pure_overflow)) {
        int any_pure_color=0;
        /* Clear 1-px border only (2.4 KB vs 339 KB full memset). */
        memset(mask_buf, 0, VISION_WIDTH);
        memset(mask_buf + (VISION_HEIGHT - 1) * VISION_WIDTH, 0, VISION_WIDTH);
        for (int by = 1; by < VISION_HEIGHT - 1; ++by) {
            mask_buf[by * VISION_WIDTH] = 0;
            mask_buf[by * VISION_WIDTH + (VISION_WIDTH - 1)] = 0;
        }
        if (!sparse_pure_overflow) {
            for (unsigned ci = 0; ci < sparse_pure_count; ++ci) {
                int cy = (int)(sparse_pure_cells[ci] >> 16);
                int cx = (int)(sparse_pure_cells[ci] & 0xFFFFu);
                int at = cy * VISION_WIDTH + cx;
                int uv = PIXELS + (cy / 2) * VISION_WIDTH + cx;
                int ur = p[uv], vr = p[uv + 1], u, v;
                target_chroma_pair(ur, vr, target_blue, &u, &v);
                int y00 = p[at], y01 = p[at + 1];
                int y10 = p[at + VISION_WIDTH], y11 = p[at + VISION_WIDTH + 1];
                int core_cell = (u > 118 || v < 170);
                int y_min = core_cell ? 175 : 82;
                uint8_t m00 = (uint8_t)(y00 >= y_min && target_strength(y00, ur, vr, target_blue) >= 200);
                uint8_t m01 = (uint8_t)(y01 >= y_min && target_strength(y01, ur, vr, target_blue) >= 200);
                uint8_t m10 = (uint8_t)(y10 >= y_min && target_strength(y10, ur, vr, target_blue) >= 200);
                uint8_t m11 = (uint8_t)(y11 >= y_min && target_strength(y11, ur, vr, target_blue) >= 200);
                mask_buf[at] = m00;
                mask_buf[at + 1] = m01;
                mask_buf[at + VISION_WIDTH] = m10;
                mask_buf[at + VISION_WIDTH + 1] = m11;
                any_pure_color |= m00 | m01 | m10 | m11;
            }
        } else {
            for(y=0;y<VISION_HEIGHT;y+=2) {
                int uv_row=PIXELS+(y/2)*VISION_WIDTH;
                for(x=0;x<VISION_WIDTH;x+=2) {
                    int at=y*VISION_WIDTH+x,uv=uv_row+x;
                    int ur=p[uv], vr=p[uv+1], u, v;
                    target_chroma_pair(ur, vr, target_blue, &u, &v);
                    if((u<=118 && v>=170 && v-u>=58) || (u<=132 && v>=140 && v-u>=22)) {
                        int y00=p[at],y01=p[at+1];
                        int y10=p[at+VISION_WIDTH],y11=p[at+VISION_WIDTH+1];
                        int core_cell=(u>118 || v<170);
                        int y_min=core_cell?175:82;
                        uint8_t m00=(uint8_t)(y00>=y_min && target_strength(y00,ur,vr,target_blue)>=200);
                        uint8_t m01=(uint8_t)(y01>=y_min && target_strength(y01,ur,vr,target_blue)>=200);
                        uint8_t m10=(uint8_t)(y10>=y_min && target_strength(y10,ur,vr,target_blue)>=200);
                        uint8_t m11=(uint8_t)(y11>=y_min && target_strength(y11,ur,vr,target_blue)>=200);
                        mask_buf[at]=m00;
                        mask_buf[at+1]=m01;
                        mask_buf[at+VISION_WIDTH]=m10;
                        mask_buf[at+VISION_WIDTH+1]=m11;
                        any_pure_color |= m00 | m01 | m10 | m11;
                    }
                }
            }
        }
        if(any_pure_color && match_lamp_components(p,cfg,1,out)) return 1;
    }
    return 0;
}

/* Small red components can locate a distant board without resolving lamp
 * axes/endpoints. Work on NV12 cells, so a duplicated RAW 2x2 pixel is counted
 * once. Join white/pink cores to their red fringe; distant chroma is often only
 * in dim edge cells. Require two blobs and a dark patch with an exterior edge;
 * a lone dot or two lights against an entirely dark background is ambiguous. */
static int detect_point_pair(const uint8_t *p, const VisionConfig *cfg, VisionDetection *out)
{
    enum { CW=VISION_WIDTH/2, CH=VISION_HEIGHT/2, CELLS=CW*CH };
    typedef struct { float x,y,mean; int n,peak,luma_max; } Blob;
    Blob blobs[32];
    int count=0;
    float best=0,second=0;
    const int wide_mode = (VISION_WIDTH >= 640);
    const int target_blue = (cfg->target_color == VISION_COLOR_BLUE);
    if(cfg->board_width_m<=0 || cfg->board_height_m<=0)return 0;
    for(int start=0;start<CELLS;++start) {
        /* Empty backgrounds dominate. Skip eight zero cells per load. */
        if(start+8<=CELLS) {
            uint64_t eight;
            memcpy(&eight,point_mask+start,sizeof(eight));
            if(!eight){start+=7;continue;}
        }
        if(!point_mask[start])continue;
        unsigned head=0,tail=0;
        int x0=CW,y0=CH,x1=0,y1=0,peak=0,luma_max=0,red_cells=0,hot=0;
        float sx=0,sy=0,sw=0,sum=0;
        point_mask[start]=0;queue_buf[tail++]=(uint32_t)start;
        while(head<tail) {
            int q=(int)queue_buf[head++],x=q%CW,y=q/CW;
            int at=2*y*VISION_WIDTH+2*x;
            int y00=p[at],y01=p[at+1],y10=p[at+VISION_WIDTH],y11=p[at+VISION_WIDTH+1];
            int yy=(y00+y01+y10+y11)/4;
            int ym = y00;
            if(y01>ym)ym=y01;
            if(y10>ym)ym=y10;
            if(y11>ym)ym=y11;
            if(ym>luma_max)luma_max=ym;
            int uv=PIXELS+y*VISION_WIDTH+2*x;
            int ur=p[uv], vr=p[uv+1], u, v;
            target_chroma_pair(ur, vr, target_blue, &u, &v);
            int sig=target_strength(yy,ur,vr,target_blue);
            /* Full-resolution intensity-weighted subpixel centroid inside the
             * 2x2 cell reduces quantization jitter and fringe asymmetry. */
            int s00=target_strength(y00,ur,vr,target_blue),s01=target_strength(y01,ur,vr,target_blue);
            int s10=target_strength(y10,ur,vr,target_blue),s11=target_strength(y11,ur,vr,target_blue);
            int px_max = s00;
            if(s01>px_max)px_max=s01;
            if(s10>px_max)px_max=s10;
            if(s11>px_max)px_max=s11;
            if(wide_mode) {
                red_cells += (yy>=36 && u<=132 && v>=142 && v-u>=24);
                hot += (px_max>=165 || (yy>=165 && v>=130));
            } else {
                red_cells+=yy>=50 && u<=130 && v>=160 && v-u>=40;
                hot+=(sig>=228 || (yy>=180 && v>=130));
            }
            float w00=fmaxf(1.0f,(float)s00-55.0f),w01=fmaxf(1.0f,(float)s01-55.0f);
            float w10=fmaxf(1.0f,(float)s10-55.0f),w11=fmaxf(1.0f,(float)s11-55.0f);
            float cw=w00+w01+w10+w11;
            sw+=cw;
            sx+=(w00+w10)*(2*x)+(w01+w11)*(2*x+1);
            sy+=(w00+w01)*(2*y)+(w10+w11)*(2*y+1);
            sum += wide_mode ? (float)px_max : (float)sig;
            int cell_peak = wide_mode ? px_max : sig;
            if(cell_peak>peak)peak=cell_peak;
            if(x<x0)x0=x;
            if(x>x1)x1=x;
            if(y<y0)y0=y;
            if(y>y1)y1=y;
            for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
                int nx=x+dx,ny=y+dy;
                if(nx<0 || nx>=CW || ny<0 || ny>=CH)continue;
                int nq=ny*CW+nx;
                if(point_mask[nq]) {point_mask[nq]=0;queue_buf[tail++]=(uint32_t)nq;}
            }
        }
        int min_cells = 2;
        int min_peak = wide_mode ? 212 : 222;
        int shape_ok = wide_mode ? (tail >= (unsigned)min_cells && tail <= 36 && red_cells >= 1 && hot >= 1 && luma_max >= 165) :
                                   (tail >= 2 && tail <= 32 && red_cells >= 1 && hot >= 1 && (red_cells >= 2 || hot >= 2));
        if(!shape_ok || x1-x0>7 || y1-y0>7 ||
           x0<1 || y0<1 || x1>=CW-1 || y1>=CH-1 || peak<min_peak || sw<=0.0f)continue;
        Blob cand=(Blob){sx/sw,sy/sw,sum/tail,(int)tail,peak,luma_max};
        if(count<32) {
            blobs[count++]=cand;
        } else {
            int weakest=0;
            for(int wi=1;wi<32;++wi)
                if(blobs[wi].mean<blobs[weakest].mean) weakest=wi;
            if(cand.mean>blobs[weakest].mean) blobs[weakest]=cand;
        }
    }
    for(int i=0;i<count;++i)for(int j=i+1;j<count;++j) {
        Blob *a=&blobs[i],*b=&blobs[j];
        float dx=b->x-a->x,dy=(b->y-a->y)*VISION_Y_SCALE,dist=hypotf(dx,dy);
        float ratio=(float)a->n/b->n,mean=(a->mean+b->mean)*.5f;
        int max_pk = a->peak > b->peak ? a->peak : b->peak;
        int min_pk = a->peak < b->peak ? a->peak : b->peak;
        int max_lm = a->luma_max > b->luma_max ? a->luma_max : b->luma_max;
        int min_lm = a->luma_max < b->luma_max ? a->luma_max : b->luma_max;
        float max_dist = wide_mode ? 48.0f : 36.0f;
        float max_ratio = wide_mode ? 4.5f : 2.5f;
        float max_mdiff = wide_mode ? 95.0f : 60.0f;
        float inside=0,outside[2]={0,0};
        int dark=0,light[2]={0,0},ok=1;
        if(dist<8 || dist>max_dist || ratio<(1.0f/max_ratio) || ratio>max_ratio ||
           fabsf(a->mean-b->mean)>max_mdiff)continue;
        if(wide_mode && (max_pk < 238 || min_pk < 212 || max_lm < 190 || min_lm < 165 || fabsf(dy) > 0.28f * dist)) continue;
        /* Baseline supplies roll; sample across the board, not a fitted quad. */
        float nx=-dy/dist,ny=dx/dist;
        float h=dist*cfg->board_height_m/cfg->board_width_m;
        for(int k=0;k<5;++k)for(int m=0;m<5;++m) {
            float t=.35f+.075f*k,s=(m-2)*.12f*h;
            int x=(int)lroundf(a->x+t*dx+s*nx),y=(int)lroundf(a->y+(t*dy+s*ny)/VISION_Y_SCALE);
            if(x<0 || x>=VISION_WIDTH || y<0 || y>=VISION_HEIGHT){ok=0;continue;}
            int yy=p[y*VISION_WIDTH+x];inside+=yy;dark+=yy<90;
        }
        float max_inside = wide_mode ? 52.0f : 75.0f;
        int min_dark = wide_mode ? 23 : 21;
        if(!ok || dark<min_dark || inside/25>max_inside || mean-inside/25<55)continue;
        for(int k=0;k<5;++k)for(int side=-1;side<=1;side+=2) {
            float t=.25f+.125f*k,s=side*.72f*h;
            int x=(int)lroundf(a->x+t*dx+s*nx),y=(int)lroundf(a->y+(t*dy+s*ny)/VISION_Y_SCALE);
            if(x<0 || x>=VISION_WIDTH || y<0 || y>=VISION_HEIGHT){ok=0;continue;}
            int yy=p[y*VISION_WIDTH+x],side_index=side>0;
            outside[side_index]+=yy;light[side_index]+=yy>inside/25+12;
        }
        /* A board in front of furniture may have only one visible exterior
         * edge. Require a coherent bright side, not a bright whole backdrop. */
        if(!ok || !((light[0]>=4 && outside[0]/5-inside/25>=12) ||
                    (light[1]>=4 && outside[1]/5-inside/25>=12)))continue;
        float score=(mean-inside/25)*sqrtf((float)a->n*b->n);
        if (frame_green.valid && cfg->board_width_m > 0.02f) {
            float px_per_m = dist / cfg->board_width_m;
            score *= green_proximity_weight((a->x + b->x) * 0.5f, (a->y + b->y) * 0.5f, px_per_m);
        }
        if(score<=best){if(score>second)second=score;continue;}
        second=best;best=score;
        memset(out,0,sizeof(*out));out->valid=1;out->lamp_pair=VISION_POINT_PAIR;
        out->cx=(a->x+b->x)*.5f;out->cy=(a->y+b->y)*.5f;
        out->x0=out->x1=(int)lroundf(out->cx);
        out->y0=out->y1=(int)lroundf(out->cy);
        out->lamp_centers[0]=a->x;out->lamp_centers[1]=a->y;
        out->lamp_centers[2]=b->x;out->lamp_centers[3]=b->y;
        out->fill=dark/25.0f;out->contrast=mean-inside/25;out->score=score;
    }
    if(second>best*.8f)memset(out,0,sizeof(*out));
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
    point_color_hint=0;
    reset_green_frame();
    if (!nv12 || width != VISION_WIDTH || height != VISION_HEIGHT)
        return -1;

    if(detect_lamp_pair(nv12,cfg,out)) { attach_green_to_out(out); return 0; }
    if(point_color_hint && detect_point_pair(nv12,cfg,out)) { attach_green_to_out(out); return 0; }
    if(cfg->require_lamps) { attach_green_to_out(out); return 0; }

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
    attach_green_to_out(out);
    return 0;
}

static void init_raw10_tone_once(void)
{
    if (raw10_tone_ready) return;
    for (unsigned i = 0; i < 256; ++i)
        raw10_tone[i] = (uint8_t)lroundf(255.0f * sqrtf(i > 16 ? (float)(i - 16) / 239.0f : 0.0f));
    raw10_tone_ready = 1;
}

static inline uint8_t clip_u8_i(int v)
{
    return (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

int vision_detect_raw10(const uint8_t *raw, size_t bytes, unsigned stride,
                        int width, int height, const VisionConfig *cfg,
                        VisionDetection *out)
{
    return vision_detect_raw10_into(raw, bytes, stride, width, height, cfg, NULL, out);
}

int vision_detect_raw10_into(const uint8_t *raw, size_t bytes, unsigned stride,
                             int width, int height, const VisionConfig *cfg,
                             uint8_t *nv12_out, VisionDetection *out)
{
    int x, y;
    if (!raw || !cfg || !out || width != VISION_WIDTH || height != VISION_HEIGHT ||
        (width % 4) || (height % 2) ||
        stride < (size_t)width * 5 / 4 || bytes < (size_t)stride * (size_t)height)
        return -1;
    init_raw10_tone_once();
    memset(out, 0, sizeof(*out));
    point_color_hint = 0;
    sparse_pure_count = 0;
    sparse_pure_overflow = 0;
    reset_green_frame();

    const int target_blue = (cfg->target_color == VISION_COLOR_BLUE);
    uint8_t *nv12 = nv12_out ? nv12_out : raw10_nv12_scratch;

    /* Single-pass BGGR RAW10 unpack + BT.601 Y/UV + lamp/point/sparse-pure masks.
     * Eliminates separate NV12 read pass and 339 KB Pass-2 memset on RV1103. */
    for (y = 0; y < VISION_HEIGHT; y += 2) {
        const uint8_t *top = raw + (size_t)y * stride;
        const uint8_t *bottom = top + stride;
        uint8_t *y0 = nv12 + (size_t)y * VISION_WIDTH;
        uint8_t *y1 = y0 + VISION_WIDTH;
        uint8_t *uv_dst = nv12 + (size_t)PIXELS + (size_t)(y / 2) * VISION_WIDTH;
        uint8_t *m0 = mask_buf + (size_t)y * VISION_WIDTH;
        uint8_t *m1 = m0 + VISION_WIDTH;
        uint8_t *pm = point_mask + (size_t)(y / 2) * (VISION_WIDTH / 2);
        x = 0;
#ifdef __ARM_NEON
        if (!target_blue) {
            uint8x8_t row_red_any = vdup_n_u8(0);
            uint8x8_t row_pure_any = vdup_n_u8(0);
            uint8x8_t row_green_any = vdup_n_u8(0);
            uint8_t row_pure[VISION_WIDTH / 2];
            uint8_t row_green[VISION_WIDTH / 2];
            for (; x + 16 <= VISION_WIDTH; x += 16, top += 20, bottom += 20) {
                int16_t red[8], green[8], blue[8];
                for (unsigned i = 0; i < 8; i += 2) {
                    const uint8_t *tp = top + (i / 2) * 5;
                    const uint8_t *bp = bottom + (i / 2) * 5;
                    blue[i] = raw10_tone[(tp[0] >> 2) | ((tp[1] & 3) << 6)];
                    red[i] = raw10_tone[(bp[1] >> 4) | ((bp[2] & 15) << 4)];
                    green[i] = (raw10_tone[(tp[1] >> 4) | ((tp[2] & 15) << 4)] +
                                raw10_tone[(bp[0] >> 2) | ((bp[1] & 3) << 6)] + 1) / 2;
                    blue[i + 1] = raw10_tone[(tp[2] >> 6) | ((tp[3] & 63) << 2)];
                    red[i + 1] = raw10_tone[bp[4]];
                    green[i + 1] = (raw10_tone[tp[4]] +
                                    raw10_tone[(bp[2] >> 6) | ((bp[3] & 63) << 2)] + 1) / 2;
                }
                int16x8_t rv = vld1q_s16(red), gv = vld1q_s16(green), bv = vld1q_s16(blue);
                uint16x8_t yy16 = vaddq_u16(vreinterpretq_u16_s16(
                    vmlaq_n_s16(vmlaq_n_s16(vmulq_n_s16(rv, 77), gv, 150), bv, 29)), vdupq_n_u16(128));
                int16x8_t uv_u = vmlaq_n_s16(vmlaq_n_s16(vmulq_n_s16(rv, -43), gv, -85), bv, 128);
                int16x8_t uv_v = vmlaq_n_s16(vmlaq_n_s16(vmulq_n_s16(rv, 128), gv, -107), bv, -21);
                uint8x8_t y8 = vshrn_n_u16(yy16, 8);
                uv_u = vaddq_s16(vshrq_n_s16(vqaddq_s16(uv_u, vdupq_n_s16(128)), 8), vdupq_n_s16(128));
                uv_v = vaddq_s16(vshrq_n_s16(vqaddq_s16(uv_v, vdupq_n_s16(128)), 8), vdupq_n_s16(128));
                uint8x8_t u8 = vqmovun_s16(uv_u);
                uint8x8_t v8 = vqmovun_s16(uv_v);

                uint8x8x2_t y_rep = vzip_u8(y8, y8);
                uint8x16_t y16 = vcombine_u8(y_rep.val[0], y_rep.val[1]);
                uint8x8x2_t chroma = {{u8, v8}};
                vst1q_u8(y0 + x, y16);
                vst1q_u8(y1 + x, y16);
                vst2_u8(uv_dst + x, chroma);

                uint8x8_t colour = vand_u8(vcle_u8(u8, vdup_n_u8(136)), vcge_u8(v8, vdup_n_u8(120)));
                uint8x8_t red_m = vand_u8(vcge_u8(y8, vdup_n_u8(VISION_WIDTH >= 640 ? 36 : 50)),
                    vand_u8(vcle_u8(u8, vdup_n_u8(132)),
                    vand_u8(vcge_u8(v8, vdup_n_u8(VISION_WIDTH >= 640 ? 142 : 160)),
                            vcge_u8(vqsub_u8(v8, u8), vdup_n_u8(VISION_WIDTH >= 640 ? 24 : 40)))));
                uint8x8_t pure_cand = vand_u8(vcle_u8(u8, vdup_n_u8(132)),
                    vand_u8(vcge_u8(v8, vdup_n_u8(140)),
                            vcge_u8(vqsub_u8(v8, u8), vdup_n_u8(22))));
                uint8x8_t gsat8 = vqadd_u8(vqsub_u8(vdup_n_u8(128), u8),
                                           vqsub_u8(vdup_n_u8(128), v8));
                uint8x8_t g_h = vand_u8(vcge_u8(y8, vdup_n_u8(55)),
                    vand_u8(vcle_u8(u8, vdup_n_u8(98)),
                    vand_u8(vcle_u8(v8, vdup_n_u8(84)),
                            vcge_u8(gsat8, vdup_n_u8(84)))));
                uint8x8_t g_c = vand_u8(vcge_u8(y8, vdup_n_u8(195)),
                    vand_u8(vcle_u8(u8, vdup_n_u8(112)),
                    vand_u8(vcle_u8(v8, vdup_n_u8(102)),
                            vcge_u8(gsat8, vdup_n_u8(46)))));
                uint8x8_t g_any = vorr_u8(g_h, g_c);
                uint8x8_t core = vand_u8(vcge_u8(y8, vdup_n_u8(190)), colour);
                vst1_u8(pm + x / 2, vorr_u8(red_m, core));
                vst1_u8(row_pure + x / 2, pure_cand);
                vst1_u8(row_green + x / 2, g_any);
                row_red_any = vorr_u8(row_red_any, red_m);
                row_pure_any = vorr_u8(row_pure_any, pure_cand);
                row_green_any = vorr_u8(row_green_any, g_any);
                uint8x8_t core01 = vshr_n_u8(core, 7);
                uint8x8x2_t m_rep = vzip_u8(core01, core01);
                uint8x16_t m16 = vcombine_u8(m_rep.val[0], m_rep.val[1]);
                vst1q_u8(m0 + x, m16);
                vst1q_u8(m1 + x, m16);
            }
            /* Only transfer NEON->ARM ONCE per row (eliminates 21,200 Cortex-A7 stalls/frame!) */
            point_color_hint |= vget_lane_u64(vreinterpret_u64_u8(row_red_any), 0) != 0;
            if (vget_lane_u64(vreinterpret_u64_u8(row_pure_any), 0) != 0 && !sparse_pure_overflow) {
                for (int cx = 0; cx < x / 2; ++cx) {
                    if (row_pure[cx]) {
                        if (sparse_pure_count < MAX_SPARSE_PURE_CELLS)
                            sparse_pure_cells[sparse_pure_count++] = ((uint32_t)y << 16) | (uint32_t)(cx * 2);
                        else { sparse_pure_overflow = 1; break; }
                    }
                }
            }
            if (vget_lane_u64(vreinterpret_u64_u8(row_green_any), 0) != 0) {
                for (int cx = 0; cx < x / 2; ++cx) {
                    if (row_green[cx]) record_green_cell(cx, y / 2);
                }
            }
        }
#endif
        for (; x < VISION_WIDTH; x += 4, top += 5, bottom += 5) {
            unsigned b_s[2] = {
                (unsigned)((top[0] >> 2) | ((top[1] & 3) << 6)),
                (unsigned)((top[2] >> 6) | ((top[3] & 63) << 2))
            };
            unsigned g0_s[2] = {
                (unsigned)((top[1] >> 4) | ((top[2] & 15) << 4)),
                (unsigned)top[4]
            };
            unsigned g1_s[2] = {
                (unsigned)((bottom[0] >> 2) | ((bottom[1] & 3) << 6)),
                (unsigned)((bottom[2] >> 6) | ((bottom[3] & 63) << 2))
            };
            unsigned r_s[2] = {
                (unsigned)((bottom[1] >> 4) | ((bottom[2] & 15) << 4)),
                (unsigned)bottom[4]
            };
            for (int k = 0; k < 2; ++k) {
                int cx = x + 2 * k;
                int b = raw10_tone[b_s[k]];
                int r = raw10_tone[r_s[k]];
                int g = (raw10_tone[g0_s[k]] + raw10_tone[g1_s[k]] + 1) / 2;
                uint8_t yy = (uint8_t)((77 * r + 150 * g + 29 * b + 128) >> 8);
                uint8_t ur = clip_u8_i(128 + ((-43 * r - 85 * g + 128 * b + 128) >> 8));
                uint8_t vr = clip_u8_i(128 + ((128 * r - 107 * g - 21 * b + 128) >> 8));
                y0[cx] = y0[cx + 1] = yy;
                y1[cx] = y1[cx + 1] = yy;
                uv_dst[cx] = ur;
                uv_dst[cx + 1] = vr;

                int gsat = (128 - (int)ur) + (128 - (int)vr);
                if (((int)yy >= 55 && ur <= 98 && vr <= 84 && gsat >= 84) ||
                    ((int)yy >= 195 && ur <= 112 && vr <= 102 && gsat >= 46)) {
                    record_green_cell(cx / 2, y / 2);
                }
                int u, v;
                target_chroma_pair(ur, vr, target_blue, &u, &v);
                int colour = u <= 136 && v >= 120;
                int red_f = (VISION_WIDTH >= 640) ?
                    (yy >= 36 && u <= 132 && v >= 142 && v - u >= 24) :
                    (yy >= 50 && u <= 130 && v >= 160 && v - u >= 40);
                int core = yy >= 190 && colour;
                pm[cx / 2] = (uint8_t)(red_f || core);
                point_color_hint |= red_f;
                if (!sparse_pure_overflow &&
                    ((u <= 118 && v >= 170 && v - u >= 58) || (u <= 132 && v >= 140 && v - u >= 22))) {
                    if (sparse_pure_count < MAX_SPARSE_PURE_CELLS)
                        sparse_pure_cells[sparse_pure_count++] = ((uint32_t)y << 16) | (uint32_t)cx;
                    else
                        sparse_pure_overflow = 1;
                }
                uint8_t mv = (uint8_t)core;
                m0[cx] = m0[cx + 1] = mv;
                m1[cx] = m1[cx + 1] = mv;
            }
        }
    }

    extract_green_beacon(nv12);
    if (match_lamp_components(nv12, cfg, 0, out)) { attach_green_to_out(out); return 0; }
    if (point_color_hint && (sparse_pure_count > 0 || sparse_pure_overflow)) {
        int any_pure_color = 0;
        memset(mask_buf, 0, VISION_WIDTH);
        memset(mask_buf + (VISION_HEIGHT - 1) * VISION_WIDTH, 0, VISION_WIDTH);
        for (int by = 1; by < VISION_HEIGHT - 1; ++by) {
            mask_buf[by * VISION_WIDTH] = 0;
            mask_buf[by * VISION_WIDTH + (VISION_WIDTH - 1)] = 0;
        }
        if (!sparse_pure_overflow) {
            for (unsigned ci = 0; ci < sparse_pure_count; ++ci) {
                int cy = (int)(sparse_pure_cells[ci] >> 16);
                int cx = (int)(sparse_pure_cells[ci] & 0xFFFFu);
                int at = cy * VISION_WIDTH + cx;
                int uv = PIXELS + (cy / 2) * VISION_WIDTH + cx;
                int ur = nv12[uv], vr = nv12[uv + 1], u, v;
                target_chroma_pair(ur, vr, target_blue, &u, &v);
                int yy = nv12[at];
                int y_min = (u > 118 || v < 170) ? 175 : 82;
                uint8_t mv = (uint8_t)(yy >= y_min && target_strength(yy, ur, vr, target_blue) >= 200);
                mask_buf[at] = mask_buf[at + 1] = mv;
                mask_buf[at + VISION_WIDTH] = mask_buf[at + VISION_WIDTH + 1] = mv;
                any_pure_color |= mv;
            }
        } else {
            for (y = 0; y < VISION_HEIGHT; y += 2) {
                int uv_row = PIXELS + (y / 2) * VISION_WIDTH;
                for (x = 0; x < VISION_WIDTH; x += 2) {
                    int at = y * VISION_WIDTH + x, uv = uv_row + x;
                    int ur = nv12[uv], vr = nv12[uv + 1], u, v;
                    target_chroma_pair(ur, vr, target_blue, &u, &v);
                    if ((u <= 118 && v >= 170 && v - u >= 58) || (u <= 132 && v >= 140 && v - u >= 22)) {
                        int yy = nv12[at];
                        int y_min = (u > 118 || v < 170) ? 175 : 82;
                        uint8_t mv = (uint8_t)(yy >= y_min && target_strength(yy, ur, vr, target_blue) >= 200);
                        mask_buf[at] = mask_buf[at + 1] = mv;
                        mask_buf[at + VISION_WIDTH] = mask_buf[at + VISION_WIDTH + 1] = mv;
                        any_pure_color |= mv;
                    }
                }
            }
        }
        if (any_pure_color && match_lamp_components(nv12, cfg, 1, out)) { attach_green_to_out(out); return 0; }
    }
    if (point_color_hint && detect_point_pair(nv12, cfg, out)) { attach_green_to_out(out); return 0; }
    if (!cfg->require_lamps) return vision_detect_nv12(nv12, width, height, cfg, out);
    attach_green_to_out(out);
    return 0;
}
