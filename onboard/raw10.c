#include "raw10.h"
#include <math.h>
#include <string.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

static uint8_t tone[256];

void raw10_init(void)
{
    unsigned i;
    /* SC3336 black level is 64/1024. A fixed square-root display transfer
     * preserves saturated white cores and lifts purple halos; no per-frame AE. */
    for(i=0;i<256;++i)
        tone[i]=(uint8_t)lroundf(255.0f*sqrtf(i>16?(i-16)/239.0f:0.0f));
}

void raw10_unpack4(const uint8_t p[5],uint8_t s[4])
{
    s[0]=(uint8_t)((p[0]>>2)|((p[1]&3)<<6));
    s[1]=(uint8_t)((p[1]>>4)|((p[2]&15)<<4));
    s[2]=(uint8_t)((p[2]>>6)|((p[3]&63)<<2));
    s[3]=p[4];
}

static uint8_t clip(int v) { return v<0?0:v>255?255:(uint8_t)v; }

/* One Bayer cell has one output chroma pair and four equal luma samples.
 * Keep unpacking in the row loop and use paired stores without alignment or
 * aliasing assumptions about the caller's buffers. */
static inline void convert_cell(unsigned blue, unsigned green0,
                                unsigned green1, unsigned red,
                                uint8_t *y0, uint8_t *y1, uint8_t *uv)
{
    int b=tone[blue],r=tone[red],g=(tone[green0]+tone[green1]+1)/2;
    unsigned yy=(77*r+150*g+29*b+128)>>8;
    uint16_t pair=(uint16_t)(yy | (yy<<8));
    uint8_t chroma[2];
    chroma[0]=clip(128+((-43*r-85*g+128*b+128)>>8));
    chroma[1]=clip(128+((128*r-107*g-21*b+128)>>8));
    memcpy(y0,&pair,2);memcpy(y1,&pair,2);memcpy(uv,chroma,2);
}

#ifdef __ARM_NEON
/* Eight Bayer cells at once. Gamma lookup stays scalar; the colour matrix,
 * clipping and duplicated luma/chroma stores are exact integer SIMD. */
static void convert_eight(const uint8_t *top,const uint8_t *bottom,
                          uint8_t *y0,uint8_t *y1,uint8_t *uv)
{
    int16_t red[8],green[8],blue[8];
    unsigned i;
    for(i=0;i<8;i+=2,top+=5,bottom+=5) {
        blue[i]=tone[(top[0]>>2)|((top[1]&3)<<6)];
        red[i]=tone[(bottom[1]>>4)|((bottom[2]&15)<<4)];
        green[i]=(tone[(top[1]>>4)|((top[2]&15)<<4)]+
                  tone[(bottom[0]>>2)|((bottom[1]&3)<<6)]+1)/2;
        blue[i+1]=tone[(top[2]>>6)|((top[3]&63)<<2)];
        red[i+1]=tone[bottom[4]];
        green[i+1]=(tone[top[4]]+tone[(bottom[2]>>6)|((bottom[3]&63)<<2)]+1)/2;
    }
    {
        int16x8_t r=vld1q_s16(red),g=vld1q_s16(green),b=vld1q_s16(blue);
        uint16x8_t yy=vaddq_u16(vreinterpretq_u16_s16(
            vmlaq_n_s16(vmlaq_n_s16(vmulq_n_s16(r,77),g,150),b,29)),vdupq_n_u16(128));
        int16x8_t u=vmlaq_n_s16(vmlaq_n_s16(vmulq_n_s16(r,-43),g,-85),b,128);
        int16x8_t v=vmlaq_n_s16(vmlaq_n_s16(vmulq_n_s16(r,128),g,-107),b,-21);
        uint8x8_t y8=vshrn_n_u16(yy,8);
        uint8x8x2_t repeated=vzip_u8(y8,y8),chroma;
        uint8x16_t y16=vcombine_u8(repeated.val[0],repeated.val[1]);
        /* The pre-round signed sums fit int16. Saturating +128 also handles
         * the sole upper overflow case, which scalar clip maps to 255. */
        u=vaddq_s16(vshrq_n_s16(vqaddq_s16(u,vdupq_n_s16(128)),8),vdupq_n_s16(128));
        v=vaddq_s16(vshrq_n_s16(vqaddq_s16(v,vdupq_n_s16(128)),8),vdupq_n_s16(128));
        chroma.val[0]=vqmovun_s16(u);chroma.val[1]=vqmovun_s16(v);
        vst1q_u8(y0,y16);vst1q_u8(y1,y16);vst2_u8(uv,chroma);
    }
}
#endif

int raw10_to_nv12(const uint8_t *raw,size_t bytes,unsigned stride,
                  unsigned width,unsigned height,uint8_t *nv12)
{
    unsigned x,y;
    if(!raw || !nv12 || !width || !height || width%4 || height%2 ||
       stride<(size_t)width*5/4 || bytes<(size_t)stride*height)return -1;
    for(y=0;y<height;y+=2) {
        const uint8_t *top=raw+(size_t)y*stride,*bottom=top+stride;
        uint8_t *y0=nv12+(size_t)y*width,*y1=y0+width;
        uint8_t *uv=nv12+(size_t)width*height+(size_t)(y/2)*width;
        x=0;
#ifdef __ARM_NEON
        for(;x+16<=width;x+=16,top+=20,bottom+=20)
            convert_eight(top,bottom,y0+x,y1+x,uv+x);
#endif
        for(;x<width;x+=4,top+=5,bottom+=5) {
            convert_cell((top[0]>>2)|((top[1]&3)<<6),
                         (top[1]>>4)|((top[2]&15)<<4),
                         (bottom[0]>>2)|((bottom[1]&3)<<6),
                         (bottom[1]>>4)|((bottom[2]&15)<<4),
                         y0+x,y1+x,uv+x);
            convert_cell((top[2]>>6)|((top[3]&63)<<2),top[4],
                         (bottom[2]>>6)|((bottom[3]&63)<<2),bottom[4],
                         y0+x+2,y1+x+2,uv+x+2);
        }
    }
    return 0;
}
