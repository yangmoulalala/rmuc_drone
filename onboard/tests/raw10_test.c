#include "raw10.h"
#include "vision.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define CHECK(x) do { if(!(x)){fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);return 1;} }while(0)

/* Independent bit-at-a-time encoder exercises CIF endianness, including the
 * low bits that must not contaminate the next pixel. */
static void pack(uint8_t p[5],const unsigned s[4])
{
    unsigned i,b;memset(p,0,5);
    for(i=0;i<4;++i)for(b=0;b<10;++b)
        p[(10*i+b)/8]|=((s[i]>>b)&1)<<((10*i+b)%8);
}
/* Decode individual bits independently of the optimized group/SIMD path. */
static unsigned sample8(const uint8_t *row,unsigned x)
{
    unsigned bit,value=0;
    for(bit=0;bit<10;++bit)
        value|=((row[(x*10+bit)/8]>>((x*10+bit)%8))&1)<<bit;
    return value>>2;
}
static uint8_t clipped(int x){return x<0?0:x>255?255:(uint8_t)x;}
static int compare_conversion(void)
{
    static const unsigned widths[]={4,12,16,20,320,640};
    unsigned seed=0x317a99u,case_no;
    uint8_t gamma[256];
    for(case_no=0;case_no<256;++case_no)
        gamma[case_no]=(uint8_t)lroundf(255*sqrtf(case_no>16?(case_no-16)/239.0f:0));
    for(case_no=0;case_no<30;++case_no) {
        unsigned w=case_no>=24?20:widths[case_no%6],h=case_no<12?6:48,stride=w*5/4+13;
        size_t bytes=(size_t)stride*h,n=(size_t)w*h*3/2,i;
        uint8_t *storage=malloc(bytes+1),*result=malloc(n+1),*expected=calloc(n,1);
        uint8_t *raw,*out;
        unsigned x,y;
        CHECK(storage && result && expected);
        raw=storage+1;out=result+1;
        raw=storage+1;out=result+1;
        raw=storage+1;out=result+1;
        for(i=0;i<bytes;++i){seed=1664525u*seed+1013904223u;raw[i]=(uint8_t)(seed>>24);}
        if(case_no>=24) {
            unsigned c=case_no-24,red=(c==1 || c==3)?1023:64;
            unsigned blue=(c==0 || c==3)?1023:64,green=(c==2 || c==3)?1023:64;
            unsigned top[4]={blue,green,blue,green},bottom[4]={green,red,green,red};
            for(y=0;y<h;y+=2)for(x=0;x<w;x+=4) {
                pack(raw+(size_t)y*stride+x*5/4,top);
                pack(raw+(size_t)(y+1)*stride+x*5/4,bottom);
            }
        }
        CHECK(raw10_to_nv12(raw,bytes,stride,w,h,out)==0);
        for(y=0;y<h;y+=2)for(x=0;x<w;x+=2) {
            const uint8_t *top=raw+(size_t)y*stride,*bottom=top+stride;
            int b=gamma[sample8(top,x)],r=gamma[sample8(bottom,x+1)];
            int g=(gamma[sample8(top,x+1)]+gamma[sample8(bottom,x)]+1)/2;
            uint8_t yy=(77*r+150*g+29*b+128)>>8;
            size_t at=(size_t)y*w+x,uv=(size_t)w*h+(size_t)(y/2)*w+x;
            expected[at]=expected[at+1]=expected[at+w]=expected[at+w+1]=yy;
            expected[uv]=clipped(128+((-43*r-85*g+128*b+128)>>8));
            expected[uv+1]=clipped(128+((128*r-107*g-21*b+128)>>8));
        }
        CHECK(!memcmp(out,expected,n));
        free(storage);free(result);free(expected);
    }
    return 0;
}

int main(int argc,char **argv)
{
    uint8_t raw[32],out[12],again[12],decoded[4],p[5];
    unsigned values[4]={0,341,682,1023},top[4]={64,64,64,1023};
    unsigned bottom[4]={64,1023,1023,64};
    unsigned i;FILE *f;uint8_t *frame,*nv12;
    VisionConfig cfg;VisionDetection d;
    pack(p,values);raw10_unpack4(p,decoded);
    for(i=0;i<4;++i)CHECK(decoded[i]==values[i]/4);
    memset(raw,0,sizeof(raw));pack(raw,top);pack(raw+16,bottom);
    raw10_init();CHECK(compare_conversion()==0);CHECK(raw10_to_nv12(raw,sizeof(raw),16,4,2,out)==0);
    /* First BGGR cell is pure red; second is green. */
    CHECK(out[0]==77 && out[1]==77 && out[4]==77 && out[5]==77);
    CHECK(out[2]==149 && out[3]==149 && out[6]==149 && out[7]==149);
    CHECK(out[8]==85 && out[9]==255 && out[10]==43 && out[11]==21);
    memset(raw+5,255,11);memset(raw+21,255,11);
    CHECK(raw10_to_nv12(raw,sizeof(raw),16,4,2,again)==0);
    CHECK(!memcmp(out,again,sizeof(out)));
    CHECK(raw10_to_nv12(raw,31,16,4,2,out)==-1);
    CHECK(raw10_to_nv12(raw,sizeof(raw),4,4,2,out)==-1);
    CHECK(raw10_to_nv12(raw,sizeof(raw),16,3,2,out)==-1);
    CHECK(raw10_to_nv12(raw,sizeof(raw),16,4,1,out)==-1);
    CHECK(argc==2);f=fopen(argv[1],"rb");CHECK(f);
    frame=malloc(512*240);nv12=malloc(320*240*3/2);CHECK(frame && nv12);
    CHECK(fread(frame,1,512*240,f)==512*240);fclose(f);
    CHECK(raw10_to_nv12(frame,512*240,512,320,240,nv12)==0);
    /* Legacy purple-lamp capture must decode cleanly and be rejected by the
     * red-lamp detector. */
    vision_default_config(&cfg);vision_detect_nv12(nv12,320,240,&cfg,&d);
    CHECK(!d.valid);
    /* Synthesize a BGGR RAW10 black board with two vertical red-white strips
     * and verify full raw10_to_nv12 -> vision_detect_nv12 detection. */
    {
        unsigned x,y;
        memset(frame,0,512*240);
        for(y=0;y<240;y+=2)for(x=0;x<320;x+=4) {
            unsigned top_row[4],bot_row[4],k;
            for(k=0;k<2;++k) {
                int cx=(int)(x+2*k),cy=(int)y;
                int in_board=cx>=124 && cx<=196 && cy>=76 && cy<=144;
                int in_halo=(abs(cx-135)<=5 || abs(cx-185)<=5) && abs(cy-110)<=18;
                int in_core=(abs(cx-135)<=2 || abs(cx-185)<=2) && abs(cy-110)<=15;
                unsigned r=320,g=320,b=320;
                if(in_board){r=72;g=72;b=72;}
                if(in_halo){r=680;g=84;b=84;}
                if(in_core){r=1023;g=1023;b=1023;}
                top_row[2*k]=b; top_row[2*k+1]=g;
                bot_row[2*k]=g; bot_row[2*k+1]=r;
            }
            pack(frame+(size_t)y*512+x*5/4,top_row);
            pack(frame+(size_t)(y+1)*512+x*5/4,bot_row);
        }
        CHECK(raw10_to_nv12(frame,512*240,512,320,240,nv12)==0);
        vision_detect_nv12(nv12,320,240,&cfg,&d);
        CHECK(d.valid && d.lamp_pair==VISION_LAMP_PAIR && !d.quad_ok);
        CHECK(fabsf(d.cx-160.0f)<2.0f && fabsf(d.cy-110.0f)<2.0f);
        /* Verify single-pass direct RAW10 detector matches NV12 path exactly. */
        {
            VisionDetection d_raw;
            CHECK(vision_detect_raw10(frame,512*240,512,320,240,&cfg,&d_raw)==0);
            CHECK(d_raw.valid && d_raw.lamp_pair==VISION_LAMP_PAIR);
            CHECK(fabsf(d_raw.cx-d.cx)<0.05f && fabsf(d_raw.cy-d.cy)<0.05f);
        }
        /* Synthesize a BGGR RAW10 blue armor plate (pure blue non-overexposed strips
         * + low-Y pure blue halo) and verify both NV12 and direct RAW10 paths match. */
        {
            VisionConfig bcfg;
            VisionDetection db_nv12, db_raw;
            vision_default_config(&bcfg);
            bcfg.target_color = VISION_COLOR_BLUE;
            memset(frame,0,512*240);
            for(y=0;y<240;y+=2)for(x=0;x<320;x+=4) {
                unsigned top_row[4],bot_row[4],k;
                for(k=0;k<2;++k) {
                    int cx=(int)(x+2*k),cy=(int)y;
                    int in_board=cx>=124 && cx<=196 && cy>=76 && cy<=144;
                    int in_halo=(abs(cx-135)<=5 || abs(cx-185)<=5) && abs(cy-110)<=18;
                    int in_core=(abs(cx-135)<=2 || abs(cx-185)<=2) && abs(cy-110)<=15;
                    unsigned r=320,g=320,b=320;
                    if(in_board){r=72;g=72;b=72;}
                    if(in_halo){r=64;g=72;b=760;}
                    if(in_core){r=72;g=96;b=1023;} /* pure saturated blue, low Y ~42 */
                    top_row[2*k]=b; top_row[2*k+1]=g;
                    bot_row[2*k]=g; bot_row[2*k+1]=r;
                }
                pack(frame+(size_t)y*512+x*5/4,top_row);
                pack(frame+(size_t)(y+1)*512+x*5/4,bot_row);
            }
            CHECK(raw10_to_nv12(frame,512*240,512,320,240,nv12)==0);
            vision_detect_nv12(nv12,320,240,&bcfg,&db_nv12);
            CHECK(vision_detect_raw10(frame,512*240,512,320,240,&bcfg,&db_raw)==0);
            CHECK(db_nv12.valid && db_nv12.lamp_pair==VISION_LAMP_PAIR);
            CHECK(db_raw.valid && db_raw.lamp_pair==VISION_LAMP_PAIR);
            CHECK(fabsf(db_raw.cx-db_nv12.cx)<0.05f && fabsf(db_raw.cy-db_nv12.cy)<0.05f);
            /* Must reject blue armor when configured for RED */
            vision_detect_raw10(frame,512*240,512,320,240,&cfg,&db_raw);
            CHECK(!db_raw.valid);
        }
    }
    printf("CIF packing, stride, BGGR colour, malformed frames, legacy purple reject and red lamps PASS (%.2f,%.2f)\n",d.cx,d.cy);
    free(frame);free(nv12);return 0;
}
