#include "vision.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define NV12_SIZE (VISION_WIDTH * VISION_HEIGHT * 3 / 2)

static unsigned char frame[NV12_SIZE];

static void fill_nv12(int yy, int u, int v)
{
    int i;
    memset(frame, yy, VISION_WIDTH * VISION_HEIGHT);
    for (i = VISION_WIDTH * VISION_HEIGHT; i < NV12_SIZE; i += 2) {
        frame[i] = (unsigned char)u;
        frame[i + 1] = (unsigned char)v;
    }
}

static void black_rect(int x0, int y0, int x1, int y1)
{
    int x, y;
    for (y = y0; y <= y1; ++y)
        for (x = x0; x <= x1; ++x)
            frame[y * VISION_WIDTH + x] = 18;
}

static int expect(const char *name, int want_valid, float want_cx, float want_cy)
{
    VisionConfig cfg;
    VisionDetection d;
    int ok;
    vision_default_config(&cfg);
    cfg.require_lamps = 0;
    vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
    ok = d.valid == want_valid;
    if (want_valid)
        ok = ok && d.cx > want_cx - 1.0f && d.cx < want_cx + 1.0f &&
             d.cy > want_cy - 1.0f && d.cy < want_cy + 1.0f;
    printf("%-24s valid=%d box=%d,%d-%d,%d fill=%.3f yellow=%.3f contrast=%.1f %s\n",
           name, d.valid, d.x0, d.y0, d.x1, d.y1, d.fill,
           d.yellow_ratio, d.contrast, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

static int test_file(const char *path, int expected)
{
    FILE *f = fopen(path, "rb");
    size_t n;
    VisionConfig cfg;
    VisionDetection d;
    if (!f) { perror(path); return 1; }
    n = fread(frame, 1, sizeof(frame), f);
    fclose(f);
    if (n != sizeof(frame)) {
        fprintf(stderr, "%s: expected %u bytes, got %u\n", path,
                (unsigned)sizeof(frame), (unsigned)n);
        return 1;
    }
    vision_default_config(&cfg);
    vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
    printf("%-24s valid=%d box=%d,%d-%d,%d center=%.1f,%.1f fill=%.3f yellow=%.3f contrast=%.1f %s\n",
           path, d.valid, d.x0, d.y0, d.x1, d.y1, d.cx, d.cy, d.fill,
           d.yellow_ratio, d.contrast, d.valid == expected ? "PASS" : "FAIL");
    return d.valid == expected ? 0 : 1;
}

static void colour_rect(int x0,int y0,int x1,int y1,int yy,int u,int v)
{
    int x,y;
    for(y=y0;y<=y1;++y) for(x=x0;x<=x1;++x) {
        int uv=VISION_WIDTH*VISION_HEIGHT+(y/2)*VISION_WIDTH+(x&~1);
        frame[y*VISION_WIDTH+x]=(unsigned char)yy;
        frame[uv]=(unsigned char)u; frame[uv+1]=(unsigned char)v;
    }
}

static void lamp(int x,int y,int length,int brightness,int halo_u,int halo_v)
{
    colour_rect(x-5,y-length/2-2,x+5,y+length/2+2,70,halo_u,halo_v);
    colour_rect(x-2,y-length/2,x+2,y+length/2,brightness,128,128);
}

static void pure_red_lamp(int x,int y,int length,int core_y,int core_u,int core_v)
{
    colour_rect(x-5,y-length/2-2,x+5,y+length/2+2,70,98,200);
    colour_rect(x-2,y-length/2,x+2,y+length/2,core_y,core_u,core_v);
}

static void distant_lamp(int x,int y,int add_hot_core)
{
    colour_rect(x-3,y-5,x+4,y+5,70,95,205);
    colour_rect(x,y-3,x+1,y+3,210,128,128);
    if(add_hot_core) {
        frame[(y-1)*VISION_WIDTH+x]=245;
        frame[(y-1)*VISION_WIDTH+x+1]=245;
    }
}

static int expect_lamps(const char *name,int valid,float cy)
{
    VisionConfig cfg; VisionDetection d;
    int ok;
    vision_default_config(&cfg);
    vision_detect_nv12(frame,VISION_WIDTH,VISION_HEIGHT,&cfg,&d);
    ok=d.valid==valid && (!valid || (d.lamp_pair && !d.quad_ok &&
       fabsf(d.cx-160.0f)<1 && fabsf(d.cy-cy)<1));
    printf("%-28s valid=%d pair=%d center=%.1f,%.1f length=%.1f %s\n",
           name,d.valid,d.lamp_pair,d.cx,d.cy,d.lamp_length_px,ok?"PASS":"FAIL");
    return !ok;
}

int main(int argc, char **argv)
{
    int rc = 0;
    if (argc == 3)
        return test_file(argv[1], atoi(argv[2]));

    fill_nv12(195, 42, 151);
    black_rect(110, 75, 209, 164);
    rc |= expect("yellow + black rectangle", 1, 159.5f, 119.5f);

    fill_nv12(110, 80, 75);
    black_rect(110, 75, 209, 164);
    rc |= expect("green + black rectangle", 0, 0.0f, 0.0f);

    fill_nv12(195, 42, 151);
    rc |= expect("yellow without target", 0, 0.0f, 0.0f);

    fill_nv12(195, 42, 151);
    black_rect(20, 115, 299, 122);
    rc |= expect("yellow + thin stripe", 0, 0.0f, 0.0f);

    fill_nv12(195, 42, 151);
    black_rect(140, 100, 153, 127);
    rc |= expect("yellow + narrow clutter", 0, 0.0f, 0.0f);

    fill_nv12(195, 42, 151);
    black_rect(130, 100, 171, 114);
    rc |= expect("yellow + wide clutter", 0, 0.0f, 0.0f);

    fill_nv12(30,128,128);
    lamp(135,110,30,250,95,205); lamp(185,110,30,250,95,205);
    rc |= expect_lamps("red-white pair",1,110);
    /* Dimmer red reflections must not beat the physical markers. */
    lamp(135,180,35,210,95,205); lamp(185,180,35,210,95,205);
    rc |= expect_lamps("pair plus table reflections",1,110);
    fill_nv12(30,128,128);
    lamp(135,180,35,210,95,205); lamp(185,180,35,210,95,205);
    rc |= expect_lamps("reflections alone",0,0);
    /* Pure saturated red strips (R=255, G=20, B=10 -> Y=89, U=84, V=246). */
    fill_nv12(30,128,128);
    pure_red_lamp(135,110,30,89,84,246); pure_red_lamp(185,110,30,89,84,246);
    rc |= expect_lamps("pure-red saturated pair",1,110);
    /* Dim pure-red reflections (R~180 -> Y=74, U=98, V=204) must be rejected. */
    fill_nv12(30,128,128);
    pure_red_lamp(135,110,30,74,98,204); pure_red_lamp(185,110,30,74,98,204);
    rc |= expect_lamps("dim pure-red reflections",0,0);
    /* Legacy purple strips and yellow/warm clutter must be rejected. */
    fill_nv12(30,128,128);
    lamp(135,110,30,250,170,128); lamp(185,110,30,250,170,128);
    rc |= expect_lamps("purple-white pair rejected",0,0);
    fill_nv12(30,128,128);
    lamp(135,110,30,250,50,150); lamp(185,110,30,250,50,150);
    rc |= expect_lamps("yellow-white pair rejected",0,0);
    fill_nv12(30,128,128);
    distant_lamp(153,110,0); distant_lamp(167,110,0);
    rc |= expect_lamps("distant dim pair",0,0);
    fill_nv12(30,128,128);
    distant_lamp(153,110,1); distant_lamp(167,110,1);
    rc |= expect_lamps("distant sparse white cores",1,110);
    fill_nv12(30,128,128);
    lamp(135,110,30,250,95,205);
    rc |= expect_lamps("single light",0,0);
    fill_nv12(30,128,128);
    lamp(135,110,30,250,128,128); lamp(185,110,30,250,128,128);
    rc |= expect_lamps("white lights without red",0,0);
    fill_nv12(170,128,128);
    lamp(135,110,30,250,95,205); lamp(185,110,30,250,95,205);
    rc |= expect_lamps("pair without black board",0,0);
    fill_nv12(30,128,128);
    lamp(135,110,30,250,95,205); lamp(185,140,30,250,95,205);
    rc |= expect_lamps("misaligned lights",0,0);
    fill_nv12(30,128,128);
    lamp(135,110,40,250,95,205); lamp(185,110,12,250,95,205);
    rc |= expect_lamps("different length lights",0,0);
    fill_nv12(195,42,151); black_rect(110,75,209,164);
    rc |= expect_lamps("black board without lamps",0,0);

    /* Subpixel weighted centroid test: shift Gaussian luma core by +0.4 px
     * inside the same binary footprint; centroid must track the subpixel peak. */
    {
        VisionConfig cfg;
        VisionDetection d0, d1;
        vision_default_config(&cfg);
        for (int shift = 0; shift < 2; ++shift) {
            float dx = shift ? 0.40f : 0.0f;
            fill_nv12(30, 128, 128);
            for (int side = 0; side < 2; ++side) {
                float lx = (side ? 185.0f : 135.0f) + dx;
                float ly = 110.0f;
                colour_rect((int)lx - 5, (int)ly - 17, (int)lx + 5, (int)ly + 17, 70, 95, 205);
                for (int py = (int)ly - 15; py <= (int)ly + 15; ++py) {
                    for (int px = (int)lx - 2; px <= (int)lx + 2; ++px) {
                        float rx = (float)px - lx;
                        int yy = (int)lroundf(252.0f - 18.0f * rx * rx);
                        if (yy < 195) yy = 195;
                        frame[py * VISION_WIDTH + px] = (unsigned char)yy;
                    }
                }
            }
            vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, shift ? &d1 : &d0);
        }
        float measured_shift = d1.cx - d0.cx;
        int ok = d0.valid && d1.valid && measured_shift > 0.20f && measured_shift < 0.60f;
        printf("subpixel luma centroid       shift=%.3fpx (target +0.400) %s\n",
               measured_shift, ok ? "PASS" : "FAIL");
        rc |= !ok;
    }

    /* Blue-enemy switch test: blue lamps must lock under VISION_COLOR_BLUE while
     * red lamps are rejected, keeping red-paint background rejection intact. */
    {
        VisionConfig cfg;
        VisionDetection d;
        vision_default_config(&cfg);
        cfg.target_color = VISION_COLOR_BLUE;
        fill_nv12(30, 128, 128);
        lamp(135, 110, 30, 250, 210, 95);
        lamp(185, 110, 30, 250, 210, 95);
        vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
        int ok_b = d.valid && fabsf(d.cx - 160.0f) < 1.5f;
        printf("blue lamps under BLUE        %s (valid=%d cx=%.1f)\n",
               ok_b ? "PASS" : "FAIL", d.valid, d.cx);
        rc |= !ok_b;

        fill_nv12(30, 128, 128);
        lamp(135, 110, 30, 250, 95, 205);
        lamp(185, 110, 30, 250, 95, 205);
        vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
        int ok_r = !d.valid;
        printf("red lamps rejected by BLUE   %s (valid=%d)\n",
               ok_r ? "PASS" : "FAIL", d.valid);
        rc |= !ok_r;

        /* Pure saturated blue strip (B=255, G=30, R=5 -> BT.601 Y=47, U=245, V=97):
         * must pass Pass-2 under calibrated blue luma threshold, while unlit blue paint
         * (B=110 -> Y=57, U=158, V=116, B_str=110) must be rejected. */
        fill_nv12(30, 128, 128);
        colour_rect(130, 93, 140, 127, 28, 232, 106); /* low-Y pure blue halo */
        colour_rect(180, 93, 190, 127, 28, 232, 106);
        colour_rect(133, 95, 137, 125, 47, 245, 97);  /* non-overexposed pure blue core */
        colour_rect(183, 95, 187, 125, 47, 245, 97);
        vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
        int ok_pb = d.valid && d.lamp_pair == VISION_LAMP_PAIR && fabsf(d.cx - 160.0f) < 1.5f;
        printf("pure-blue low-Y strip        %s (valid=%d cx=%.1f)\n",
               ok_pb ? "PASS" : "FAIL", d.valid, d.cx);
        rc |= !ok_pb;

        /* White-core blue lamp with low-Y pure blue halo (Y=26, U=232, V=106) */
        fill_nv12(30, 128, 128);
        colour_rect(130, 93, 140, 127, 26, 232, 106);
        colour_rect(180, 93, 190, 127, 26, 232, 106);
        colour_rect(133, 95, 137, 125, 245, 138, 118);
        colour_rect(183, 95, 187, 125, 245, 138, 118);
        vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
        int ok_bh = d.valid && d.lamp_pair == VISION_LAMP_PAIR && fabsf(d.cx - 160.0f) < 1.5f;
        printf("blue white-core + low-Y halo %s (valid=%d cx=%.1f)\n",
               ok_bh ? "PASS" : "FAIL", d.valid, d.cx);
        rc |= !ok_bh;

        /* Unlit painted blue strips (B_str=110) must be rejected */
        fill_nv12(30, 128, 128);
        colour_rect(133, 95, 137, 125, 57, 158, 116);
        colour_rect(183, 95, 187, 125, 57, 158, 116);
        vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
        int ok_bp = !d.valid;
        printf("unlit blue paint rejected    %s (valid=%d)\n",
               ok_bp ? "PASS" : "FAIL", d.valid);
        rc |= !ok_bp;
    }

    /* Base green guide beacon tests:
     *  1) Bright white ceiling light (Y=255, U=128, V=128 -> gsat=0) MUST be rejected.
     *  2) Un-AWB'd indoor greenish wall (Y=200, U=96, V=92 -> gsat=68) MUST be rejected.
     *  3) Distant 20 m 2x2 px pure emissive green LED (Y=195, U=62, V=58 -> gsat=136) MUST lock!
     *  4) Close-range bloomed green LED + bright white distractor MUST pick green beacon. */
    {
        VisionConfig cfg;
        VisionDetection d;
        vision_default_config(&cfg);

        fill_nv12(30, 128, 128);
        colour_rect(140, 80, 175, 115, 255, 128, 128); /* bright white ceiling lamp */
        colour_rect(176, 116, 177, 117, 225, 124, 87); /* 1-cell BGGR Bayer cyan corner artifact */
        colour_rect(40, 40, 90, 90, 200, 96, 92);      /* un-AWB'd greenish indoor wall */
        colour_rect(180, 140, 220, 175, 125, 78, 44);  /* large unlit dark-green painted arena panel */
        colour_rect(90, 150, 93, 153, 125, 78, 44);    /* small 4x4 unlit dark-green paint patch */
        colour_rect(250, 80, 260, 110, 250, 210, 75);  /* blue enemy armor LED distractor */
        /* Real SC3336 465 nm blue LED cyan transition rim (U=155, V=59) + adjacent pure-blue halo */
        colour_rect(250, 120, 253, 125, 207, 155, 59);
        colour_rect(254, 120, 257, 127, 124, 202, 76);
        /* Blue LED Bayer G-phase edge (U=128, V=70) touching pure-blue B-phase edge (U=175, V=82) */
        colour_rect(120, 140, 121, 147, 188, 128, 70);
        colour_rect(122, 142, 123, 147, 115, 175, 82);
        vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
        int ok_w = !d.green_valid;
        printf("white+bayer+wall+paint+blue  %s (green_valid=%d)\n",
               ok_w ? "PASS" : "FAIL", d.green_valid);
        rc |= !ok_w;

        fill_nv12(30, 128, 128);
        colour_rect(40, 40, 80, 70, 255, 128, 128);    /* bright white ceiling lamp */
        colour_rect(200, 100, 201, 101, 200, 62, 58);  /* single 2x2 cell 20 m pure green LED */
        vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
        int ok_far = d.green_valid && fabsf(d.green_cx - 200.5f) < 2.0f && fabsf(d.green_cy - 100.5f) < 2.0f;
        printf("distant 2x2 green LED lock   %s (valid=%d cx=%.1f cy=%.1f area=%d)\n",
               ok_far ? "PASS" : "FAIL", d.green_valid, d.green_cx, d.green_cy, d.green_area);
        rc |= !ok_far;

        fill_nv12(30, 128, 128);
        colour_rect(40, 40, 80, 70, 253, 104, 104);    /* un-AWB'd white ceiling lamp */
        colour_rect(210, 110, 211, 111, 180, 152, 54); /* distant 520 nm LED on BGGR B-phase */
        vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
        int ok_bayer = d.green_valid && fabsf(d.green_cx - 210.5f) < 2.0f && fabsf(d.green_cy - 110.5f) < 2.0f;
        printf("distant 520nm B-phase lock   %s (valid=%d cx=%.1f cy=%.1f area=%d)\n",
               ok_bayer ? "PASS" : "FAIL", d.green_valid, d.green_cx, d.green_cy, d.green_area);
        rc |= !ok_bayer;

        fill_nv12(30, 128, 128);
        colour_rect(40, 40, 80, 70, 253, 104, 104);    /* un-AWB'd white ceiling lamp */
        colour_rect(152, 92, 167, 107, 145, 118, 84);  /* real SC3336 520 nm cyan-green halo */
        colour_rect(156, 96, 163, 103, 252, 125, 118); /* overexposed white-clipped core */
        vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
        int ok_520 = d.green_valid && fabsf(d.green_cx - 159.5f) < 2.5f && fabsf(d.green_cy - 99.5f) < 2.5f;
        printf("520nm white-core+halo lock   %s (valid=%d cx=%.1f cy=%.1f area=%d)\n",
               ok_520 ? "PASS" : "FAIL", d.green_valid, d.green_cx, d.green_cy, d.green_area);
        rc |= !ok_520;

        fill_nv12(30, 128, 128);
        colour_rect(40, 40, 80, 70, 255, 128, 128);    /* bright white ceiling lamp */
        colour_rect(152, 92, 167, 107, 140, 72, 66);   /* pure green halo */
        colour_rect(156, 96, 163, 103, 245, 96, 86);   /* bright mint core */
        vision_detect_nv12(frame, VISION_WIDTH, VISION_HEIGHT, &cfg, &d);
        int ok_near = d.green_valid && fabsf(d.green_cx - 159.5f) < 2.5f && fabsf(d.green_cy - 99.5f) < 2.5f;
        printf("close bloomed green LED lock %s (valid=%d cx=%.1f cy=%.1f area=%d)\n",
               ok_near ? "PASS" : "FAIL", d.green_valid, d.green_cx, d.green_cy, d.green_area);
        rc |= !ok_near;
    }
    return rc;
}
