#ifndef DRONE_VISION_H
#define DRONE_VISION_H

#include "hardware_config.h"
#include <stddef.h>
#include <stdint.h>

#if DRONE_HW_VERSION == 2
#ifndef VISION_WIDTH
#define VISION_WIDTH 1152
#endif
#ifndef VISION_HEIGHT
#define VISION_HEIGHT 320
#endif
/* Physical Y/X pixel aspect ratio (4x V-skip / 2x H-skip = 2.0 for 1152x320). */
#ifndef VISION_Y_SCALE
#define VISION_Y_SCALE 2.0f
#endif
#else
#ifndef VISION_WIDTH
#define VISION_WIDTH 800
#endif
#ifndef VISION_HEIGHT
#define VISION_HEIGHT 424
#endif
/* Physical Y/X pixel aspect ratio (3x V-skip / 2x H-skip = 1.5 for 800x424). */
#ifndef VISION_Y_SCALE
#define VISION_Y_SCALE 1.5f
#endif
#endif

/* lamp_pair describes the evidence, not a boolean. POINT_PAIR has centres
 * only: its zero quads/length must never be used as measured endpoints. */
enum { VISION_NO_LAMPS=0, VISION_LAMP_PAIR=1, VISION_POINT_PAIR=2 };
enum { VISION_COLOR_RED=0, VISION_COLOR_BLUE=1 };

typedef struct {
    int valid;
    int quad_ok;
    int x0, y0, x1, y1;
    int area;
    float cx, cy;
    float fill;
    float yellow_ratio;
    float contrast;
    float score;
    int lamp_pair;
    float lamp_length_px;
    float lamp_centers[4];
    int lamp_boxes[8];
    float lamp_quads[16];
    float board_quad[8];
    /* Base green guide beacon (within ~1 m of target armor, ~10-20 cm higher, offset not fixed) */
    int green_valid;
    int green_x0, green_y0, green_x1, green_y1;
    int green_area;
    float green_cx, green_cy;
    float green_score;
} VisionDetection;

typedef struct {
    uint8_t dark_y_max;
    uint8_t yellow_y_min;
    uint8_t yellow_u_max;
    uint8_t yellow_v_min;
    int min_area;
    int max_area;
    float min_aspect;
    float max_aspect;
    float min_fill;
    float min_yellow_ratio;
    float min_contrast;
    int require_lamps;
    float board_width_m;
    float board_height_m;
    float lamp_length_m;
    int target_color;
} VisionConfig;

typedef struct {
    uint8_t valid;
    uint8_t kind;            /* 0=none, 1=lamp_pair_4pt (<8m), 2=point_pair_2pt (8~14m) */
    double  t_exp_ms;        /* Rolling-shutter row-corrected exposure midpoint time */
    float   pts_norm[4][2];  /* Undistorted normalized camera coords (x/z, y/z):
                                kind==1: L-top, L-bot, R-top, R-bot (4 endpoints);
                                kind==2: L-center, R-center (2 centroids) */
    float   center_norm[2];  /* Target center undistorted normalized coords (x/z, y/z) */
    float   uv[2];           /* Policy virtual FoV uv */
    float   range_m;         /* Coarse geometric range proxy */
    float   lamp_len_px;     /* Mean lamp bar length (vertical-scaled px) */
    float   sep_px;          /* Left-right lamp separation (px) */
    float   sigma_px;        /* Dynamic measurement pixel std (scales with blur/mode) */
    float   score;           /* Geometric confidence score */
    /* Base green guide beacon (independent of red/blue armor lock) */
    uint8_t green_valid;
    float   green_norm[2];   /* Undistorted normalized camera ray (x/z, y/z) */
    float   green_px[2];     /* Raw image centroid (cx, cy) */
    float   green_box[4];    /* [x0, y0, x1, y1] in image pixels */
    float   green_area_px;   /* Area in image pixels */
    float   armor_box[4];    /* Armor [x0, y0, x1, y1] in image pixels */
} TargetMeasurement;

void vision_default_config(VisionConfig *cfg);
int vision_detect_nv12(const uint8_t *nv12, int width, int height,
                       const VisionConfig *cfg, VisionDetection *out);
/* Single-pass direct RAW10 detector: unpacks BGGR cells into compact buffers
 * and extracts sparse red/blue candidates without full-frame Pass-2 scans. */
int vision_detect_raw10(const uint8_t *raw, size_t bytes, unsigned stride,
                        int width, int height, const VisionConfig *cfg,
                        VisionDetection *out);
/* Same single-pass RAW10 detector, optionally writing the generated NV12
 * directly into nv12_out (when non-NULL) so preview frames do zero extra work. */
int vision_detect_raw10_into(const uint8_t *raw, size_t bytes, unsigned stride,
                             int width, int height, const VisionConfig *cfg,
                             uint8_t *nv12_out, VisionDetection *out);

#endif
