#ifndef DRONE_VISION_H
#define DRONE_VISION_H

#include <stdint.h>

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

void vision_default_config(VisionConfig *cfg);
int vision_detect_nv12(const uint8_t *nv12, int width, int height,
                       const VisionConfig *cfg, VisionDetection *out);

#endif
