#ifndef DRONE_CAMERA_MODEL_H
#define DRONE_CAMERA_MODEL_H

#include "vision.h"

/* OpenCV Brown-Conrady order: k1, k2, p1, p2, k3. Pixels use raw camera
 * orientation, before the desktop preview rotates the image by 180 degrees. */
typedef struct {
    int width, height;
    float fx, fy, cx, cy, distortion[5];
} CameraModel;

typedef struct {
    float xy[2];                /* Undistorted camera ray (x,y,1). */
    float uv[2];                /* Existing training projection convention. */
    float range_m;              /* Lamp-length proxy, not a planar pose solve. */
} CameraMeasurement;

/* V1 files are explicitly bench-only. Loading one never grants policy output. */
int camera_model_load(CameraModel *model, const char *path, const char *mode,
                      int width, int height);
int camera_model_validate(const CameraModel *model);
int camera_model_matches_hardware(const CameraModel *model);
int camera_unproject(const CameraModel *model, float px, float py, float xy[2]);
int camera_measure_lamps(const CameraModel *model, const VisionDetection *detection,
                         float lamp_length_m, CameraMeasurement *measurement);

#endif
