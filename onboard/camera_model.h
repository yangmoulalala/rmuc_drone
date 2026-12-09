#ifndef DRONE_CAMERA_MODEL_H
#define DRONE_CAMERA_MODEL_H

#include "vision.h"

/* OpenCV Brown-Conrady order: k1, k2, p1, p2, k3. Pixels use raw camera
 * orientation, independent of the desktop preview's display rotation. */
typedef struct {
    int width, height;
    float fx, fy, cx, cy, distortion[5];
} CameraModel;

typedef struct {
    float xy[2];                /* Undistorted camera ray (x,y,1). */
    float uv[2];                /* Virtual FoV in SENSOR orientation, not body. */
    float range_m;              /* Lamp-length or coarse board-width proxy. */
} CameraMeasurement;

int camera_model_load(CameraModel *model, const char *path, const char *mode,
                      int width, int height);
int camera_model_validate(const CameraModel *model);
int camera_unproject(const CameraModel *model, float px, float py, float xy[2]);
/* Sensor virtual uv -> upright policy uv, after inverse distortion. In-place OK. */
void camera_sensor_to_policy_uv(const float sensor_uv[2], float policy_uv[2]);
int camera_measure_lamps(const CameraModel *model, const VisionDetection *detection,
                         float lamp_length_m, CameraMeasurement *measurement);
/* POINT_PAIR: centre bearing and frontal board-width range proxy. No pose or
 * lamp endpoints are claimed; foreshortening biases the coarse range high. */
int camera_measure_target(const CameraModel *model, const VisionDetection *detection,
                          float lamp_length_m, float board_width_m,
                          CameraMeasurement *measurement);
/* Build unified Layer 1 TargetMeasurement with undistorted 4 endpoints (or 2
 * centroids), rigid aspect-ratio gate, rolling-shutter exposure midpoint, and
 * angular-rate-adaptive measurement noise sigma_px. */
int camera_build_target_measurement(const CameraModel *model,
                                    const VisionDetection *detection,
                                    float lamp_length_m, float board_width_m,
                                    double t_exp_ms, float gyro_norm_rad_s,
                                    TargetMeasurement *out);

#endif
