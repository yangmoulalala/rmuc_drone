/* Current measured hardware. Keep in sync with cfg/hardware-current.json.
 * o_b is camera->target in body axes: do not add the camera translation here.
 * Translation belongs to the simulation projection, which starts at body COM.
 */
#ifndef DRONE_HARDWARE_CONFIG_H
#define DRONE_HARDWARE_CONFIG_H
#define CAMERA_TILT_DEG 14.0f
#define CAMERA_TILT_SIN 0.2419218956f
#define CAMERA_TILT_COS 0.9702957263f
/* RAW image is upright with the FC/body level (confirmed in Viewer at 0 deg).
 * Preserve rectified right+/up+ uv; display rotation is independent. */
#define CAMERA_SENSOR_ROLL_DEG 0
#define HARDWARE_MASS_KG 0.110f
#define CAMERA_OFFSET_X_M 0.025f
#define CAMERA_OFFSET_Z_M 0.020f
#define CAMERA_TARGET_WIDTH_M 0.135f
#define CAMERA_TARGET_HEIGHT_M 0.125f
#define CAMERA_LAMP_LENGTH_M 0.056f
#define CAMERA_FX 849.317199f
#define CAMERA_FY 565.762232f
#define CAMERA_CX 381.291491f
#define CAMERA_CY 213.929480f
#define CAMERA_K1 -0.392401727f
#define CAMERA_K2 0.187341692f
#define CAMERA_P1 -0.000161253f
#define CAMERA_P2 -0.000721402f
#define CAMERA_K3 -0.093656006f
#endif
