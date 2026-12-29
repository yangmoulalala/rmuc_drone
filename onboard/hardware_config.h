/* Current measured hardware.
 *  - DRONE_HW_VERSION == 2 (default): V2 2S 520mAh 108g 120x120mm (cfg/hardware-v2.json),
 *    SC3336 RAW10 1152x320 @ 92.6 FPS (2x H-skip / 4x V-skip, VISION_Y_SCALE=2.0),
 *    camera pitch +12 deg, offset +50 mm fwd / +20 mm up, upright 0 deg, MTF02P centered.
 *  - DRONE_HW_VERSION == 1: V1 1S 550mAh 110g 90mm (cfg/hardware-current.json),
 *    SC3336 RAW10 800x424 @ 75.0 FPS (2x H-skip / 3x V-skip, VISION_Y_SCALE=1.5).
 * o_b is camera->target in body axes: do not add the camera translation here.
 * Translation belongs to the simulation projection, which starts at body COM.
 */
#ifndef DRONE_HARDWARE_CONFIG_H
#define DRONE_HARDWARE_CONFIG_H

#ifndef DRONE_HW_VERSION
#define DRONE_HW_VERSION 2
#endif

#define CAMERA_TARGET_WIDTH_M 0.135f
#define CAMERA_TARGET_HEIGHT_M 0.125f
#define CAMERA_LAMP_LENGTH_M 0.056f

#if DRONE_HW_VERSION == 2
#define CAMERA_TILT_DEG 12.0f
#define CAMERA_TILT_SIN 0.2079116908f
#define CAMERA_TILT_COS 0.9781476007f
#define CAMERA_OFFSET_X_M 0.050f
#define CAMERA_OFFSET_Z_M 0.020f
/* Camera RAW image is upright with the FC/body level (0 deg sensor roll). */
#define CAMERA_SENSOR_ROLL_DEG 0
/* MTF02P optical flow/ToF is mounted at the vehicle center (0 mm X offset). */
#define MTF02_OFFSET_X_M 0.0f
#define HARDWARE_MASS_KG 0.108f
#define HARDWARE_BATTERY_CELLS 2
#define HARDWARE_VBAT_MIN_V 6.0f
#define HARDWARE_VBAT_MAX_V 8.75f
#define HARDWARE_VBAT_CLIP_LO 6.20f
#define HARDWARE_VBAT_CLIP_HI 8.70f
#define HARDWARE_VBAT_LOW_DEFAULT_V 6.80f
#define HARDWARE_VBAT_HARD_KNEE_V 6.40f
#define HARDWARE_VBAT_OCV_MIN_V 7.10f
#define HARDWARE_VBAT_RINT_OHM 0.045f
#define HARDWARE_VBAT_VALID_MIN_V 4.5f
#define HARDWARE_LOW_BAT_ARG_MIN_V 5.8f
#define HARDWARE_LOW_BAT_ARG_MAX_V 8.2f
#define HARDWARE_IMPACT_FWD_DEFAULT_G 2.80f
/* Bench-calibrated V2 SC3336 1152x320 RAW10 intrinsics & distortion */
#define CAMERA_FX 876.383702f
#define CAMERA_FY 437.376826f
#define CAMERA_CX 577.008449f
#define CAMERA_CY 159.533304f
#define CAMERA_K1 (-0.394093456f)
#define CAMERA_K2 (0.119837710f)
#define CAMERA_P1 (0.000340822f)
#define CAMERA_P2 (-0.001092789f)
#define CAMERA_K3 (0.0f)
#else
#define CAMERA_TILT_DEG 14.0f
#define CAMERA_TILT_SIN 0.2419218956f
#define CAMERA_TILT_COS 0.9702957263f
#define CAMERA_OFFSET_X_M 0.025f
#define CAMERA_OFFSET_Z_M 0.020f
/* V1 RAW image is upright with the FC/body level (confirmed in Viewer at 0 deg). */
#define CAMERA_SENSOR_ROLL_DEG 0
#define MTF02_OFFSET_X_M 0.0f
#define HARDWARE_MASS_KG 0.110f
#define HARDWARE_BATTERY_CELLS 1
#define HARDWARE_VBAT_MIN_V 2.5f
#define HARDWARE_VBAT_MAX_V 4.5f
#define HARDWARE_VBAT_CLIP_LO 2.55f
#define HARDWARE_VBAT_CLIP_HI 4.35f
#define HARDWARE_VBAT_LOW_DEFAULT_V 2.80f
#define HARDWARE_VBAT_HARD_KNEE_V 2.52f
#define HARDWARE_VBAT_OCV_MIN_V 3.45f
#define HARDWARE_VBAT_RINT_OHM 0.082f
#define HARDWARE_VBAT_VALID_MIN_V 1.8f
#define HARDWARE_LOW_BAT_ARG_MIN_V 2.4f
#define HARDWARE_LOW_BAT_ARG_MAX_V 4.2f
#define HARDWARE_IMPACT_FWD_DEFAULT_G 1.00f
#define CAMERA_FX 849.317199f
#define CAMERA_FY 565.762232f
#define CAMERA_CX 381.291491f
#define CAMERA_CY 213.929480f
#define CAMERA_K1 (-0.392401727f)
#define CAMERA_K2 (0.187341692f)
#define CAMERA_P1 (-0.000161253f)
#define CAMERA_P2 (-0.000721402f)
#define CAMERA_K3 (-0.093656006f)
#endif

#endif
