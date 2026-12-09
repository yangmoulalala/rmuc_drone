#ifndef DRONE_LED_STATUS_H
#define DRONE_LED_STATUS_H

#include <stdint.h>

/* Dual-LED status driver for Luckfox Pico Mini (RV1103):
 *   - ACT  LED: GPIO3_C6_d (pin 118) -> /sys/class/leds/work (fallback sysfs gpio118)
 *   - USER LED: GPIO1_A2   (pin 34)  -> /sys/class/gpio/gpio34
 *
 * Non-blocking at 70 Hz: file descriptors are opened once at startup and pwrite()
 * is only issued when an LED's on/off level actually transitions.
 */

typedef enum {
    LED_MODE_STARTING = 0,       /* Booting / initializing subsystems */
    LED_MODE_NOT_READY = 1,      /* Idle but preflight blocker active (battery/FC/MTF/camera) */
    LED_MODE_READY_IDLE = 2,     /* Idle & ALL preflight gates ready -> safe to arm + OVERRIDE */
    LED_MODE_PREFLIGHT_CALIB = 3,/* Preflight static gyro calibration */
    LED_MODE_ACTIVE_HOVER = 4,   /* Autonomous RC output active (takeoff/hover/transit/search) */
    LED_MODE_ACTIVE_LOCKED = 5,  /* Autonomous RC output active with target lock / strike */
    LED_MODE_WARNING_LAND = 6,   /* Low-battery landing or CrashFlip turtle recovery */
    LED_MODE_FAULT = 7           /* Fault disarm / camera fault / release latched */
} LedStatusMode;

typedef struct {
    int initialized;
    int act_fd;
    int act_is_sysled;           /* 1: /sys/class/leds/work/brightness ("255"/"0"), 0: gpio ("1"/"0") */
    int user_fd;
    int last_act;                /* -1 unknown, 0 off, 1 on */
    int last_user;               /* -1 unknown, 0 off, 1 on */
    LedStatusMode mode;
} LedStatus;

/* Pure pattern evaluator (host-testable without sysfs). */
void led_status_compute(LedStatusMode mode, uint64_t now_ms, int *act_on, int *user_on);
const char *led_status_mode_name(LedStatusMode mode);

/* Open/configure ACT (GPIO118 / leds/work) and USER (GPIO34) sysfs endpoints.
 * Safe no-op on hosts without RV1103 sysfs; never fails drone_shadow startup. */
void led_status_init(LedStatus *led);

/* Update both LEDs for the current state and monotonic timestamp. */
void led_status_update(LedStatus *led, LedStatusMode mode, uint64_t now_ms);

/* Turn both LEDs off and close file descriptors cleanly on exit. */
void led_status_close(LedStatus *led);

#endif
