#include "led_status.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define LED_ACT_SYSFS_TRIGGER    "/sys/class/leds/work/trigger"
#define LED_ACT_SYSFS_BRIGHTNESS "/sys/class/leds/work/brightness"
#define LED_ACT_GPIO_NUM         118
#define LED_USER_GPIO_NUM        34

static int write_sysfs_str(const char *path, const char *val)
{
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    size_t len = strlen(val);
    ssize_t n = write(fd, val, len);
    close(fd);
    return (n == (ssize_t)len) ? 0 : -1;
}

static int open_gpio_output(int gpio_num)
{
    char path[96];
    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/value", gpio_num);
    if (access(path, W_OK) != 0) {
        char num_str[16];
        snprintf(num_str, sizeof(num_str), "%d", gpio_num);
        (void)write_sysfs_str("/sys/class/gpio/export", num_str);
        /* Give udev/sysfs a brief moment on first export */
        for (int i = 0; i < 10 && access(path, W_OK) != 0; ++i)
            usleep(5000);
    }
    char dir_path[96];
    snprintf(dir_path, sizeof(dir_path), "/sys/class/gpio/gpio%d/direction", gpio_num);
    if (write_sysfs_str(dir_path, "out") != 0)
        return -1;
    return open(path, O_WRONLY | O_CLOEXEC);
}

static void write_led_fd(int fd, int is_sysled, int on)
{
    if (fd < 0) return;
    const char *s = is_sysled ? (on ? "255" : "0") : (on ? "1" : "0");
    size_t len = strlen(s);
    ssize_t r = pwrite(fd, s, len, 0);
    (void)r;
}

const char *led_status_mode_name(LedStatusMode mode)
{
    switch (mode) {
    case LED_MODE_STARTING:        return "starting";
    case LED_MODE_NOT_READY:       return "not_ready";
    case LED_MODE_READY_IDLE:      return "ready_idle";
    case LED_MODE_PREFLIGHT_CALIB: return "preflight_calib";
    case LED_MODE_ACTIVE_HOVER:    return "active_hover";
    case LED_MODE_ACTIVE_LOCKED:   return "active_locked";
    case LED_MODE_WARNING_LAND:    return "warning_land";
    case LED_MODE_FAULT:           return "fault";
    default:                       return "unknown";
    }
}

void led_status_compute(LedStatusMode mode, uint64_t now_ms, int *act_on, int *user_on)
{
    int a = 0, u = 0;
    switch (mode) {
    case LED_MODE_STARTING:
        /* ACT: 5 Hz fast blink; USER: OFF */
        a = ((now_ms % 200ULL) < 100ULL);
        u = 0;
        break;
    case LED_MODE_NOT_READY:
        /* ACT: 4 Hz fast blink (blocker active); USER: OFF */
        a = ((now_ms % 250ULL) < 125ULL);
        u = 0;
        break;
    case LED_MODE_READY_IDLE:
        /* ACT: 1 Hz steady heartbeat; USER: SOLID ON -> safe to arm + OVERRIDE */
        a = ((now_ms % 1000ULL) < 500ULL);
        u = 1;
        break;
    case LED_MODE_PREFLIGHT_CALIB: {
        /* ACT: double pulse; USER: 5 Hz fast blink */
        uint64_t p = now_ms % 800ULL;
        a = (p < 100ULL) || (p >= 200ULL && p < 300ULL);
        u = ((now_ms % 200ULL) < 100ULL);
        break;
    }
    case LED_MODE_ACTIVE_HOVER:
        /* ACT: SOLID ON; USER: 2 Hz blink (autonomous takeover active) */
        a = 1;
        u = ((now_ms % 500ULL) < 250ULL);
        break;
    case LED_MODE_ACTIVE_LOCKED:
        /* ACT: SOLID ON; USER: 8 Hz rapid blink (target locked / strike) */
        a = 1;
        u = ((now_ms % 125ULL) < 62ULL);
        break;
    case LED_MODE_WARNING_LAND:
        /* ACT & USER: alternating 8 Hz rapid blink (low-battery land / turtle) */
        a = ((now_ms % 125ULL) < 62ULL);
        u = !a;
        break;
    case LED_MODE_FAULT: {
        /* ACT: OFF; USER: triple-pulse alarm */
        uint64_t p = now_ms % 1000ULL;
        a = 0;
        u = (p < 100ULL) || (p >= 200ULL && p < 300ULL) || (p >= 400ULL && p < 500ULL);
        break;
    }
    default:
        a = 0;
        u = 0;
        break;
    }
    if (act_on) *act_on = a;
    if (user_on) *user_on = u;
}

void led_status_init(LedStatus *led)
{
    if (!led) return;
    memset(led, 0, sizeof(*led));
    led->act_fd = -1;
    led->user_fd = -1;
    led->last_act = -1;
    led->last_user = -1;
    led->mode = LED_MODE_STARTING;

    /* 1. ACT LED (GPIO3_C6_d = 118): prefer kernel leds-gpio (/sys/class/leds/work) */
    if (access(LED_ACT_SYSFS_BRIGHTNESS, W_OK) == 0) {
        (void)write_sysfs_str(LED_ACT_SYSFS_TRIGGER, "none");
        led->act_fd = open(LED_ACT_SYSFS_BRIGHTNESS, O_WRONLY | O_CLOEXEC);
        if (led->act_fd >= 0) led->act_is_sysled = 1;
    }
    if (led->act_fd < 0) {
        led->act_fd = open_gpio_output(LED_ACT_GPIO_NUM);
        led->act_is_sysled = 0;
    }

    /* 2. USER LED (GPIO1_A2 = 34): raw sysfs GPIO output */
    led->user_fd = open_gpio_output(LED_USER_GPIO_NUM);

    led->initialized = 1;
    led_status_update(led, LED_MODE_STARTING, 0);
}

void led_status_update(LedStatus *led, LedStatusMode mode, uint64_t now_ms)
{
    if (!led || !led->initialized) return;
    led->mode = mode;
    int act = 0, user = 0;
    led_status_compute(mode, now_ms, &act, &user);
    if (act != led->last_act) {
        write_led_fd(led->act_fd, led->act_is_sysled, act);
        led->last_act = act;
    }
    if (user != led->last_user) {
        write_led_fd(led->user_fd, 0, user);
        led->last_user = user;
    }
}

void led_status_close(LedStatus *led)
{
    if (!led || !led->initialized) return;
    if (led->act_fd >= 0) {
        write_led_fd(led->act_fd, led->act_is_sysled, 0);
        close(led->act_fd);
        led->act_fd = -1;
    }
    if (led->user_fd >= 0) {
        write_led_fd(led->user_fd, 0, 0);
        close(led->user_fd);
        led->user_fd = -1;
    }
    led->last_act = 0;
    led->last_user = 0;
    led->initialized = 0;
}
