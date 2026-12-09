#include "../led_status.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    int a = -1, u = -1;

    /* READY_IDLE: ACT 1 Hz slow blink, USER solid ON */
    led_status_compute(LED_MODE_READY_IDLE, 100, &a, &u);
    assert(a == 1 && u == 1);
    led_status_compute(LED_MODE_READY_IDLE, 600, &a, &u);
    assert(a == 0 && u == 1);

    /* NOT_READY: ACT 4 Hz fast blink, USER OFF */
    led_status_compute(LED_MODE_NOT_READY, 50, &a, &u);
    assert(a == 1 && u == 0);
    led_status_compute(LED_MODE_NOT_READY, 150, &a, &u);
    assert(a == 0 && u == 0);

    /* ACTIVE_HOVER: ACT solid ON, USER 2 Hz blink */
    led_status_compute(LED_MODE_ACTIVE_HOVER, 100, &a, &u);
    assert(a == 1 && u == 1);
    led_status_compute(LED_MODE_ACTIVE_HOVER, 350, &a, &u);
    assert(a == 1 && u == 0);

    /* ACTIVE_LOCKED: ACT solid ON, USER 8 Hz rapid blink */
    led_status_compute(LED_MODE_ACTIVE_LOCKED, 30, &a, &u);
    assert(a == 1 && u == 1);
    led_status_compute(LED_MODE_ACTIVE_LOCKED, 90, &a, &u);
    assert(a == 1 && u == 0);

    /* WARNING_LAND: alternating 8 Hz */
    led_status_compute(LED_MODE_WARNING_LAND, 30, &a, &u);
    assert(a == 1 && u == 0);
    led_status_compute(LED_MODE_WARNING_LAND, 90, &a, &u);
    assert(a == 0 && u == 1);

    /* FAULT: ACT OFF, USER triple-pulse */
    led_status_compute(LED_MODE_FAULT, 50, &a, &u);
    assert(a == 0 && u == 1);
    led_status_compute(LED_MODE_FAULT, 250, &a, &u);
    assert(a == 0 && u == 1);
    led_status_compute(LED_MODE_FAULT, 450, &a, &u);
    assert(a == 0 && u == 1);
    led_status_compute(LED_MODE_FAULT, 700, &a, &u);
    assert(a == 0 && u == 0);

    assert(strcmp(led_status_mode_name(LED_MODE_READY_IDLE), "ready_idle") == 0);
    assert(strcmp(led_status_mode_name(LED_MODE_ACTIVE_HOVER), "active_hover") == 0);

    /* Safe no-op init/update/close on host without RV1103 GPIO */
    LedStatus led;
    led_status_init(&led);
    assert(led.initialized == 1);
    led_status_update(&led, LED_MODE_READY_IDLE, 100);
    assert(led.mode == LED_MODE_READY_IDLE);
    led_status_close(&led);
    assert(led.initialized == 0);

    puts("test_led_status PASS");
    return 0;
}
