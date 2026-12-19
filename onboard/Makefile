CC ?= gcc
CFLAGS ?= -O2 -std=gnu99 -Wall -Wextra -Werror
LDLIBS = -lm
# Keep original 320 fixtures as regression coverage while the app defaults to V2 1152x320@92.6fps.
FIXTURE_CFLAGS = -DDRONE_HW_VERSION=1 -DVISION_WIDTH=320 -DVISION_HEIGHT=240 -DVISION_Y_SCALE=1.0f
SIM_VISION_CFLAGS ?= -DDRONE_HW_VERSION=2 -DVISION_WIDTH=1152 -DVISION_HEIGHT=320 -DVISION_Y_SCALE=2.0f
ARM_CC ?= ../.toolchains/arm-rockchip830-linux-uclibcgnueabihf/bin/arm-rockchip830-linux-uclibcgnueabihf-gcc
NATIVE = build/native
ARM = build/arm
COMMON = camera_worker.c fc_link.c raw10.c vision.c camera_model.c msp.c control_guard.c flight_control.c flight_safety.c flight_recorder.c viewer_ipc.c mtf02.c mtf_link.c target_eskf.c autopilot_core.c led_status.c
HEADERS = camera_worker.h fc_link.h hardware_config.h raw10.h vision.h camera_model.h msp.h control_guard.h flight_control.h flight_safety.h thrust_map.h flight_recorder.h viewer_ipc.h mtf02.h mtf_link.h target_eskf.h autopilot_core.h led_status.h
PROGRAMS = camera_worker_test betaflight_test fc_link_test raw10_test drone_shadow vision_test msp_guard_test flight_control_test flight_safety_test mtf02_test mtf_link_test msp_accel_test test_target_eskf test_autopilot_core test_led_status camera_reset camera_geometry_probe flight_recorder_test viewer_stream flight_recorder_worker libfull_sim.so libarena_geom.so

.PHONY: all test arm clean
all: $(addprefix $(NATIVE)/,$(PROGRAMS))

$(NATIVE) $(ARM):
	mkdir -p $@

$(NATIVE)/drone_shadow: drone_shadow.c $(COMMON) $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -pthread -o $@ drone_shadow.c $(COMMON) $(LDLIBS)

$(NATIVE)/camera_worker_test: tests/camera_worker_test.c drone_shadow.c $(COMMON) $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -I. -pthread -o $@ tests/camera_worker_test.c $(COMMON) $(LDLIBS)

$(NATIVE)/fc_link_test: tests/fc_link_test.c fc_link.c fc_link.h msp.c msp.h control_guard.c control_guard.h | $(NATIVE)
	$(CC) $(CFLAGS) -I. -pthread -o $@ tests/fc_link_test.c fc_link.c msp.c control_guard.c $(LDLIBS)

$(ARM)/fc_link_test: tests/fc_link_test.c fc_link.c fc_link.h msp.c msp.h control_guard.c control_guard.h | $(ARM)
	$(ARM_CC) $(CFLAGS) -I. -pthread -o $@ tests/fc_link_test.c fc_link.c msp.c control_guard.c $(LDLIBS)

$(NATIVE)/camera_reset: camera_reset.c | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ camera_reset.c

$(NATIVE)/flight_recorder_test: tests/flight_recorder_test.c flight_recorder.c flight_recorder.h | $(NATIVE)
	$(CC) $(CFLAGS) -I. -o $@ tests/flight_recorder_test.c flight_recorder.c

$(NATIVE)/mtf02_test: tests/mtf02_test.c mtf02.c mtf02.h | $(NATIVE)
	$(CC) $(CFLAGS) -I. -o $@ tests/mtf02_test.c mtf02.c

$(NATIVE)/mtf_link_test: tests/mtf_link_test.c mtf_link.c mtf_link.h mtf02.c mtf02.h | $(NATIVE)
	$(CC) $(CFLAGS) -I. -pthread -o $@ tests/mtf_link_test.c mtf_link.c mtf02.c

$(NATIVE)/msp_accel_test: tests/msp_accel_test.c msp.c msp.h | $(NATIVE)
	$(CC) $(CFLAGS) -I. -o $@ tests/msp_accel_test.c $(LDLIBS)

$(NATIVE)/test_target_eskf: tests/test_target_eskf.c target_eskf.c camera_model.c vision.c flight_control.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -I. -o $@ tests/test_target_eskf.c target_eskf.c camera_model.c vision.c flight_control.c msp.c $(LDLIBS)

$(NATIVE)/test_autopilot_core: tests/test_autopilot_core.c autopilot_core.c target_eskf.c flight_safety.c flight_control.c camera_model.c vision.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -I. -o $@ tests/test_autopilot_core.c autopilot_core.c target_eskf.c flight_safety.c flight_control.c camera_model.c vision.c msp.c $(LDLIBS)

$(NATIVE)/test_led_status: tests/test_led_status.c led_status.c led_status.h | $(NATIVE)
	$(CC) $(CFLAGS) -I. -o $@ tests/test_led_status.c led_status.c

$(NATIVE)/libfull_sim.so: full_sim_bridge.c autopilot_core.c target_eskf.c flight_control.c flight_safety.c msp.c vision.c camera_model.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) $(SIM_VISION_CFLAGS) -fPIC -shared -o $@ full_sim_bridge.c autopilot_core.c target_eskf.c flight_control.c flight_safety.c msp.c vision.c camera_model.c $(LDLIBS)

$(NATIVE)/libarena_geom.so: ../sim/arena_geom.c | $(NATIVE)
	$(CC) -O3 -std=gnu99 -Wall -Wextra -Werror -fPIC -shared -o $@ ../sim/arena_geom.c $(LDLIBS)

$(NATIVE)/viewer_stream: viewer_stream.c viewer_ipc.h vision.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ viewer_stream.c -lm

$(NATIVE)/flight_recorder_worker: flight_recorder.c flight_recorder.h | $(NATIVE)
	$(CC) $(CFLAGS) -DFLIGHT_RECORDER_WORKER -o $@ flight_recorder.c

$(NATIVE)/camera_geometry_probe: camera_geometry_probe.c camera_model.c camera_model.h hardware_config.h vision.c vision.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ camera_geometry_probe.c camera_model.c vision.c $(LDLIBS)

$(NATIVE)/raw10_test: tests/raw10_test.c raw10.c raw10.h vision.c vision.h | $(NATIVE)
	$(CC) $(CFLAGS) -I. $(FIXTURE_CFLAGS) -o $@ tests/raw10_test.c raw10.c vision.c $(LDLIBS)

$(NATIVE)/vision_test: tests/vision_test.c vision.c vision.h | $(NATIVE)
	$(CC) $(CFLAGS) -I. $(FIXTURE_CFLAGS) -o $@ tests/vision_test.c vision.c $(LDLIBS)

$(NATIVE)/msp_guard_test: tests/msp_guard_test.c msp.c msp.h control_guard.c control_guard.h | $(NATIVE)
	$(CC) $(CFLAGS) -I. -o $@ tests/msp_guard_test.c control_guard.c $(LDLIBS)

$(NATIVE)/flight_control_test: tests/flight_control_test.c flight_control.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -I. -o $@ tests/flight_control_test.c flight_control.c msp.c $(LDLIBS)

$(NATIVE)/flight_safety_test: tests/flight_safety_test.c flight_safety.c flight_control.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -I. -o $@ tests/flight_safety_test.c flight_safety.c flight_control.c msp.c $(LDLIBS)

$(NATIVE)/betaflight_test: tests/betaflight_test.c msp.c msp.h flight_control.c flight_control.h control_guard.c | $(NATIVE)
	$(CC) $(CFLAGS) -I. -o $@ tests/betaflight_test.c flight_control.c control_guard.c $(LDLIBS)

test: all
	$(NATIVE)/camera_worker_test
	$(NATIVE)/fc_link_test
	$(NATIVE)/fc_link_test --betaflight
	$(NATIVE)/fc_link_test --betaflight-custom
	$(NATIVE)/betaflight_test
	$(NATIVE)/raw10_test fixtures/sc3336-320x240.raw10
	$(NATIVE)/vision_test
	$(NATIVE)/msp_guard_test
	$(NATIVE)/flight_control_test
	$(NATIVE)/flight_safety_test
	$(NATIVE)/mtf02_test
	$(NATIVE)/mtf_link_test
	$(NATIVE)/msp_accel_test
	$(NATIVE)/test_target_eskf
	$(NATIVE)/test_autopilot_core
	$(NATIVE)/test_led_status
	$(NATIVE)/flight_recorder_test

arm: $(ARM)/drone_shadow $(ARM)/camera_reset $(ARM)/fc_setup $(ARM)/camera_geometry_probe $(ARM)/viewer_stream $(ARM)/flight_recorder_worker

$(ARM)/flight_recorder_worker: flight_recorder.c flight_recorder.h | $(ARM)
	$(ARM_CC) $(CFLAGS) -DFLIGHT_RECORDER_WORKER -o $@ flight_recorder.c

$(ARM)/viewer_stream: viewer_stream.c viewer_ipc.h vision.h | $(ARM)
	$(ARM_CC) $(CFLAGS) -o $@ viewer_stream.c -lm

$(ARM)/drone_shadow: drone_shadow.c $(COMMON) $(HEADERS) | $(ARM)
	$(ARM_CC) $(CFLAGS) -pthread -o $@ drone_shadow.c $(COMMON) $(LDLIBS)

$(ARM)/camera_reset: camera_reset.c | $(ARM)
	$(ARM_CC) $(CFLAGS) -o $@ camera_reset.c

$(ARM)/fc_setup: fc_setup.c msp.c msp.h fc_link.c fc_link.h flight_control.c flight_control.h | $(ARM)
	$(ARM_CC) $(CFLAGS) -pthread -o $@ fc_setup.c fc_link.c flight_control.c $(LDLIBS)

$(ARM)/camera_geometry_probe: camera_geometry_probe.c camera_model.c camera_model.h hardware_config.h vision.c vision.h | $(ARM)
	$(ARM_CC) $(CFLAGS) -o $@ camera_geometry_probe.c camera_model.c vision.c $(LDLIBS)

clean:
	rm -rf build
