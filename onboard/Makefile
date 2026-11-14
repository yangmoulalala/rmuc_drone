CC ?= gcc
CFLAGS ?= -O2 -std=gnu99 -Wall -Wextra -Werror
LDLIBS = -lm
# Keep original 320 fixtures as regression coverage while the app defaults to VGA.
FIXTURE_CFLAGS = -DVISION_WIDTH=320 -DVISION_HEIGHT=240
ARM_CC ?= ../.toolchains/arm-rockchip830-linux-uclibcgnueabihf/bin/arm-rockchip830-linux-uclibcgnueabihf-gcc
NATIVE = build/native
ARM = build/arm
COMMON = raw10.c vision.c camera_model.c msp.c control_guard.c obs.c policy_runtime.c temporal_obs.c flight_control.c flight_policy.c
HEADERS = hardware_config.h raw10.h vision.h camera_model.h msp.h control_guard.h obs.h policy_runtime.h policy.h temporal_obs.h flight_control.h flight_policy.h thrust_map.h
PROGRAMS = obs_timing_test raw10_test drone_shadow vision_test policy_test msp_guard_test flight_control_test camera_reset camera_geometry_probe

.PHONY: all test arm clean
all: $(addprefix $(NATIVE)/,$(PROGRAMS))

$(NATIVE) $(ARM):
	mkdir -p $@

$(NATIVE)/drone_shadow: drone_shadow.c $(COMMON) $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ drone_shadow.c $(COMMON) $(LDLIBS)

$(NATIVE)/camera_reset: camera_reset.c | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ camera_reset.c

$(NATIVE)/camera_geometry_probe: camera_geometry_probe.c camera_model.c camera_model.h hardware_config.h vision.c vision.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ camera_geometry_probe.c camera_model.c vision.c $(LDLIBS)

$(NATIVE)/obs_timing_test: obs_timing_test.c obs.c obs.h hardware_config.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ obs_timing_test.c obs.c $(LDLIBS)

$(NATIVE)/raw10_test: raw10_test.c raw10.c raw10.h vision.c vision.h | $(NATIVE)
	$(CC) $(CFLAGS) $(FIXTURE_CFLAGS) -o $@ raw10_test.c raw10.c vision.c $(LDLIBS)

$(NATIVE)/vision_test: vision_test.c vision.c vision.h | $(NATIVE)
	$(CC) $(CFLAGS) $(FIXTURE_CFLAGS) -o $@ vision_test.c vision.c $(LDLIBS)

$(NATIVE)/policy_test: policy_test.c policy_runtime.c policy_runtime.h policy.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ policy_test.c policy_runtime.c $(LDLIBS)

$(NATIVE)/msp_guard_test: msp_guard_test.c msp.c msp.h control_guard.c control_guard.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ msp_guard_test.c control_guard.c $(LDLIBS)

$(NATIVE)/flight_control_test: flight_control_test.c flight_control.c flight_policy.c temporal_obs.c obs.c policy_runtime.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ flight_control_test.c flight_control.c flight_policy.c temporal_obs.c obs.c policy_runtime.c msp.c $(LDLIBS)

test: all
	$(NATIVE)/obs_timing_test
	$(NATIVE)/raw10_test fixtures/sc3336-320x240.raw10
	$(NATIVE)/vision_test
	$(NATIVE)/policy_test fixtures/golden_hw110_14deg.txt
	$(NATIVE)/msp_guard_test
	$(NATIVE)/flight_control_test
	python3 ../tools/test_camera_model.py
	python3 ../tools/test_camera_distortion.py
	python3 ../tools/test_preview_dimensions.py

arm: $(ARM)/drone_shadow $(ARM)/camera_reset $(ARM)/fc_setup $(ARM)/camera_geometry_probe

$(ARM)/drone_shadow: drone_shadow.c $(COMMON) $(HEADERS) | $(ARM)
	$(ARM_CC) $(CFLAGS) -o $@ drone_shadow.c $(COMMON) $(LDLIBS)

$(ARM)/camera_reset: camera_reset.c | $(ARM)
	$(ARM_CC) $(CFLAGS) -o $@ camera_reset.c

$(ARM)/fc_setup: fc_setup.c msp.c msp.h | $(ARM)
	$(ARM_CC) $(CFLAGS) -o $@ fc_setup.c $(LDLIBS)

$(ARM)/camera_geometry_probe: camera_geometry_probe.c camera_model.c camera_model.h hardware_config.h vision.c vision.h | $(ARM)
	$(ARM_CC) $(CFLAGS) -o $@ camera_geometry_probe.c camera_model.c vision.c $(LDLIBS)

clean:
	rm -rf build
