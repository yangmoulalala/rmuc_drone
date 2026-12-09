CC ?= gcc
CFLAGS ?= -O2 -std=gnu99 -Wall -Wextra -Werror
LDLIBS = -lm
# Keep original 320 fixtures as regression coverage while the app defaults to wide-FOV 1152x320.
FIXTURE_CFLAGS = -DVISION_WIDTH=320 -DVISION_HEIGHT=240 -DVISION_Y_SCALE=1.0f
SIM_VISION_CFLAGS ?= -DVISION_WIDTH=800 -DVISION_HEIGHT=424 -DVISION_Y_SCALE=1.5f
ARM_CC ?= ../.toolchains/arm-rockchip830-linux-uclibcgnueabihf/bin/arm-rockchip830-linux-uclibcgnueabihf-gcc
NATIVE = build/native
ARM = build/arm
COMMON = camera_worker.c fc_link.c raw10.c vision.c camera_model.c msp.c control_guard.c obs.c policy_runtime.c temporal_obs.c flight_control.c flight_policy.c flight_safety.c flight_recorder.c viewer_ipc.c mtf02.c mtf_link.c position_hold.c vertical_estimator.c strike_estimator.c mission_control.c target_eskf.c autopilot_core.c led_status.c
HEADERS = camera_worker.h fc_link.h hardware_config.h raw10.h vision.h camera_model.h msp.h control_guard.h obs.h policy_runtime.h policy.h temporal_obs.h flight_control.h flight_policy.h flight_safety.h thrust_map.h flight_recorder.h viewer_ipc.h mtf02.h mtf_link.h position_hold.h vertical_estimator.h strike_estimator.h mission_control.h target_eskf.h autopilot_core.h led_status.h
PROGRAMS = camera_worker_test takeover_test betaflight_test fc_link_test hold_timing_test hold_horizontal_test obs_timing_test raw10_test drone_shadow vision_test policy_test msp_guard_test flight_control_test flight_safety_test mtf02_test mtf_link_test position_hold_test vertical_estimator_test msp_accel_test mission_control_test test_target_eskf test_autopilot_core test_led_status camera_reset camera_geometry_probe flight_recorder_test viewer_stream flight_recorder_worker libmission_sim.so libfull_sim.so libarena_geom.so

.PHONY: all test arm clean
all: $(addprefix $(NATIVE)/,$(PROGRAMS))

$(NATIVE) $(ARM):
	mkdir -p $@

$(NATIVE)/drone_shadow: drone_shadow.c $(COMMON) $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -pthread -o $@ drone_shadow.c $(COMMON) $(LDLIBS)

$(NATIVE)/camera_worker_test: camera_worker_test.c $(COMMON) $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -pthread -o $@ camera_worker_test.c $(COMMON) $(LDLIBS)

$(NATIVE)/takeover_test: takeover_test.c control_guard.c position_hold.c vertical_estimator.c flight_safety.c flight_control.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ takeover_test.c control_guard.c position_hold.c vertical_estimator.c flight_safety.c flight_control.c msp.c $(LDLIBS)

$(NATIVE)/fc_link_test: fc_link_test.c fc_link.c fc_link.h msp.c msp.h control_guard.c control_guard.h | $(NATIVE)
	$(CC) $(CFLAGS) -pthread -o $@ fc_link_test.c fc_link.c msp.c control_guard.c $(LDLIBS)

$(ARM)/fc_link_test: fc_link_test.c fc_link.c fc_link.h msp.c msp.h control_guard.c control_guard.h | $(ARM)
	$(ARM_CC) $(CFLAGS) -pthread -o $@ fc_link_test.c fc_link.c msp.c control_guard.c $(LDLIBS)

$(NATIVE)/camera_reset: camera_reset.c | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ camera_reset.c

$(NATIVE)/flight_recorder_test: flight_recorder_test.c flight_recorder.c flight_recorder.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ flight_recorder_test.c flight_recorder.c

$(NATIVE)/mtf02_test: mtf02_test.c mtf02.c mtf02.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ mtf02_test.c mtf02.c

$(NATIVE)/mtf_link_test: mtf_link_test.c mtf_link.c mtf_link.h mtf02.c mtf02.h | $(NATIVE)
	$(CC) $(CFLAGS) -pthread -o $@ mtf_link_test.c mtf_link.c mtf02.c

$(NATIVE)/position_hold_test: position_hold_test.c position_hold.c vertical_estimator.c position_hold.h flight_safety.c flight_control.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ position_hold_test.c position_hold.c vertical_estimator.c flight_safety.c flight_control.c $(LDLIBS)

$(NATIVE)/hold_timing_test: hold_timing_test.c msp.c position_hold.c vertical_estimator.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ hold_timing_test.c vertical_estimator.c $(LDLIBS)

$(NATIVE)/hold_horizontal_test: hold_horizontal_test.c position_hold.c vertical_estimator.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ hold_horizontal_test.c position_hold.c vertical_estimator.c $(LDLIBS)

$(NATIVE)/vertical_estimator_test: vertical_estimator_test.c vertical_estimator.c vertical_estimator.h msp.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ vertical_estimator_test.c vertical_estimator.c $(LDLIBS)

$(NATIVE)/msp_accel_test: msp_accel_test.c msp.c msp.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ msp_accel_test.c $(LDLIBS)

$(NATIVE)/mission_control_test: mission_control_test.c mission_control.c strike_estimator.c vertical_estimator.c flight_control.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ mission_control_test.c mission_control.c strike_estimator.c vertical_estimator.c flight_control.c msp.c $(LDLIBS)

$(NATIVE)/test_target_eskf: tests/test_target_eskf.c target_eskf.c camera_model.c vision.c flight_control.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ tests/test_target_eskf.c target_eskf.c camera_model.c vision.c flight_control.c msp.c $(LDLIBS)

$(NATIVE)/test_autopilot_core: tests/test_autopilot_core.c autopilot_core.c target_eskf.c flight_safety.c flight_control.c camera_model.c vision.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ tests/test_autopilot_core.c autopilot_core.c target_eskf.c flight_safety.c flight_control.c camera_model.c vision.c msp.c $(LDLIBS)

$(NATIVE)/test_led_status: tests/test_led_status.c led_status.c led_status.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ tests/test_led_status.c led_status.c

$(NATIVE)/libmission_sim.so: mission_sim_bridge.c mission_control.c strike_estimator.c vertical_estimator.c flight_control.c control_guard.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -fPIC -shared -o $@ mission_sim_bridge.c mission_control.c strike_estimator.c vertical_estimator.c flight_control.c control_guard.c msp.c $(LDLIBS)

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

$(NATIVE)/flight_safety_test: flight_safety_test.c flight_safety.c flight_control.c flight_policy.c temporal_obs.c obs.c policy_runtime.c msp.c $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ flight_safety_test.c flight_safety.c flight_control.c flight_policy.c temporal_obs.c obs.c policy_runtime.c msp.c $(LDLIBS)

$(NATIVE)/betaflight_test: betaflight_test.c msp.c msp.h flight_control.c flight_control.h control_guard.c | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ betaflight_test.c flight_control.c control_guard.c $(LDLIBS)

test: all
	$(NATIVE)/camera_worker_test
	$(NATIVE)/takeover_test
	$(NATIVE)/fc_link_test
	$(NATIVE)/fc_link_test --betaflight
	$(NATIVE)/fc_link_test --betaflight-custom
	$(NATIVE)/betaflight_test
	$(NATIVE)/obs_timing_test
	$(NATIVE)/raw10_test fixtures/sc3336-320x240.raw10
	$(NATIVE)/vision_test
	$(NATIVE)/policy_test fixtures/golden_hw110_14deg.txt
	$(NATIVE)/msp_guard_test
	$(NATIVE)/flight_control_test
	$(NATIVE)/flight_safety_test
	$(NATIVE)/mtf02_test
	$(NATIVE)/mtf_link_test
	$(NATIVE)/position_hold_test
	$(NATIVE)/hold_timing_test
	$(NATIVE)/hold_horizontal_test
	$(NATIVE)/vertical_estimator_test
	$(NATIVE)/msp_accel_test
	$(NATIVE)/mission_control_test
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
