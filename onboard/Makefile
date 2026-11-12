CC ?= gcc
CFLAGS ?= -O2 -std=gnu99 -Wall -Wextra -Werror
LDLIBS = -lm
ARM_CC ?= ../.toolchains/arm-rockchip830-linux-uclibcgnueabihf/bin/arm-rockchip830-linux-uclibcgnueabihf-gcc
NATIVE = build/native
ARM = build/arm
COMMON = vision.c msp.c control_guard.c obs.c policy_runtime.c
HEADERS = vision.h msp.h control_guard.h obs.h policy_runtime.h policy.h
PROGRAMS = drone_shadow vision_test policy_test msp_guard_test camera_reset

.PHONY: all test arm clean
all: $(addprefix $(NATIVE)/,$(PROGRAMS))

$(NATIVE) $(ARM):
	mkdir -p $@

$(NATIVE)/drone_shadow: drone_shadow.c $(COMMON) $(HEADERS) | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ drone_shadow.c $(COMMON) $(LDLIBS)

$(NATIVE)/camera_reset: camera_reset.c | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ camera_reset.c

$(NATIVE)/vision_test: vision_test.c vision.c vision.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ vision_test.c vision.c $(LDLIBS)

$(NATIVE)/policy_test: policy_test.c policy_runtime.c policy_runtime.h policy.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ policy_test.c policy_runtime.c $(LDLIBS)

$(NATIVE)/msp_guard_test: msp_guard_test.c msp.c msp.h control_guard.c control_guard.h | $(NATIVE)
	$(CC) $(CFLAGS) -o $@ msp_guard_test.c control_guard.c $(LDLIBS)

test: all
	$(NATIVE)/vision_test
	$(NATIVE)/policy_test fixtures/golden.txt
	$(NATIVE)/msp_guard_test

arm: $(ARM)/drone_shadow $(ARM)/camera_reset $(ARM)/fc_setup

$(ARM)/drone_shadow: drone_shadow.c $(COMMON) $(HEADERS) | $(ARM)
	$(ARM_CC) $(CFLAGS) -o $@ drone_shadow.c $(COMMON) $(LDLIBS)

$(ARM)/camera_reset: camera_reset.c | $(ARM)
	$(ARM_CC) $(CFLAGS) -o $@ camera_reset.c

$(ARM)/fc_setup: fc_setup.c msp.c msp.h | $(ARM)
	$(ARM_CC) $(CFLAGS) -o $@ fc_setup.c $(LDLIBS)

clean:
	rm -rf build
