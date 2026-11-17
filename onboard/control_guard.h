#ifndef DRONE_CONTROL_GUARD_H
#define DRONE_CONTROL_GUARD_H
#include "msp.h"
#define TARGET_LOSS_RECOVERY_MS 500
#define TARGET_LOSS_GRACE_MS TARGET_LOSS_RECOVERY_MS
typedef struct {
    uint64_t valid_since_ms, last_valid_ms, last_step_ms;
    unsigned valid_streak;
    int initialized, have_valid, current_valid, acquired, can_coast, loss_latched;
} TargetGuard;
void target_guard_reset(TargetGuard *state);
void target_guard_observe(TargetGuard *state, uint64_t now, int valid, unsigned stable_ms);
void target_guard_rearm(TargetGuard *state);
void target_guard_disengage(TargetGuard *state);
void target_guard_sent(TargetGuard *state);
const char *target_guard_block_reason(const TargetGuard *state);
int target_guard_coasting(const TargetGuard *state);
long long target_guard_loss_ms(const TargetGuard *state, uint64_t now);
/* Return a human-readable reason; NULL means policy output may be used. */
const char *control_block_reason(const MspClient *msp,int valid_streak,uint64_t now,int camera_calibrated);
#endif
