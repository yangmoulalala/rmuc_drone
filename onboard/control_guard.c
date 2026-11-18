#include "control_guard.h"
#include <stddef.h>
#include <string.h>

void target_guard_reset(TargetGuard *s) {memset(s,0,sizeof(*s));}

void target_guard_observe(TargetGuard *s,uint64_t now,int valid,unsigned stable_ms)
{
    if(s->initialized && (now<s->last_step_ms || now-s->last_step_ms>250)) {
        int latched=s->loss_latched || s->can_coast;
        target_guard_reset(s);s->loss_latched=latched;
    }
    s->initialized=1;s->last_step_ms=now;s->current_valid=!!valid;
    if(valid) {
        if(!s->valid_streak)s->valid_since_ms=now;
        if(s->valid_streak<5)++s->valid_streak;
        s->last_valid_ms=now;s->have_valid=1;
        if(s->valid_streak>=5 && now-s->valid_since_ms>=stable_ms)s->acquired=1;
    } else {
        s->valid_streak=0;
        /* Grace requires an actual, successful policy send after acquisition.
         * Never invent a detection or extend the last-valid deadline. */
        if(!s->can_coast || !s->have_valid || now-s->last_valid_ms>TARGET_LOSS_RECOVERY_MS) {
            if(s->can_coast)s->loss_latched=1;
            s->acquired=0;s->can_coast=0;
        }
    }
    if(s->loss_latched)s->acquired=0;
}

void target_guard_rearm(TargetGuard *s)
{
    s->loss_latched=0;s->can_coast=0;
    if(!s->current_valid)s->acquired=0;
}

void target_guard_disengage(TargetGuard *s)
{
    s->can_coast=0;
    if(!s->current_valid)s->acquired=0;
}

void target_guard_sent(TargetGuard *s)
{
    if(s->acquired && s->current_valid)s->can_coast=1;
}

const char *target_guard_block_reason(const TargetGuard *s)
{
    return s->loss_latched?"target_loss_latched":s->acquired?NULL:"target_not_stable";
}

int target_guard_coasting(const TargetGuard *s)
{
    return s->acquired && s->can_coast && !s->current_valid;
}

long long target_guard_loss_ms(const TargetGuard *s,uint64_t now)
{
    return s->have_valid && now>=s->last_valid_ms?(long long)(now-s->last_valid_ms):-1;
}

const char *control_block_reason(const MspClient *m,int streak,uint64_t now,int camera_calibrated)
{
    if(streak<5)return "target_not_stable";
    if(!m->attitude_valid || now-m->last_attitude_ms>200)return "attitude_stale";
    if(!m->imu_valid || now-m->last_imu_ms>150)return "gyro_stale";
    if(!m->snapshot_supported)return "fc_snapshot_required";
    if(!m->last_snapshot_ms || now<m->last_snapshot_ms || now-m->last_snapshot_ms>MSP_SNAPSHOT_TIMEOUT_MS)
        return "fc_snapshot_stale";
    if(!m->box_count || !m->last_modes_ms || now-m->last_modes_ms>750)return "modes_stale";
    if(msp_mode_active(m,27) || (msp_is_betaflight(m) &&
       (m->arming_disabled_flags & ((1U<<2)|(1U<<3)|(1U<<4)))))return "fc_failsafe";
    if(!msp_mode_active(m,50))return "manual_control";
    if(msp_mode_active(m,1) || msp_mode_active(m,2))return "angle_mode_conflict";
    if(!camera_calibrated)return "camera_uncalibrated";
    return NULL;
}
