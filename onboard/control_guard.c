#include "control_guard.h"
#include <stddef.h>
#include <string.h>

void target_guard_reset(TargetGuard *s) {memset(s,0,sizeof(*s));}

static void target_guard_observe_grace(TargetGuard *s,uint64_t now,int valid,
                                       unsigned stable_ms,unsigned grace_ms)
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
        if(!s->can_coast || !s->have_valid || now-s->last_valid_ms>grace_ms) {
            if(s->can_coast)s->loss_latched=1;
            s->acquired=0;s->can_coast=0;
        }
    }
    if(s->loss_latched)s->acquired=0;
}

void target_guard_observe(TargetGuard *s,uint64_t now,int valid,unsigned stable_ms)
{
    target_guard_observe_grace(s,now,valid,stable_ms,TARGET_LOSS_RECOVERY_MS);
}

void target_guard_rearm(TargetGuard *s)
{
    s->loss_latched=0;s->can_coast=0;
    if(!s->current_valid)s->acquired=0;
}

void target_guard_observe_frame(TargetGuard *s,uint64_t now,int new_frame,int valid,unsigned stable_ms)
{
    if(new_frame || !valid)target_guard_observe(s,now,valid,stable_ms);
}

void target_guard_observe_frame_grace(TargetGuard *s,uint64_t now,int new_frame,
                                      int valid,unsigned stable_ms,unsigned grace_ms)
{
    if(new_frame || !valid)target_guard_observe_grace(s,now,valid,stable_ms,grace_ms);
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
    if(msp_is_betaflight(m) && !m->bf_custom_snapshot)return "fc_snapshot_required";
    if(!m->attitude_valid || now-m->last_attitude_ms>200)return "attitude_stale";
    if(!m->imu_valid || now-m->last_imu_ms>150)return "gyro_stale";
    if(!m->snapshot_supported)return "fc_snapshot_required";
    if(!m->last_snapshot_ms || now<m->last_snapshot_ms || now-m->last_snapshot_ms>MSP_SNAPSHOT_TIMEOUT_MS)
        return "fc_snapshot_stale";
    if(!m->box_count || !m->last_modes_ms || now-m->last_modes_ms>750)return "modes_stale";
    if(msp_failsafe_active(m))return "fc_failsafe";
    if(!msp_mode_active(m,50))return "manual_control";
    if(msp_mode_active(m,1) || msp_mode_active(m,2))return "angle_mode_conflict";
    if(!camera_calibrated)return "camera_uncalibrated";
    return NULL;
}

const char *control_visual_block_reason(int geometry_invalid,int policy_valid,
                                        int alignment_valid,int capture_fresh)
{
    if(geometry_invalid)return "camera_geometry_invalid";
    if(!policy_valid)return "policy_invalid";
    if(!alignment_valid)return "observation_alignment_invalid";
    if(!capture_fresh)return "capture_stale";
    return NULL;
}

int control_handoff_allow(ControlHandoff *s,int valid)
{
    if(!valid && s->commanded)s->released=1;
    return valid && !s->released;
}

int control_output_recoverable(const MspClient *m,uint64_t now)
{
    if(!m || !msp_is_betaflight(m) || !m->bf_custom_snapshot ||
       !m->snapshot_supported || !m->snapshot_count || !m->attitude_valid || !m->imu_valid ||
       !m->last_snapshot_ms || now<m->last_snapshot_ms ||
       now-m->last_snapshot_ms>MSP_SNAPSHOT_TIMEOUT_MS ||
       !m->last_attitude_ms || now<m->last_attitude_ms || now-m->last_attitude_ms>200 ||
       !m->last_imu_ms || now<m->last_imu_ms || now-m->last_imu_ms>150 ||
       !m->last_modes_ms || now<m->last_modes_ms || now-m->last_modes_ms>750 ||
       m->rc_count<8 || !m->last_rc_ms || now<m->last_rc_ms || now-m->last_rc_ms>1500 ||
       m->rc_map_count<4 || !m->active_modes_length)return 0;
    unsigned seen=0;int have_arm=0,have_override=0;
    for(int i=0;i<4;++i) {
        unsigned channel=m->rc_map[i];
        if(channel>=4 || (seen&(1U<<channel)))return 0;
        seen|=1U<<channel;
    }
    for(int i=0;i<m->box_count && i<8*m->active_modes_length;++i) {
        if(m->box_ids[i]==0)have_arm=1;
        if(m->box_ids[i]==50)have_override=1;
    }
    return have_arm && have_override && !msp_mode_active(m,0) &&
           !msp_mode_active(m,50) && !msp_failsafe_active(m);
}
