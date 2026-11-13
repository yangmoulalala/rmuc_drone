#include "control_guard.h"
#include <stddef.h>
const char *control_block_reason(const MspClient *m,int streak,uint64_t now,int camera_calibrated)
{
    if(streak<5)return "target_not_stable";
    if(!m->attitude_valid || now-m->last_attitude_ms>250)return "attitude_stale";
    if(!m->imu_valid || now-m->last_imu_ms>250)return "gyro_stale";
    if(!m->box_count || !m->last_modes_ms || now-m->last_modes_ms>750)return "modes_stale";
    if(msp_mode_active(m,27))return "fc_failsafe";
    if(!msp_mode_active(m,50))return "manual_control";
    if(msp_mode_active(m,1) || msp_mode_active(m,2))return "angle_mode_conflict";
    if(!camera_calibrated)return "camera_uncalibrated";
    return NULL;
}
