#ifndef DRONE_CONTROL_GUARD_H
#define DRONE_CONTROL_GUARD_H
#include "msp.h"
/* Return a human-readable reason; NULL means policy output may be used. */
const char *control_block_reason(const MspClient *msp,int valid_streak,uint64_t now,int camera_calibrated);
#endif
