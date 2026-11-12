#include "msp.c"
#include "control_guard.h"
#include <assert.h>
static void reply(MspClient *m,unsigned cmd,const uint8_t *p,unsigned n)
{
 unsigned i;uint8_t sum=(uint8_t)n^(uint8_t)cmd;
 parse_byte(m,'$');parse_byte(m,'M');parse_byte(m,'>');parse_byte(m,(uint8_t)n);parse_byte(m,(uint8_t)cmd);
 for(i=0;i<n;++i){parse_byte(m,p[i]);sum^=p[i];}parse_byte(m,sum);
}
int main(void){
 MspClient m;uint8_t imu[18]={0};uint8_t ids[]={0,1,2,27,50};uint8_t flags[]={16};
 uint64_t now=10000;const char *reason;
 memset(&m,0,sizeof(m));
 reply(&m,200,NULL,0);assert(m.rc_ack_count==1);
 imu[6]=90;imu[8]=0xd3;imu[9]=0xff;imu[10]=180;
 reply(&m,102,imu,18);
 assert(m.imu_valid && fabsf(m.rates_rad_s[0]-1.5707963f)<1e-5f);
 assert(fabsf(m.rates_rad_s[1]+0.7853982f)<1e-5f);
 assert(fabsf(m.rates_rad_s[2]-3.1415927f)<1e-5f);
 reply(&m,119,ids,5);reply(&m,113,flags,1);
 assert(msp_mode_active(&m,50) && !msp_mode_active(&m,1));
 m.attitude_valid=1;m.last_attitude_ms=now;m.last_imu_ms=now;m.last_modes_ms=now;
 assert(control_block_reason(&m,5,now)==NULL);
 reason=control_block_reason(&m,0,now);assert(!strcmp(reason,"target_not_stable"));
 reason=control_block_reason(&m,5,now+251);assert(!strcmp(reason,"attitude_stale"));
 m.last_attitude_ms=now+251;
 reason=control_block_reason(&m,5,now+251);assert(!strcmp(reason,"gyro_stale"));
 m.last_imu_ms=now+1000;m.last_attitude_ms=now+1000;
 reason=control_block_reason(&m,5,now+1000);assert(!strcmp(reason,"modes_stale"));
 m.last_modes_ms=now+1000;m.active_modes[0]=0;
 assert(!strcmp(control_block_reason(&m,5,now+1000),"manual_control"));
 m.active_modes[0]=18;
 assert(!strcmp(control_block_reason(&m,5,now+1000),"angle_mode_conflict"));
 m.active_modes[0]=24;
 assert(!strcmp(control_block_reason(&m,5,now+1000),"fc_failsafe"));
 puts("gyro decoding, dynamic mode mapping and output guards PASS");return 0;
}
