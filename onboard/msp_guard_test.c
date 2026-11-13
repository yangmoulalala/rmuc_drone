#include "msp.c"
#include "control_guard.h"
#include <assert.h>
static void reply(MspClient *m,unsigned cmd,const uint8_t *p,unsigned n)
{
 unsigned i;uint8_t sum=(uint8_t)n^(uint8_t)cmd;
 parse_byte(m,'$');parse_byte(m,'M');parse_byte(m,'>');parse_byte(m,(uint8_t)n);parse_byte(m,(uint8_t)cmd);
 for(i=0;i<n;++i){parse_byte(m,p[i]);sum^=p[i];}parse_byte(m,sum);
}
static void reply_v2(MspClient *m,unsigned cmd,const uint8_t *p,unsigned n)
{
 unsigned i;uint8_t crc=0,header[5]={0,cmd,cmd>>8,n,n>>8};
 parse_byte(m,'$');parse_byte(m,'X');parse_byte(m,'>');
 for(i=0;i<5;++i){parse_byte(m,header[i]);crc=crc8_dvb_s2(crc,header[i]);}
 for(i=0;i<n;++i){parse_byte(m,p[i]);crc=crc8_dvb_s2(crc,p[i]);}
 parse_byte(m,crc);
}
int main(void){
 MspClient m;uint8_t imu[18]={0};uint8_t ids[]={0,1,2,27,50};uint8_t flags[]={16};
 uint64_t now=10000;const char *reason;
 memset(&m,0,sizeof(m));
 {
   uint8_t analog[24]={0x10,0x40,0x01}; /* 320 centivolts, 1S */
   uint8_t tuning[11]={100,80,70,70,60,0,50,0,0,0,75};
   uint8_t deadband[5]={5,7,0,0,0},dyn[6]={100,100,10,10,0,0};
   reply_v2(&m,0x2002,analog,2);assert(!m.battery_valid);
   reply_v2(&m,0x2002,analog,24);
   assert(m.battery_valid && m.battery_cells==1 && fabsf(m.battery_volts-3.2f)<1e-6f);
   reply(&m,111,tuning,10);assert(!m.tuning_valid);
   reply(&m,111,tuning,11);reply(&m,125,deadband,5);reply_v2(&m,0x2060,dyn,6);
   assert(m.tuning_valid && m.rc_expo==80 && m.yaw_expo==75 && m.rates[2]==60);
   assert(m.deadband_valid && m.deadband==5 && m.yaw_deadband==7);
   assert(m.dynamics_valid && m.rate_dynamics[0]==100);
 }
 reply(&m,200,NULL,0);assert(m.rc_ack_count==1);
 imu[6]=90;imu[8]=0xd3;imu[9]=0xff;imu[10]=180;
 reply(&m,102,imu,18);
 assert(m.imu_valid && fabsf(m.rates_rad_s[0]-1.5707963f)<1e-5f);
 assert(fabsf(m.rates_rad_s[1]+0.7853982f)<1e-5f);
 assert(fabsf(m.rates_rad_s[2]-3.1415927f)<1e-5f);
 reply(&m,119,ids,5);reply(&m,113,flags,1);
 assert(msp_mode_active(&m,50) && !msp_mode_active(&m,1));
 m.attitude_valid=1;m.last_attitude_ms=now;m.last_imu_ms=now;m.last_modes_ms=now;
 assert(control_block_reason(&m,5,now,1)==NULL);
 assert(!strcmp(control_block_reason(&m,5,now,0),"camera_uncalibrated"));
 reason=control_block_reason(&m,0,now,1);assert(!strcmp(reason,"target_not_stable"));
 reason=control_block_reason(&m,5,now+251,1);assert(!strcmp(reason,"attitude_stale"));
 m.last_attitude_ms=now+251;
 reason=control_block_reason(&m,5,now+251,1);assert(!strcmp(reason,"gyro_stale"));
 m.last_imu_ms=now+1000;m.last_attitude_ms=now+1000;
 reason=control_block_reason(&m,5,now+1000,1);assert(!strcmp(reason,"modes_stale"));
 m.last_modes_ms=now+1000;m.active_modes[0]=0;
 assert(!strcmp(control_block_reason(&m,5,now+1000,1),"manual_control"));
 m.active_modes[0]=18;
 assert(!strcmp(control_block_reason(&m,5,now+1000,1),"angle_mode_conflict"));
 m.active_modes[0]=24;
 assert(!strcmp(control_block_reason(&m,5,now+1000,1),"fc_failsafe"));
 puts("gyro decoding, dynamic mode mapping and output guards PASS");return 0;
}
