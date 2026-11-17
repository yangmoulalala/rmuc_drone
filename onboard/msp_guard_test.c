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

static void acquire(TargetGuard *s,uint64_t start)
{
 target_guard_reset(s);
 for(unsigned i=0;i<5;++i) {
  target_guard_observe(s,start+40*i,1,160);
  assert((target_guard_block_reason(s)==NULL)==(i==4));
 }
}

static void test_target_grace(void)
{
 TargetGuard s;
 target_guard_reset(&s);
 assert(target_guard_loss_ms(&s,1000)==-1);
 target_guard_observe(&s,1000,0,160);
 assert(target_guard_block_reason(&s)!=NULL && !target_guard_coasting(&s));
 /* Visual lock alone cannot continue unseen: a policy command must have
  * actually been sent successfully while the target was valid. */
 acquire(&s,1000);
 target_guard_observe(&s,1174,0,160);
 assert(target_guard_block_reason(&s)!=NULL && !target_guard_coasting(&s));
 acquire(&s,1000);target_guard_sent(&s);
 target_guard_observe(&s,1174,0,160);
 assert(target_guard_block_reason(&s)==NULL && target_guard_coasting(&s));
 assert(target_guard_loss_ms(&s,1174)==14);
 target_guard_sent(&s); /* Cannot refresh the last-seen deadline. */
 target_guard_observe(&s,1280,0,160);
 assert(target_guard_block_reason(&s)==NULL && target_guard_coasting(&s));
 assert(target_guard_loss_ms(&s,1280)==120);
 target_guard_observe(&s,1281,0,160);
 assert(target_guard_block_reason(&s)==NULL && target_guard_coasting(&s));
 /* Bounded level recovery expires at 500 ms and cannot pulse back on. */
 for(unsigned t=1300;t<=1660;t+=20)target_guard_observe(&s,t,0,160);
 assert(target_guard_block_reason(&s)==NULL);
 target_guard_observe(&s,1661,0,160);
 assert(!strcmp(target_guard_block_reason(&s),"target_loss_latched"));
 for(unsigned i=0;i<8;++i)target_guard_observe(&s,1670+40*i,1,160);
 assert(!strcmp(target_guard_block_reason(&s),"target_loss_latched"));
 target_guard_observe(&s,2400,1,160); /* camera gap cannot clear latch */
 assert(s.loss_latched);
 target_guard_rearm(&s);
 for(unsigned i=0;i<5;++i)target_guard_observe(&s,2410+40*i,1,160);
 assert(target_guard_block_reason(&s)==NULL);
 /* A short dropout followed by a valid image does not add another 160 ms
  * interruption. Invalid flags remain invalid during the grace interval. */
 acquire(&s,1000);target_guard_sent(&s);
 target_guard_observe(&s,1174,0,160);
 assert(!s.current_valid && target_guard_coasting(&s));
 target_guard_observe(&s,1188,1,160);
 assert(target_guard_block_reason(&s)==NULL && !target_guard_coasting(&s));
 assert(s.valid_streak==1 && s.current_valid);
 /* Manual/ARM/FAILSAFE transitions and other hard faults revoke coast. */
 target_guard_observe(&s,1202,0,160);target_guard_disengage(&s);
 assert(target_guard_block_reason(&s)!=NULL && !target_guard_coasting(&s));
 acquire(&s,1000);target_guard_sent(&s);target_guard_disengage(&s);
 target_guard_observe(&s,1174,0,160);
 assert(target_guard_block_reason(&s)!=NULL);
 /* Clock rollback and an excessive camera gap cannot reuse the old lock. */
 acquire(&s,1000);target_guard_sent(&s);
 target_guard_observe(&s,999,1,160);
 assert(target_guard_block_reason(&s)!=NULL && !s.can_coast);
 acquire(&s,1000);target_guard_sent(&s);
 target_guard_observe(&s,1411,1,160);
 assert(target_guard_block_reason(&s)!=NULL && !s.can_coast);
 /* Acquiring at different camera cadences uses physical milliseconds. */
 for(unsigned step=8;step<=33;step+=5) {
  target_guard_reset(&s);
  for(unsigned t=0;t<=200;t+=step) {
   target_guard_observe(&s,1000+t,1,160);
   assert((target_guard_block_reason(&s)==NULL)==(t>=160 && t/step>=4));
  }
 }
 puts("target grace: actual-send eligibility, 500 ms recovery, latched timeout/rearm, session/fault revocation and cadence PASS");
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
 assert(!m.imu_valid); /* Old MSP_RAW_IMU is not a control feedback path. */
 reply(&m,119,ids,5);reply(&m,113,flags,1);
 assert(msp_mode_active(&m,50) && !msp_mode_active(&m,1));
 m.imu_valid=1;m.snapshot_supported=1;m.last_snapshot_ms=now;
 m.attitude_valid=1;m.last_attitude_ms=now;m.last_imu_ms=now;m.last_modes_ms=now;
 assert(control_block_reason(&m,5,now,1)==NULL);
 assert(!strcmp(control_block_reason(&m,5,now,0),"camera_uncalibrated"));
 reason=control_block_reason(&m,0,now,1);assert(!strcmp(reason,"target_not_stable"));
 reason=control_block_reason(&m,5,now+251,1);assert(!strcmp(reason,"attitude_stale"));
 m.last_attitude_ms=now+251;
 reason=control_block_reason(&m,5,now+251,1);assert(!strcmp(reason,"gyro_stale"));
 m.last_imu_ms=now+1000;m.last_attitude_ms=now+1000;m.last_snapshot_ms=now+1000;
 reason=control_block_reason(&m,5,now+1000,1);assert(!strcmp(reason,"modes_stale"));
 m.last_snapshot_ms=now+1000;
 m.last_modes_ms=now+1000;m.active_modes[0]=0;
 assert(!strcmp(control_block_reason(&m,5,now+1000,1),"manual_control"));
 m.active_modes[0]=18;
 assert(!strcmp(control_block_reason(&m,5,now+1000,1),"angle_mode_conflict"));
 m.active_modes[0]=24;
 assert(!strcmp(control_block_reason(&m,5,now+1000,1),"fc_failsafe"));
 m.active_modes[0]=16;m.snapshot_supported=0;
 assert(!strcmp(control_block_reason(&m,5,now+1000,1),"fc_snapshot_required"));
 m.snapshot_supported=1;m.last_snapshot_ms=now+939;
 assert(!strcmp(control_block_reason(&m,5,now+1000,1),"fc_snapshot_stale"));
 test_target_grace();
 puts("strict snapshot requirement, dynamic mode mapping and output guards PASS");return 0;
}
