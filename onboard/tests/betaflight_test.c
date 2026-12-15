/* Captured BF 4.5.1/API1.46 replies, source-defined API1.48 extensions,
 * and adversarial wire cases. */
#include "msp.c"
#include "flight_control.h"
#include "control_guard.h"
#include <assert.h>
static void hex(MspClient *m,int cmd,const char *s)
{
 uint8_t wire[256];unsigned n=0,x;
 while(*s){assert(sscanf(s,"%2x",&x)==1);wire[n++]=x;s+=2;}
 uint8_t c=n^cmd;parse_byte(m,'$');parse_byte(m,'M');parse_byte(m,'>');
 parse_byte(m,n);parse_byte(m,cmd);
 for(unsigned i=0;i<n;++i){parse_byte(m,wire[i]);c^=wire[i];}parse_byte(m,c);
}
static void multiple(MspClient *m,int malformed)
{
 uint64_t now=monotonic_ms();m->bf_multi_pending_ms=now-8;
 m->bf_multi_count=2;m->bf_multi_ids[0]=108;m->bf_multi_ids[1]=102;
 /* attitude=(-9.6,10.9,339), gyro=(-4,2,-1) raw counts; acc is not 512/g */
 hex(m,230,malformed?"06a0ff6d0053011161fe98fe4d08fcff0200ffff000000000000":
                        "06a0ff6d0053011261fe98fe4d08fcff0200ffff000000000000");
}
int main(void)
{
 MspClient m={.fd=-1};
 hex(&m,1,"00012e");hex(&m,2,"4254464c");hex(&m,3,"040501");assert(msp_is_betaflight(&m));
 hex(&m,119,"000102061b070d0f131a1e1f20212223242d2f31333435");
 hex(&m,150,"3b0106002100000000000016000400001a04000000002300");
 assert(m.last_modes_ms && !msp_mode_active(&m,0) && m.arming_disabled_flags==4);
 hex(&m,111,"07004343430032000000000707000064ce07ce07ce0703");
 assert(m.tuning_valid && m.bf_rates_type==3 && m.bf_rc_rates[0]==7 && m.bf_rate_limit[2]==1998);
 hex(&m,125,"0000283200");hex(&m,44,"096c07dc051a0400750343080000e20400000000000000000000000000001e01000000000000");
#if DRONE_HW_VERSION == 2
 hex(&m,130,"0200004c0000000000f802");assert(m.battery_cells==2 && fabsf(m.battery_volts-7.6f)<1e-5);
#else
 hex(&m,130,"0100002300000000005e01");assert(m.battery_cells==1 && fabsf(m.battery_volts-3.5f)<1e-5);
#endif
 hex(&m,64,"0001030204050607");assert(m.rc_map[2]==3 && m.rc_map[3]==2);
 uint64_t now=monotonic_ms();assert(!flight_mapping_block_reason(&m,now));
 /* 2026.6.2 / API1.48: CalVer plus length-prefixed version string. */
 hex(&m,1,"000130");hex(&m,3,"1a060208323032362e362e32");assert(msp_is_betaflight(&m));
 hex(&m,150,"3b0106002100000000000016000400001a040000000023000300");
 assert(m.arming_disabled_flags==4 && m.last_modes_ms);
 /* RXLOSS must agree in the guard, status and log even without a mode bit. */
 assert(msp_failsafe_active(&m));
 for(unsigned bit=1;bit<=4;++bit){m.arming_disabled_flags=1U<<bit;assert(msp_failsafe_active(&m));}
 m.arming_disabled_flags=1U<<20;assert(!msp_failsafe_active(&m));
 m.arming_disabled_flags=4;

 hex(&m,111,"07004343430032000000000707000064ce07ce07ce070332");
 assert(m.tuning_valid && m.bf_thr_hover==50 && !flight_mapping_block_reason(&m,now));
 hex(&m,111,"07004343430032000000000707000064ce07ce07ce070333");
 assert(!strcmp(flight_mapping_block_reason(&m,now),"unsupported_bf_throttle_profile"));
 hex(&m,111,"07004343430032000000000707000064ce07ce07ce0703");assert(!m.tuning_valid);
 hex(&m,111,"07004343430032000000000707000064ce07ce07ce070332");
 m.api_minor=49;assert(!msp_is_betaflight(&m));m.api_minor=48;

 assert(fabsf(flight_rc_rate(&m,0,1750)-185*.01745329252f)<1e-5);
 assert(fabsf(flight_rc_rate(&m,2,1750)+185*.01745329252f)<1e-5);
 multiple(&m,0);assert(m.snapshot_count==1 && m.attitude_count==1 && m.imu_count==1);
 assert(fabsf(m.yaw_deg-339)<1e-5 && fabsf(m.rates_rad_s[0]+4*(2000.0f/32768)*.01745329252f)<1e-6);
 assert(!m.accel_valid && !m.accel_count && m.snapshot_supported && m.gyro_history_count==1);
 uint64_t stamp=m.last_snapshot_ms;multiple(&m,1);
 assert(m.snapshot_count==1 && m.last_snapshot_ms==stamp && m.bf_rejected==1);
 m.bf_multi_pending_ms=monotonic_ms()-41;m.bf_multi_count=2;
 hex(&m,230,"0600000000000012000000000000000000000000000000000000");
 assert(m.snapshot_count==1 && m.bf_rejected==2);
 /* Unsolicited legacy sensor packets and truncated profiles cannot freshen it. */
 hex(&m,108,"000000000000");hex(&m,102,"000000000000000000000000000000000000");
 assert(m.snapshot_count==1 && m.last_snapshot_ms==stamp);
 hex(&m,111,"0700434343003200000000");assert(!m.tuning_valid);
 assert(!strcmp(flight_mapping_block_reason(&m,monotonic_ms()),"rc_profile_stale"));
 /* Extended dynamic mode bitsets and failsafe flags; avoid assuming mode IDs are bit indices. */
 m.box_count=40;for(int i=0;i<40;++i)m.box_ids[i]=100+i;m.box_ids[35]=50;
 hex(&m,150,"00000000210000000000000000000001081a08000000000000");
 assert(msp_mode_active(&m,50) && m.active_modes_length==5 && m.arming_disabled_flags==8);
 unsigned errors=m.errors;const uint8_t bad[]={'$','M','>',0,108,0};
 for(unsigned i=0;i<sizeof(bad);++i)parse_byte(&m,bad[i]);
 assert(m.errors==errors+1);
 /* Discrete inversion across all supported independent-axis curves, expos,
  * deadbands and rate limits. Brute force establishes the global nearest PWM. */
 m.bf_midrc=1500;m.deadband=5;m.yaw_deadband=7;
 for(int type=0;type<4;++type)for(int expo=0;expo<=100;expo+=50) {
   m.bf_rates_type=type;
   for(int axis=0;axis<3;++axis) {
     m.bf_expo[axis]=expo;m.bf_rc_rates[axis]=type==3?7+axis:100+axis*10;
     m.rates[axis]=type==3?67+axis:70;m.bf_rate_limit[axis]=axis==1?200:1998;
     for(int k=-40;k<=40;++k) {
       float target=k*.25f;unsigned chosen=flight_rate_rc(&m,axis,target);
       float err=fabsf(flight_rc_rate(&m,axis,chosen)-target),best=1e9f;
       for(int pwm=1000;pwm<=2000;++pwm)best=fminf(best,fabsf(flight_rc_rate(&m,axis,pwm)-target));
       assert(err<=best+2e-6f);
     }
   }
 }
 /* The crash flight's -1741 raw roll count was read as -30.386 rad/s,
  * tripping the 30 rad/s hold gate. BMI270's actual rate is -1.855 rad/s. */
 MspClient flight={.fd=-1,.api_major=1,.api_minor=48,.fc_major=26,.fc_minor=6};
 strcpy(flight.fc_variant,"BTFL");flight.accel_pending_ms=monotonic_ms()-8;
 hex(&flight,102,"00000000000033f962040b00000000000000");
 assert(flight.imu_valid && fabsf(flight.rates_rad_s[0]+1.85463f)<.0001f);
 assert(fabsf(flight.gyro_history[0].rates[0]-flight.rates_rad_s[0])<1e-6f);
 /* Standard MSP_ALTITUDE (109): baroAltCm=+123 cm, vario=-45 cm/s */
 hex(&m,109,"7b000000d3ff");
 assert(m.baro_valid && fabsf(m.baro_alt_m-1.23f)<1e-5f && fabsf(m.baro_vario_m_s+0.45f)<1e-5f);
 /* Custom 0x2F31 v2 (24 bytes) with DRONE_MISSION_FLAG_BARO_VALID (0x20): baroAltCm=+256 cm, vario=+30 cm/s */
 {
  uint8_t p2[24]={2,0x39,0,0,0,0,0xe8,0x03,0,0,0,0,0,0,0x10,0x27,0,0,0x00,0x01,0,0,0x1e,0};
  uint8_t hdr[5]={0,0x31,0x2f,24,0};
  uint8_t crc=0;
  parse_byte(&m,'$');parse_byte(&m,'X');parse_byte(&m,'>');
  for(unsigned i=0;i<5;++i){parse_byte(&m,hdr[i]);crc=crc8_dvb_s2(crc,hdr[i]);}
  for(unsigned i=0;i<24;++i){parse_byte(&m,p2[i]);crc=crc8_dvb_s2(crc,p2[i]);}
  parse_byte(&m,crc);
  assert(m.mission_supported && (m.mission_fc_flags & DRONE_MISSION_FLAG_BARO_VALID));
  assert(fabsf(m.baro_alt_m-2.56f)<1e-5f && fabsf(m.baro_vario_m_s-0.30f)<1e-5f);
 }
 /* Direct rate+thrust 0x2F32 wire encoding + RC-curve bypass when FC advertises DIRECT_SUPPORTED */
 {
  int fds[2];
  assert(pipe(fds)==0);
  MspClient tx=m;
  tx.fd=fds[1];
  tx.mission_supported=1;
  tx.mission_fc_flags=DRONE_MISSION_FLAG_DIRECT_SUPPORTED|DRONE_MISSION_FLAG_BARO_VALID;
  tx.tuning_valid=0; /* Direct drive must NOT block on Betaflight RC rates profile */
  assert(flight_mapping_block_reason(&tx,monotonic_ms())==NULL);
  const float rates[3]={1.0f,-2.0f,0.5f}; /* ~57.3, -114.6, +28.6 deg/s */
  assert(msp_send_direct_ctrl(&tx,1,0.4567f,rates)==0);
  uint8_t pkt[32];
  ssize_t nr=read(fds[0],pkt,sizeof(pkt));
  assert(nr==21 && pkt[0]=='$' && pkt[1]=='X' && pkt[2]=='<' && pkt[3]==0);
  assert(pkt[4]==0x32 && pkt[5]==0x2f && pkt[6]==12 && pkt[7]==0);
  assert(pkt[8]==1 && pkt[9]==1);
  uint16_t thr_pm=(uint16_t)pkt[10]|((uint16_t)pkt[11]<<8);
  assert(thr_pm==4567);
  int16_t rr=le_i16(pkt+12), pr=le_i16(pkt+14), yr=le_i16(pkt+16);
  assert(rr==573 && pr==-1146 && yr==286);
  uint8_t crc=0;
  for(unsigned i=3;i<20;++i) crc=crc8_dvb_s2(crc,pkt[i]);
  assert(pkt[20]==crc);
  close(fds[0]); close(fds[1]);
 }
 /* Correct legacy decoding still cannot qualify as the flight snapshot. */
 assert(!strcmp(control_block_reason(&flight,5,monotonic_ms(),1),"fc_snapshot_required"));
 puts("Betaflight PASS: real 4.5.1 payloads and source-defined 2026.6.2 extensions, bat/Actual/RC map/status extensions, multiple framing, request ages, crash-flight BMI270 gyro units, snapshot-only control, unavailable acc scale, malformed/checksum rejection, 4 rate curve inverses");
 return 0;
}
