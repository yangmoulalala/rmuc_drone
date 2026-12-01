/* Read settings/modes; apply only the user-selected AUX4 takeover ranges. */
#include "msp.c"
#include <stdlib.h>
#include "fc_link.h"
#include "flight_control.h"
static int exchange(MspClient *m,unsigned cmd,const uint8_t *p,unsigned n)
{
    unsigned before=m->replies;int k;
    if(cmd<=255){if(msp_send_v1(m,(uint16_t)cmd,p,(uint8_t)n))return -1;}
    else {
        uint8_t b[256],crc=0;unsigned j;
        if(n>240)return -1;
        b[0]='$';b[1]='X';b[2]='<';b[3]=0;b[4]=cmd;b[5]=cmd>>8;b[6]=n;b[7]=n>>8;
        if(n)memcpy(b+8,p,n);
        for(j=3;j<8+n;++j)crc=crc8_dvb_s2(crc,b[j]);
        b[8+n]=crc;
        if(write(m->fd,b,9+n)!=(ssize_t)(9+n))return -1;
    }
    for(k=0;k<100 && m->replies==before;++k){usleep(5000);msp_poll(m);}
    return m->replies>before && m->command==cmd?0:-1;
}
static int query(MspClient *m,unsigned cmd,const char *label)
{
 unsigned j;
 if(exchange(m,cmd,NULL,0)){printf("%s=unavailable\n",label);return -1;}
 printf("%s=",label);for(j=0;j<m->last_message_length;++j)printf("%02x",m->payload[j]);puts("");
 return 0;
}
static int bf_setup(MspClient *m,int argc,char **argv)
{
 if(query(m,64,"rx_map") || query(m,119,"box_ids") || query(m,150,"status_ex"))return 1;
 if(!m->last_modes_ms || msp_mode_active(m,0)) {
   fprintf(stderr,"BF probe requires disarmed FC\n");return 1;
 }
 if(argc==2 && (!strcmp(argv[1],"--apply-aux4") || !strcmp(argv[1],"--reboot") ||
                !strcmp(argv[1],"--read-opflow"))) {
   fprintf(stderr,"BF settings are read-only; iNAV write/import commands are unavailable\n");return 1;
 }
 if(query(m,111,"rc_tuning") || query(m,125,"rc_deadband") ||
    query(m,44,"rx_config") || query(m,130,"battery_state") ||
    query(m,105,"rc") || query(m,34,"mode_ranges_before"))return 1;
 if(argc==2 && !strcmp(argv[1],"--read-control-diagnostics")) {
   if(msp_mode_active(m,50)) {
     fprintf(stderr,"Control diagnostics require Override off\n");return 1;
   }
   if(query(m,112,"pid") || query(m,94,"pid_advanced") ||
      query(m,92,"filter_config") || query(m,90,"advanced_config") ||
      query(m,150,"status_after_diagnostics"))return 1;
   if(msp_mode_active(m,0) || msp_mode_active(m,50)) {
     fprintf(stderr,"FC state changed during read-only diagnostics\n");return 1;
   }
   puts("read_only_control_diagnostics=1");
 }
 msp_probe_bf_snapshot(m);
 if(argc==2 && !strcmp(argv[1],"--bench")) {
   if(msp_mode_active(m,50)) {fprintf(stderr,"Disable Override before bench\n");return 1;}
   FcLink link;FcLinkStats stats={0};
   if(fc_link_start(&link,m))return 1;
   if(!m->bf_custom_snapshot) {fprintf(stderr,"Snapshot v2 is required before bench RC output\n");fc_link_stop(&link,m);return 1;}
   unsigned rc_hz=70;
   unsigned feedback_hz=FC_FEEDBACK_HZ;
   uint64_t start=monotonic_ms(),next=start;unsigned sent=0;int failed=0;
   while(monotonic_ms()-start<15000) {
     usleep(500);fc_link_read(&link,m,&stats);
     uint64_t now=monotonic_ms();
     if(!m->last_modes_ms || now-m->last_modes_ms>750 || msp_mode_active(m,0) || msp_mode_active(m,50)) {
       fprintf(stderr,"Bench state changed; stop RC test\n");failed=1;break;
     }
     if(now>=next) {
       uint16_t rc[8]={1500,1500,1500,1500,1000,1000,1000,1000};
       if(m->rc_map_count<4 || m->rc_map[3]>=4) {failed=1;break;}
       rc[m->rc_map[3]]=1000;
       if(fc_link_send_rc(&link,rc)) {failed=1;break;}
       ++sent;next=start+(uint64_t)sent*1000/rc_hz;
       if(next<now)next=now+1000/rc_hz;
     }
   }
   fc_link_stop(&link,m);double seconds=(monotonic_ms()-start)*.001;
   printf("bench_seconds=%.3f attitude_hz=%.3f gyro_hz=%.3f paired_hz=%.3f rc_tx_hz=%.3f rc_ack_hz=%.3f "
          "attitude_timeouts=%u imu_timeouts=%u multiple_timeouts=%u rejected=%u checksum_errors=%u tx_errors=%u io_errors=%u missed=%u max_late_us=%u\n",
          seconds,m->attitude_count/seconds,m->imu_count/seconds,m->snapshot_count/seconds,sent/seconds,
          m->rc_ack_count/seconds,m->bf_att_timeouts,m->bf_imu_timeouts,m->bf_multi_timeouts,m->bf_rejected,m->errors,
          stats.tx_errors,stats.io_errors,stats.missed_deadlines,stats.max_lateness_us);
   if(failed || m->snapshot_count/seconds<feedback_hz*.90 || sent/seconds<rc_hz*.95 ||
      m->rc_ack_count/seconds<rc_hz*.95 || m->bf_multi_timeouts || m->bf_rejected ||
      m->errors || stats.io_errors || stats.tx_errors)return 1;
 } else {
   FcLink link;if(fc_link_start(&link,m))return 1;
   uint64_t end=monotonic_ms()+500;
   do {usleep(5000);fc_link_read(&link,m,NULL);}while(monotonic_ms()<end && !m->snapshot_count);
   fc_link_stop(&link,m);
 }
 printf("telemetry_interface=%s telemetry_ok=%d atomic_snapshot=%d "
        "roll_deg=%.1f pitch_deg=%.1f yaw_deg=%.1f gyro_rad_s=%.5f,%.5f,%.5f\n",
        m->bf_custom_snapshot?"betaflight_snapshot_v2":"betaflight_snapshot_v2_unavailable",m->snapshot_count>0,
        m->bf_custom_snapshot,m->roll_deg,m->pitch_deg,m->yaw_deg,
        m->rates_rad_s[0],m->rates_rad_s[1],m->rates_rad_s[2]);
 printf("snapshot_protocol=%d snapshot_ok=%d snapshot_rtt_ms=%u snapshot_fc_us=%u\n",
        m->bf_custom_snapshot?2:0,m->snapshot_count>0,m->snapshot_rtt_ms,m->snapshot_fc_us);
 const char *reason=flight_mapping_block_reason(m,monotonic_ms());
 printf("armed=%d override=%d angle=%d failsafe=%d msp_errors=%u battery_cells=%d battery_volts=%.2f "
        "rates_type=%u arming_disabled_flags=%u mapping_state=%s\n",
        msp_mode_active(m,0),msp_mode_active(m,50),msp_mode_active(m,1),
        msp_failsafe_active(m),m->errors,
        m->battery_cells,m->battery_volts,m->bf_rates_type,m->arming_disabled_flags,reason?reason:"ready");
 return m->snapshot_count?0:1;
}
int main(int argc,char **argv)
{
 MspClient m;uint8_t modes[256];unsigned n,i;int apply=argc==2 && !strcmp(argv[1],"--apply-aux4");
 const char setting[]="msp_override_channels";
 if(msp_open(&m,"/dev/ttyS4")){perror("uart");return 1;}
 if(query(&m,1,"api") || query(&m,2,"fc_variant") || query(&m,3,"fc_version"))return 1;
 if(!strcmp(m.fc_variant,"BTFL")) {
   if(!msp_is_betaflight(&m)) {fprintf(stderr,"Unsupported BF version/API; expected 4.5.x/API1.46 or 2026.6.x/API1.48\n");return 1;}
   int result=bf_setup(&m,argc,argv);msp_close(&m);return result;
 }
 if(argc==2 && !strcmp(argv[1],"--read-opflow")){
   /* One-shot import only; the flight runtime never queries these settings. */
   const char scale[]="opflow_scale",align[]="align_opflow";
   if(query(&m,119,"box_ids") || query(&m,113,"active_boxes") ||
      msp_mode_active(&m,0) || msp_mode_active(&m,50)) {
     fprintf(stderr,"Opflow import requires disarmed FC and Override off\n");return 1;
   }
   if(exchange(&m,0x1003,(const uint8_t *)scale,sizeof(scale)) || m.last_message_length!=4)
     return 1;
   uint32_t bits=le_u32(m.payload);float value;memcpy(&value,&bits,sizeof(value));
   if(!isfinite(value) || value<=0.01f || value>10000.0f)return 1;
   printf("opflow_scale=%.9g\n",(double)value);
   if(exchange(&m,0x1003,(const uint8_t *)align,sizeof(align)) || m.last_message_length!=1 ||
      m.payload[0]>8)return 1;
   printf("align_opflow=%u\n",m.payload[0]);
   if(query(&m,126,"sensor_alignment") || query(&m,14,"calibration_data"))return 1;
   puts("read_only_opflow_import=1");msp_close(&m);return 0;
 }
 if(argc==2 && !strcmp(argv[1],"--read-control-interface")){
   if(msp_send_request(&m,MSP2_DRONE_STATE_SNAPSHOT)){msp_close(&m);return 1;}
   for(int wait=0;wait<60 && !m.snapshot_count;++wait){usleep(1000);msp_poll(&m);}
   printf("snapshot_protocol=2 snapshot_ok=%d snapshot_rtt_ms=%u snapshot_fc_us=%u\n",
          m.snapshot_count>0,m.snapshot_rtt_ms,m.snapshot_fc_us);
   int ok=m.snapshot_count>0;msp_close(&m);return ok?0:1;
 }
 query(&m,1,"api");query(&m,3,"fc_version");query(&m,64,"rx_map");
 if(query(&m,119,"box_ids") || query(&m,113,"active_boxes"))return 1;
 if(msp_mode_active(&m,0)){fprintf(stderr,"FC is armed; refusing configuration changes\n");return 1;}
 if(query(&m,34,"mode_ranges_before"))return 1;
 n=m.last_message_length;memcpy(modes,m.payload,n);
 if(!exchange(&m,0x1003,(const uint8_t *)setting,sizeof(setting))){
   printf("override_mask=");for(i=0;i<m.last_message_length;++i)printf("%02x",m.payload[i]);puts("");
   if(m.last_message_length!=4 || m.payload[0]!=15 || m.payload[1] || m.payload[2] || m.payload[3]){
     fprintf(stderr,"Override mask must be exactly 15 (main four channels only)\n");return 1;
   }
 } else {fprintf(stderr,"Cannot read override mask\n");return 1;}
 query(&m,111,"rc_tuning");query(&m,38,"board_alignment");query(&m,105,"rc");
 if(argc==2 && !strcmp(argv[1],"--read-adaptation")){
   query(&m,125,"rc_deadband");query(&m,0x2060,"rate_dynamics");query(&m,0x2002,"analog");
   puts("read_only_adaptation_probe=1");
 }
 if(argc==2 && !strcmp(argv[1],"--reboot")){
   if(exchange(&m,68,NULL,0)){fprintf(stderr,"reboot acknowledgement unavailable\n");return 1;}
   puts("disarmed_fc_reboot_acknowledged=1");msp_close(&m);return 0;
 }
 if(apply){
   unsigned overrides=0,angles=0;uint8_t desired[256];
   if(n!=160){fprintf(stderr,"Unexpected mode range length\n");return 1;}
   memcpy(desired,modes,n);
   for(i=0;i+3<n;i+=4){
     if(modes[i]==50 && modes[i+2]<modes[i+3]){
       if(modes[i+1]==3){desired[i+2]=36;desired[i+3]=48;++overrides;}
       else if(modes[i+1]==1)memset(desired+i,0,4);
       else {fprintf(stderr,"Unexpected override AUX\n");return 1;}
     } else if(modes[i]==1 && modes[i+1]==3 && modes[i+2]<modes[i+3]){
       desired[i+2]=0;desired[i+3]=36;++angles;
     }
   }
   if(overrides!=1 || angles!=1){fprintf(stderr,"Unexpected number of existing mode bindings\n");return 1;}
   for(i=0;i<n;i+=4){
     uint8_t record[5];
     if(!memcmp(desired+i,modes+i,4))continue;
     record[0]=i/4;memcpy(record+1,desired+i,4);
     if(exchange(&m,35,record,5))goto rollback;
   }
   if(exchange(&m,34,NULL,0) || m.last_message_length!=n || memcmp(m.payload,desired,n))goto rollback;
   if(exchange(&m,250,NULL,0))goto rollback;
   puts("saved_aux4_high_override_low_mid_angle=1");
   goto done;
rollback:
   fprintf(stderr,"Configuration failed; restoring original ranges\n");
   for(i=0;i<n;i+=4){uint8_t record[5];record[0]=i/4;memcpy(record+1,modes+i,4);if(exchange(&m,35,record,5))fprintf(stderr,"rollback failed at slot %u\n",i/4);}
   exchange(&m,250,NULL,0);return 1;
 }
done:
 query(&m,34,"mode_ranges_after");query(&m,113,"active_boxes_after");
 printf("armed=%d override=%d angle=%d failsafe=%d msp_errors=%u\n",msp_mode_active(&m,0),msp_mode_active(&m,50),msp_mode_active(&m,1),msp_failsafe_active(&m),m.errors);
 msp_close(&m);return 0;
}
