/* Read settings/modes; apply only the user-selected AUX4 takeover ranges. */
#include "msp.c"
#include <stdlib.h>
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
int main(int argc,char **argv)
{
 MspClient m;uint8_t modes[256];unsigned n,i;int apply=argc==2 && !strcmp(argv[1],"--apply-aux4");
 const char setting[]="msp_override_channels";
 if(msp_open(&m,"/dev/ttyS4")){perror("uart");return 1;}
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
 printf("armed=%d override=%d angle=%d failsafe=%d msp_errors=%u\n",msp_mode_active(&m,0),msp_mode_active(&m,50),msp_mode_active(&m,1),msp_mode_active(&m,27),m.errors);
 msp_close(&m);return 0;
}
