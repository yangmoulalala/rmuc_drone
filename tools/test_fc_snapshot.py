"""Wire interoperability between the actual FC serializer and companion parser."""
from pathlib import Path
import subprocess
import tempfile
import os

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / os.environ.get('DRONE_FC_SOURCE', 'work/betaflight-2026.6.2')

PROBE = r'''
#include "msp.c"
#include "msp/drone_state_snapshot.h"
#include <assert.h>
static void receive(MspClient *m,const droneStateSnapshot_t *snapshot,int length,int version)
{
    uint8_t wire[36];sbuf_t dst;sbufInit(&dst,wire,wire+sizeof(wire));
    droneStateSnapshotWrite(&dst,snapshot);assert(dst.ptr-wire==36);wire[0]=version;
    uint8_t crc=0,header[5]={0,0x30,0x2f,(uint8_t)length,0};
    parse_byte(m,'$');parse_byte(m,'X');parse_byte(m,'>');
    for(unsigned i=0;i<5;++i){parse_byte(m,header[i]);crc=crc8_dvb_s2(crc,header[i]);}
    for(int i=0;i<length;++i){parse_byte(m,wire[i]);crc=crc8_dvb_s2(crc,wire[i]);}
    parse_byte(m,crc);
}
static void request(MspClient *m,droneStateSnapshot_t *s)
{
    s->requestId=++m->snapshot_next_id;
    m->snapshot_pending[0]=(MspSnapshotRequest){.id=s->requestId,.sent_ms=monotonic_ms()-8};
}
static void reply(MspClient *m,droneStateSnapshot_t *s)
{
    request(m,s);receive(m,s,36,2);
}
int main(void)
{
    MspClient m={0};
    droneStateSnapshot_t s={.flags=3,.timeUs=1000000,.attitudeAgeUs=2000,.gyroAgeUs=1000,
        .attitudeDecideg={-130,215,3599},.gyroMillidegS={90000,-45000,180000}};
    uint64_t before=monotonic_ms();reply(&m,&s);
    assert(m.snapshot_count==1 && m.imu_valid && m.attitude_valid && m.snapshot_supported);
    assert(fabsf(m.roll_deg+13)<1e-6 && fabsf(m.pitch_deg-21.5f)<1e-6);
    assert(fabsf(m.yaw_deg-359.9f)<1e-4 && fabsf(m.rates_rad_s[1]+.78539816f)<1e-5);
    assert(m.last_attitude_ms<=before-9 && m.last_imu_ms<=before-8);
    assert(m.gyro_history_count==1 && m.gyro_history[0].time_ms==m.last_imu_ms);
    uint64_t stamp=m.last_attitude_ms;
    receive(&m,&s,36,2); /* consumed request id */
    reply(&m,&s); /* duplicate FC sample with a new id */
    assert(m.snapshot_count==1 && m.last_attitude_ms==stamp);
    s.timeUs+=10000;request(&m,&s);receive(&m,&s,35,2);receive(&m,&s,36,1);
    assert(m.snapshot_count==1 && m.last_attitude_ms==stamp);
    s.gyroAgeUs=100001;reply(&m,&s);assert(m.snapshot_count==1 && !m.imu_valid && !m.attitude_valid);
    m.command=108;m.length=6;memset(m.payload,0,6);handle_message(&m);assert(!m.attitude_valid);
    m.command=102;m.length=18;memset(m.payload,0,18);handle_message(&m);assert(!m.imu_valid);
    s.gyroAgeUs=1000;s.flags=1;reply(&m,&s);assert(m.snapshot_count==1);
    s.flags=3;s.gyroMillidegS[0]=INT32_MAX;reply(&m,&s);assert(m.snapshot_count==1);
    s.gyroMillidegS[0]=90000;s.timeUs=100;reply(&m,&s);
    assert(m.snapshot_resets==1 && !m.attitude_valid && !m.imu_valid && !m.gyro_history_count);
    s.timeUs=10100;reply(&m,&s);assert(m.snapshot_count==2 && m.attitude_valid);
    m.snapshot_fc_us=0xfffffff0;s.timeUs=0x20;reply(&m,&s);
    assert(m.snapshot_count==3 && m.snapshot_resets==1); /* uint32 clock rollover */
    /* Two in-flight requests retain their own send time. A late response may
     * not borrow the newer request's timestamp. */
    s.timeUs+=10000;s.requestId=700;
    m.snapshot_pending[0]=(MspSnapshotRequest){.id=700,.sent_ms=monotonic_ms()-35};
    m.snapshot_pending[1]=(MspSnapshotRequest){.id=701,.sent_ms=monotonic_ms()-3};
    receive(&m,&s,36,2);assert(m.snapshot_rtt_ms>=35 && m.snapshot_count==4);
    assert(m.snapshot_pending[1].sent_ms);
    s.timeUs+=10000;s.requestId=701;receive(&m,&s,36,2);
    assert(m.snapshot_rtt_ms<10 && m.snapshot_count==5);
    stamp=m.last_imu_ms;s.timeUs+=10000;
    m.snapshot_pending[0]=(MspSnapshotRequest){.id=702,.sent_ms=monotonic_ms()-61};
    s.requestId=702;receive(&m,&s,36,2);
    assert(m.snapshot_count==5 && m.last_imu_ms==stamp);
    s.requestId=703;receive(&m,&s,36,2);assert(m.snapshot_count==5);
    MspClient old={0};request(&old,&s);receive(&old,&s,32,1);
    assert(!old.snapshot_supported && !old.attitude_valid && !old.imu_valid);
    /* Verify 0x2F31 mission telemetry serializer/parser wire compatibility */
    {
        droneMissionState_t ms={.flags=0x1B,.accelMillig={-120,45,1010},
            .impactPeakMillig=4350,.forwardDecelPeakMillig=3820,.jerkPeakDeciGs=1250,.timeUs=2345678};
        uint8_t mwire[18];sbuf_t mdst;sbufInit(&mdst,mwire,mwire+sizeof(mwire));
        droneMissionStateWrite(&mdst,&ms);assert(mdst.ptr-mwire==18);
        uint8_t mcrc=0,mhdr[5]={0,0x31,0x2f,18,0};
        parse_byte(&m,'$');parse_byte(&m,'X');parse_byte(&m,'>');
        for(unsigned i=0;i<5;++i){parse_byte(&m,mhdr[i]);mcrc=crc8_dvb_s2(mcrc,mhdr[i]);}
        for(int i=0;i<18;++i){parse_byte(&m,mwire[i]);mcrc=crc8_dvb_s2(mcrc,mwire[i]);}
        parse_byte(&m,mcrc);
        assert(m.mission_supported && m.mission_count==1 && m.mission_fc_flags==0x1B);
        assert(fabsf(m.mission_accel_g[0]+0.120f)<1e-5f && fabsf(m.mission_accel_g[2]-1.010f)<1e-5f);
        assert(fabsf(m.mission_impact_peak_g-4.350f)<1e-4f && fabsf(m.mission_forward_decel_peak_g-3.820f)<1e-4f);
        assert(fabsf(m.mission_jerk_peak_g_s-125.0f)<1e-3f && m.mission_fc_us==2345678);
    }
    puts("FC snapshot v2 + mission 0x2F31 PASS: real encoder/parser, request pairing and pipeline, units/signs, ages, duplicate/stale/schema/fault rejection, reboot/wrap; no legacy fallback");
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory() as temporary:
        source=Path(temporary)/'probe.c'
        source.write_text(PROBE)
        executable=Path(temporary)/'probe'
        stream=Path(temporary)/'streambuf.c'
        stream.write_text((FIRMWARE/'src/main/common/streambuf.c').read_text().replace('#include "platform.h"','').replace('#include "streambuf.h"','#include "common/streambuf.h"'))
        subprocess.run(['cc','-O2','-std=gnu99','-Wall','-Wextra','-Werror','-DNOINLINE=__attribute__((noinline))',
                        '-I',str(ROOT/'onboard'),'-I',str(FIRMWARE/'src/main'),str(source),
                        str(stream),'-lm','-o',str(executable)],check=True)
        subprocess.run([str(executable)],check=True)


if __name__=='__main__':
    main()
