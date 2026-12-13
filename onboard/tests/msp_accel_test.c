#include "msp.c"
#include <assert.h>

static MspClient input(float roll,float pitch)
{
    MspClient m={0};m.attitude_valid=1;m.last_attitude_ms=monotonic_ms()-1;
    m.accel_pending_ms=monotonic_ms()-5;m.roll_deg=roll;m.pitch_deg=pitch;
    m.command=MSP_ACCEL_COMMAND;m.length=18;return m;
}
static void acceleration(MspClient *m,float x,float y,float z)
{
    float v[3]={x,y,z};
    for(int i=0;i<3;++i) {
        int16_t q=lrintf(v[i]*512);m->payload[2*i]=(uint8_t)q;m->payload[2*i+1]=(uint8_t)(q>>8);
    }
    handle_message(m);
}
int main(void)
{
    MspClient m=input(0,0);acceleration(&m,0,0,1);
    assert(m.accel_valid && fabsf(m.accel_up_m_s2)<.001f && m.accel_count==1);
    assert(!m.imu_valid && !m.last_imu_ms && !m.snapshot_count);
    m=input(0,0);acceleration(&m,0,0,1.2f);assert(fabsf(m.accel_up_m_s2-1.962f)<.02f);
    float r=20*.01745329252f,p=-15*.01745329252f;
    m=input(20,-15);acceleration(&m,-sinf(p),sinf(r)*cosf(p),cosf(r)*cosf(p));
    assert(m.accel_valid && fabsf(m.accel_up_m_s2)<.02f);
    m=input(0,0);m.accel_pending_ms=0;acceleration(&m,0,0,1);assert(!m.accel_valid && m.accel_rejected==1);
    m=input(0,0);m.accel_pending_ms=monotonic_ms()-41;acceleration(&m,0,0,1);assert(!m.accel_valid);
    m=input(0,0);m.length=17;acceleration(&m,0,0,1);assert(!m.accel_valid);
    m=input(0,0);m.last_attitude_ms=monotonic_ms()-61;acceleration(&m,0,0,1);assert(!m.accel_valid);
    m=input(0,0);acceleration(&m,0,0,9);assert(!m.accel_valid);
    puts("MSP acceleration PASS: 512counts/g, gravity/tilt removal, request timing, rejection, no legacy gyro fallback");
    return 0;
}
