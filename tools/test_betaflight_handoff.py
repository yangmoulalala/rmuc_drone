"""Offline proof of receiver handback using the actual deployed firmware source."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / os.environ.get("DRONE_FC_SOURCE", "work/betaflight-2026.6.2")


def main():
    rx = (SOURCE / "src/main/rx/msp.c").read_text()
    override = (SOURCE / "src/main/rx/msp_override.c").read_text()
    # Compile unmodified state and functions, with only hardware/clock stubs.
    rx = rx[rx.index("static uint16_t mspFrame["):rx.index("static uint8_t rxMspFrameStatus(")]
    override = override[override.index("uint16_t rxMspOverrideReadRawRc("):override.rindex("#endif")]
    prelude = r'''
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
#define MAX_SUPPORTED_RC_CHANNEL_COUNT 16
#define UNUSED(x) (void)(x)
typedef uint32_t timeMs_t;
static timeMs_t clockMs;
static timeMs_t millis(void){return clockMs;}
typedef struct rxRuntimeState_s {
    uint16_t (*rcReadRawFn)(const struct rxRuntimeState_s *,uint8_t);
} rxRuntimeState_t;
typedef struct {uint16_t rx_min_usec,rx_max_usec;unsigned msp_override_channels_mask;} rxConfig_t;
static float constrainf(float x,float lo,float hi){return x<lo?lo:x>hi?hi:x;}
static bool mode;
#define IS_RC_MODE_ACTIVE(x) (mode)
static uint16_t receiver(const rxRuntimeState_t *s,uint8_t ch){UNUSED(s);return ch==2?1660:1510;}
'''
    probe = r'''
int main(void){
    rxRuntimeState_t state={.rcReadRawFn=receiver};
    rxConfig_t config={.rx_min_usec=885,.rx_max_usec=2115,.msp_override_channels_mask=15};
    uint16_t frame[8]={1500,1500,1000,1500,2000,2000,1000,1000};
    mode=true;clockMs=1000;
    assert(rxMspOverrideReadRawRc(&state,&config,2)==1660); /* no companion frame */
    rxMspFrameReceive(frame,8);
    assert(rxMspOverrideReadRawRc(&state,&config,2)==1000);
    clockMs=1100;assert(rxMspOverrideReadRawRc(&state,&config,2)==1000);
    clockMs=1101;
    for(int ch=0;ch<8;ch++)assert(rxMspOverrideReadRawRc(&state,&config,ch)==receiver(&state,ch));
    /* Repeated protection frames reproduce the original throttle clamp. */
    for(int i=0;i<10;i++){
        clockMs+=14;rxMspFrameReceive(frame,8);
        assert(rxMspOverrideReadRawRc(&state,&config,2)==1000);
    }
    clockMs+=101;assert(rxMspOverrideReadRawRc(&state,&config,2)==1660);
    rxMspFrameReceive(frame,8);mode=false;
    assert(rxMspOverrideReadRawRc(&state,&config,2)==1660);
    puts("Betaflight actual-source PASS: all channels return to RX after 101 ms; repeated minimum-throttle frames prevent handback");
}
'''
    with tempfile.TemporaryDirectory(dir=ROOT / "onboard/build") as tmp:
        source = Path(tmp) / "handoff.c"
        binary = Path(tmp) / "handoff"
        source.write_text(prelude + rx + override + probe)
        subprocess.run(["cc", "-std=gnu99", "-O2", "-Wall", "-Wextra", "-Werror",
                        str(source), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
