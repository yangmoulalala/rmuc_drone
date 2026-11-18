"""Check companion rates and board serial defaults against actual Betaflight source.

Run: DRONE_FC_SOURCE=work/betaflight-2026.6.2 python3 -m tools.test_betaflight_source
The C function bodies are extracted unmodified from the selected firmware tree.
"""
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / os.environ.get("DRONE_FC_SOURCE", "work/betaflight-2026.6.2")


def function(text, name):
    start = re.search(r"^(?:static )?(?:float|void) " + name + r"\(", text, re.M).start()
    opening = text.index("{", start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]


def main():
    rc = (SOURCE / "src/main/fc/rc.c").read_text()
    serial = (SOURCE / "src/main/io/serial.c").read_text()
    names = ["applyBetaflightRates", "applyRaceFlightRates", "applyKissRates", "applyActualRates"]
    limits = "\n".join(re.findall(r"^#define (?:SETPOINT_RATE_LIMIT_MIN|SETPOINT_RATE_LIMIT_MAX|RC_RATE_INCREMENTAL) .+$", rc, re.M))
    prelude = r'''
#include "flight_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#define MAX(a,b) ((a)>(b)?(a):(b))
#define power3(x) ((x)*(x)*(x))
#define power5(x) ((x)*(x)*(x)*(x)*(x))
static float constrainf(float x,float a,float b){return fminf(b,fmaxf(a,x));}
static struct {unsigned char rcRates[3],rcExpo[3],rates[3];} profile;
#define currentControlRateProfile (&profile)
#define SERIAL_PORT_USART2 1
#define SERIAL_PORT_USART3 2
#define SERIAL_PORT_UART4 3
#define USE_VTX
#include "config.h"
#define SERIAL_PORT_COUNT 5
#define FUNCTION_MSP 1
#define FUNCTION_RX_SERIAL 64
#define FUNCTION_VTX_MSP 131072
#define FUNCTION_VTX_SMARTAUDIO 2048
#define BAUD_115200 5
#define BAUD_57600 4
#define BAUD_AUTO 0
typedef struct {int identifier,msp_baudrateIndex,gps_baudrateIndex,telemetry_baudrateIndex,blackbox_baudrateIndex;unsigned functionMask;} serialPortConfig_t;
typedef struct {serialPortConfig_t portConfigs[5];char reboot_character;int serial_update_rate_hz;} serialConfig_t;
static serialConfig_t config;
static const int serialPortIdentifiers[]={20,0,1,2,3};
static serialPortConfig_t *serialFindPortConfigurationMutable(int port){
 for(int i=0;i<5;i++)if(config.portConfigs[i].identifier==port)return &config.portConfigs[i];
 return NULL;
}
'''
    probe = r'''
int main(void){
 pgResetFn_serialConfig(&config);
 assert(config.portConfigs[0].functionMask==FUNCTION_MSP);
 assert(serialFindPortConfigurationMutable(1)->functionMask==FUNCTION_MSP);
 assert(serialFindPortConfigurationMutable(2)->functionMask==FUNCTION_RX_SERIAL);
 assert(serialFindPortConfigurationMutable(3)->functionMask==(FUNCTION_MSP|FUNCTION_VTX_MSP));
 assert(serialFindPortConfigurationMutable(1)->msp_baudrateIndex==BAUD_115200);
 assert(serialFindPortConfigurationMutable(3)->msp_baudrateIndex==BAUD_115200);
 float (*curves[])(int,float,float)={applyBetaflightRates,applyRaceFlightRates,applyKissRates,applyActualRates};
 MspClient m={.fc_major=26,.fc_minor=6,.fc_patch=2,.api_major=1,.api_minor=48,.bf_midrc=1500};
 strcpy(m.fc_variant,"BTFL");unsigned cases=0;float maxError=0;
 for(int type=0;type<4;type++)for(int expo=0;expo<=100;expo+=25)for(int rate=7;rate<=247;rate+=40){
  m.bf_rates_type=type;m.deadband=5;m.yaw_deadband=7;
  for(int axis=0;axis<3;axis++){
   profile.rcRates[axis]=m.bf_rc_rates[axis]=rate;
   profile.rcExpo[axis]=m.bf_expo[axis]=expo;
   profile.rates[axis]=m.rates[axis]=67+axis*10;
   m.bf_rate_limit[axis]=axis==1?200:1998;
   for(int pwm=1000;pwm<=2000;pwm++){
    int dead=axis==2?7:5;float v=pwm-1500.0f;
    float x=copysignf(fmaxf(0,fabsf(v)-dead)/(500-dead),v);
    float expected=curves[type](axis,x,fabsf(x));
    expected=constrainf(expected,-m.bf_rate_limit[axis],m.bf_rate_limit[axis]);
    expected*= (axis==2?-1:1)*.0174532925199433f;
    float actual=flight_rc_rate(&m,axis,pwm),error=fabsf(actual-expected);
    maxError=fmaxf(maxError,error);
    if(error>3e-5f){fprintf(stderr,"rate mismatch: type=%d axis=%d expo=%d rcRate=%d pwm=%d actual=%g expected=%g\n",type,axis,expo,rate,pwm,actual,expected);return 1;}
    cases++;
   }
  }
 }
 printf("Betaflight source PASS: %u rate comparisons (max error %.8g rad/s); actual board serial reset USB/UART2 MSP, UART3 RX, UART4 MSP+VTX at115200\n",cases,maxError);
}
'''
    with tempfile.TemporaryDirectory() as tmp:
        c = Path(tmp) / "probe.c"
        exe = Path(tmp) / "probe"
        c.write_text(prelude + limits + "\n" + "\n".join(function(rc, n) for n in names)
                     + "\n" + function(serial, "pgResetFn_serialConfig") + probe)
        subprocess.run(["cc", "-O2", "-std=gnu99", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT / "onboard"), "-I", str(SOURCE / "src/config/configs/BEFH/BETAFPVG473"),
                        str(c), str(ROOT / "onboard/flight_control.c"), "-lm", "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
