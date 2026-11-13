"""Export the candidate's Newton-to-RC adapter and verify its C implementation."""
import subprocess
from pathlib import Path
import numpy as np
import torch
from sim.params import ThrustModel
from sim.thrust import inverse


def export_and_check(config, out):
    m = ThrustModel(**config)
    c1, c2 = m.calibration_c1, m.calibration_c2
    lo, hi = m.local_u_min, m.local_u_max
    flo, fhi = c1*lo+c2*lo*lo, c1*hi+c2*hi*hi
    header = out/'thrust_map.h'
    header.write_text(f'''/* Local candidate adapter; NOT wired into onboard runtime.
 * Local ANGLE-flight IMU proxy only; tails and full thrust are assumptions.
 * Caller must supply measured battery volts. Policy action remains Newtons.
 */
#ifndef DRONE_CANDIDATE_THRUST_MAP_H
#define DRONE_CANDIDATE_THRUST_MAP_H
#include <math.h>
static inline float candidate_thrust_rc_us(float force_n, float voltage_v) {{
    if (!(voltage_v > 0.0f) || !isfinite(voltage_v) || !isfinite(force_n)) return NAN;
    float y = fmaxf(force_n, 0.0f) * powf({m.reference_voltage:.12g}f / voltage_v, 2.0f);
    float u;
    if (y < {flo:.12g}f) u = y * {lo/flo:.12g}f;
    else if (y > {fhi:.12g}f) u = {hi:.12g}f + (y - {fhi:.12g}f) * {(1-hi)/(m.tail_full_thrust-fhi):.12g}f;
    else u = 2.0f*y / ({c1:.12g}f + sqrtf({c1*c1:.12g}f + {4*c2:.12g}f*y));
    return 1000.0f + 1000.0f*fminf(1.0f, fmaxf(0.0f, u));
}}
static inline int candidate_thrust_in_support(float rc_us, float voltage_v) {{
    return rc_us >= {1000+1000*lo:.6f}f && rc_us <= {1000+1000*hi:.6f}f &&
           voltage_v >= {m.voltage_min:.6f}f && voltage_v <= {m.voltage_max:.6f}f;
}}
#endif
''')
    source = out/'thrust_map_test.c'
    source.write_text('''#include "thrust_map.h"
#include <stdio.h>
int main(void) {
    float t, v;
    while (scanf("%f %f", &t, &v) == 2) printf("%.9g\\n", candidate_thrust_rc_us(t,v));
    return 0;
}
''')
    executable = out/'thrust_map_test'
    subprocess.run(['cc','-O2','-std=c99','-Wall','-Wextra','-Werror',str(source),'-lm','-o',str(executable)],check=True)
    gen = torch.Generator().manual_seed(20261113)
    force = torch.cat([torch.linspace(-.1, 3.2, 1025), torch.rand(3071,generator=gen)*3.5])
    voltage = 3.0+torch.rand(len(force),generator=gen)*.6
    expected = 1000+1000*inverse(force,voltage,m)
    inputs = ''.join(f'{t:.9g} {v:.9g}\n' for t,v in zip(force.tolist(),voltage.tolist()))
    result = subprocess.run([str(executable.resolve())],input=inputs,text=True,capture_output=True,check=True)
    actual = np.fromstring(result.stdout,sep='\n')
    error = float(np.max(np.abs(actual-expected.numpy())))
    assert len(actual)==len(force) and error < .002, error
    log = f'PASS {len(force)} C/Python adapter points, max_abs_error_us={error:.9g}\n'
    (out/'thrust-validation.log').write_text(log)
    (out/'THRUST-ADAPTER.md').write_text('''This bundle requires the voltage-aware adapter in thrust_map.h.
Policy a0 represents 2*T_newtons/2.8-1. Convert to Newtons, then call
candidate_thrust_rc_us(T, measured_battery_volts). The board currently uses
a different linear conversion; replacing policy.h alone is insufficient.
Action history must retain Newton-normalized commands after saturation,
with T_clipped=min(T, 2.8*(V/3.5)^2), as used by this simulation.
Only RC 1588..1776 us and V 3.04..3.41 lie in the rectangular log support;
even there the force is an IMU proxy from gentle ANGLE flight. Outside it,
piecewise linear tails and the 2.8 N endpoint at 3.5 V are assumptions.
The voltage is constant per simulated episode, not a discharge model.
This adapter has numerical checks; it has not been integrated or flight tested.
''')
    return dict(samples=len(force),max_abs_error_us=error,validation=log.strip())
