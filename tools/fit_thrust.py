"""Fit a local RC-throttle / voltage / IMU-force proxy from decoded flights.

The first flight supplies calibration coefficients; the second is a held-out
flight check. A combined fit is only a plant approximation, not an independent
force measurement. Run from the project root. Requires numpy, no scipy.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


def samples(path, end, mass):
    with path.open() as f:
        names = next(csv.reader(f))
    tags = ['time', 'accSmooth[2]', 'attitude[0]', 'attitude[1]',
            *[f'gyroADC[{j}]' for j in range(3)], 'rcData[3]', 'vbat',
            *[f'motor[{j}]' for j in range(4)]]
    cols = [next(i for i, name in enumerate(names)
                 if name == tag or name.startswith(tag + ' (')) for tag in tags]
    a = np.genfromtxt(path, delimiter=',', skip_header=1, usecols=cols,
                      comments='#', invalid_raise=False)
    if not np.isfinite(a).all():
        raise ValueError(f'nonfinite input in {path}')
    t = a[:, 0] / 1e6
    t = t - t[0]
    az, att, gyro = a[:, 1], a[:, 2:4] / 10, a[:, 4:7]
    rc, voltage, motors = a[:, 7], a[:, 8], a[:, 9:13]
    dt = np.median(np.diff(t))
    window = max(3, int(.12 / dt))
    window += 1 - window % 2
    collective = motors.mean(-1)
    slew = np.gradient(np.convolve(collective, np.ones(window) / window, mode='same'), t)
    use = ((t > 6) & (t < end) & (collective > 1250) & (rc > 1100)
           & (np.abs(att).max(-1) < 20) & (np.linalg.norm(gyro, axis=1) < 80)
           & (az > 5) & (az < 16) & (np.abs(slew) < 250)
           & (voltage > 2.7) & (voltage < 4.3))
    idx = np.flatnonzero(use)[::max(1, int(.025 / dt))]
    u, v, y = (rc[idx] - 1000) / 1000, voltage[idx], mass * az[idx]
    return np.stack([u, u * u], -1) * (v[:, None] / 3.5) ** 2, y, u, v


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--logs', type=Path, default=Path('artifacts/blackbox-flight-20261112'))
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    paths = [args.logs / f'flight-{i:02d}.01.csv' for i in (3, 4)]
    data = [samples(p, end, .109) for p, end in zip(paths, (24.376, 37.910))]
    c = np.linalg.lstsq(data[0][0], data[0][1], rcond=None)[0]
    combined = np.linalg.lstsq(np.concatenate([d[0] for d in data]),
                               np.concatenate([d[1] for d in data]), rcond=None)[0]
    if not (c > 0).all() or not (combined > 0).all():
        raise ValueError('fit is not a monotone positive local quadratic')
    lo, hi = float(data[0][2].min()), float(data[0][2].max())
    vlo, vhi = float(data[0][3].min()), float(data[0][3].max())
    validation = []
    for index, (x, y, u, v) in zip((3, 4), data):
        inside = (u >= lo) & (u <= hi) & (v >= vlo) & (v <= vhi)
        err = x @ c - y
        validation.append(dict(log=index, n=len(y), rmse_N=float(np.mean(err ** 2) ** .5),
            rmse_relative_to_proxy_mean=float(np.mean(err ** 2) ** .5 / np.mean(y)),
            within_support_n=int(inside.sum()),
            within_support_rmse_N=float(np.mean(err[inside] ** 2) ** .5),
            u_range=[float(u.min()), float(u.max())], voltage_range=[float(v.min()), float(v.max())]))
    result = dict(formula='T_proxy_N=(V/3.5)^2*(c1*u+c2*u^2); u=(rcData[3]-1000)/1000',
        mass_kg=.109, calibration_log=3, validation_log=4,
        calibration_coefficients_N=c.tolist(), combined_plant_coefficients_N=combined.tolist(),
        local_u_range=[lo, hi], local_voltage_range_V=[vlo, vhi], validation=validation,
        source_sha256={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
        interpretation='Near-level gentle ANGLE-flight IMU force proxy; not a load-cell measurement. '
            'RC throttle is fitted directly, not identified with motor commands. '
            'No maximum-thrust claim or motor-lag identification; transfer to rate-mode is an approximation. '
            'Combined plant fit uses both flights and has no independent validation.',
        assumed_tails='Linear from (0,0) to the local low boundary; linear from the local high boundary '
            'to the prior assumed 2.8N at full command and 3.5V. Tails are unmeasured.')
    (args.out / 'rc-thrust-fit.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
