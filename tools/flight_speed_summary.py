"""Summarize recorded navigation velocity without fitting a flight controller.

navVel is an estimator output, not independent speed ground truth. This tool
does not modify simulation parameters or infer the hardware maximum speed.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


TAGS = ['time', *[f'navVel[{i}]' for i in range(3)], 'navFlags', 'navEPH',
        'navEPV', 'surfaceRaw', *[f'motor[{i}]' for i in range(4)], 'rcData[3]']


def read(path):
    with path.open() as f:
        names = next(csv.reader(f))
    columns = []
    for tag in TAGS:
        found = [i for i, name in enumerate(names) if name == tag or name.startswith(tag+' (')]
        if len(found) != 1:
            raise ValueError(f'missing/ambiguous field {tag} in {path}')
        columns.append(found[0])
    if names[columns[0]] != 'time (us)':
        raise ValueError('expected decoded time (us)')
    for i in columns[1:4]:
        if names[i] != TAGS[columns.index(i)]:
            raise ValueError('expected raw navVel fields in native cm/s units')
    data = np.genfromtxt(path, delimiter=',', skip_header=1, usecols=columns, comments='#')
    if data.ndim != 2 or len(data) < 2 or not np.isfinite(data).all():
        raise ValueError('expected finite multi-row decoded CSV')
    time = (data[:, 0]-data[0, 0])/1e6
    if (np.diff(time) <= 0).any():
        raise ValueError('timestamps must increase strictly')
    return data, time


def speed_stats(velocity, weights):
    if len(velocity) == 0 or weights.sum() <= 0:
        return None
    xy = np.linalg.norm(velocity[:, :2], axis=1)
    xyz = np.linalg.norm(velocity, axis=1)

    def stats(x):
        order = np.argsort(x)
        cumulative = np.cumsum(weights[order])/weights.sum()
        q = x[order][np.minimum(np.searchsorted(cumulative, [.5, .95, .99]), len(x)-1)]
        return dict(min=float(x.min()), p50=float(q[0]), p95=float(q[1]),
                    p99=float(q[2]), max=float(x.max()))

    edges = [0., .5, 1., 2., 3., 4., 5., float('inf')]
    bins = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        seconds = weights[(xy >= lo) & (xy < hi)].sum()
        bins.append(dict(lower_mps=lo, upper_mps=hi if np.isfinite(hi) else None,
                         seconds=float(seconds), fraction=float(seconds/weights.sum())))
    return dict(horizontal_mps=stats(xy), total3d_mps=stats(xyz),
                horizontal_speed_bins=bins, duration_s=float(weights.sum()),
                nav_velocity_sample_rows=len(velocity))


def summarize(path, start, end):
    data, time = read(path)
    if not 0 <= start < end <= time[-1]:
        raise ValueError('invalid relative analysis window')
    # Weights cover only the part of each held interval inside the window.
    weights = np.maximum(0., np.minimum(time[1:], end)-np.maximum(time[:-1], start))
    motors = data[:-1, 8:12].mean(axis=1)
    use = (weights > 0) & (motors > 1250) & (data[:-1, 12] > 1100)
    vel = data[:-1, 1:4]/100.  # navigation NEU cm/s -> m/s
    flags = data[:-1, 4].astype(np.int64)
    values, counts = np.unique(flags[use], return_counts=True)
    summary = speed_stats(vel[use], weights[use])
    if summary is None:
        raise ValueError('no motor-active candidate samples in analysis window')
    selected = data[:-1][use]
    summary.update(path=str(path), source_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        window_s=[start, end], selection='window AND mean motor command>1250 AND RC throttle>1100; not independently confirmed airborne',
        log_duration_s=float(time[-1]), csv_rows=len(data),
        navFlags_row_counts={str(k):int(v) for k,v in zip(values, counts)},
        position_trusted_flag_time_fraction=float(weights[use & ((flags & 4) != 0)].sum()/weights[use].sum()),
        navEPH_raw_cm_range=[float(selected[:, 5].min()), float(selected[:, 5].max())],
        navEPV_raw_cm_range=[float(selected[:, 6].min()), float(selected[:, 6].max())],
        surfaceRaw_cm_range=[float(selected[:, 7].min()), float(selected[:, 7].max())],
        unit_note='native navVel cm/s interpretation follows iNAV maintenance-10.x source; flight firmware hash 7e2d65a5 is not reproduced',
        qualification='recorded estimator output, pending independent sensor provenance/quality/freshness validation; not maximum or sustainable aircraft speed')
    return summary


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--logs', type=Path, default=Path('artifacts/blackbox-flight-20261112'))
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--declared-sensor-model', help='User-declared installed sensor; does not certify calibration or data validity')
    args = ap.parse_args()
    flights = [summarize(args.logs/f'flight-{i:02d}.01.csv', 6., end)
               for i,end in ((3,24.376), (4,37.910))]
    result = dict(flights=flights, speed_source_verified=False, simulation_parameters_changed=False,
        user_declared_sensor_model=args.declared_sensor_model,
        sensor_accuracy_verified=False,
        quantiles='time-weighted inverse empirical CDF, clipped held intervals; no IMU integration',
        windows='prior conservative exclusions: first 6s; end 0.5s before first extreme motion',
        cautions=['Motor activity is not altitude or airborne ground truth.',
                  'navFlags bit2 reports estimator position trust, not optical-flow source identity or per-sample quality.',
                  'Manual-flight speed occupancy does not identify maximum, sustainable, or suitable gap-crossing speed.'],
        references=['https://github.com/iNavFlight/inav/blob/maintenance-10.x/src/main/navigation/navigation.c',
                    'https://github.com/iNavFlight/inav/blob/maintenance-10.x/src/main/navigation/navigation_pos_estimator.c',
                    'https://github.com/iNavFlight/inav/blob/maintenance-10.x/src/main/blackbox/blackbox.c'])
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    for f in flights:
        print(json.dumps(dict(path=f['path'], horizontal=f['horizontal_mps'],
            total3d=f['total3d_mps'], duration_s=f['duration_s'],
            bins=f['horizontal_speed_bins']), allow_nan=False))


if __name__ == '__main__':
    main()
