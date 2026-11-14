"""Historical 12-degree camera-mode comparison; no training or deployment.

Current hardware: tools.eval_hardware --cfg cfg/hardware-current.json."""
import argparse
import copy
import dataclasses
import hashlib
import json
from pathlib import Path
import statistics
import time

import torch

from sim.params import load
from train.bptt import evaluate, run_episodes, BANDS
from train.policy import Policy
from train.temporal_policy import TemporalPolicy


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def wilson(rate, n):
    z = 1.959963984540054
    den = 1+z*z/n
    center = (rate+z*z/(2*n))/den
    half = z*(rate*(1-rate)/n+z*z/(4*n*n))**.5/den
    return [center-half, center+half]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--n', type=int, default=2048)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    torch.set_num_threads(4)
    torch.backends.cuda.matmul.allow_tf32 = True
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    seeds = (98765, 98766, 98767)
    paths = dict(deployed='runs/rec192_s1_r7.pt',
                 mlp25='runs/hw109_logthrust_20261113_s25/best.pt',
                 temporal43='runs/hw109_temporal_20261113_s43/best.pt',
                 temporal44='runs/hw109_temporal_20261113_s44/best.pt')
    current = load('cfg/hardware-109g-raw640-70fps.json')
    old = load('cfg/hardware-109g-raw320-sensitivity.json')
    resolution_only = copy.deepcopy(old)
    resolution_only.cam.width = resolution_only.cam.proc_width = 640
    resolution_only.cam.height = 480
    linear = copy.deepcopy(current)
    linear.thrust.compensate = False
    configs = dict(raw320_30hz=old, raw640_30hz=resolution_only,
                   raw640_70hz=current, raw640_70hz_linear_rc=linear,
                   historical_legacy=load('cfg/hardware-109g-log-thrust.json'))
    sources = ['sim/env.py', 'sim/params.py', 'sim/quad.py', 'sim/camera.py',
               'sim/thrust.py', 'train/bptt.py', 'train/policy.py',
               'train/temporal_policy.py', 'tools/eval_camera_cadence.py']
    report = dict(protocol=dict(n=args.n, test_seeds=seeds, informed_p=0.,
                  full_horizon=True, duration_s=12., objective='gap',
                  no_training=True, no_test_selection=True,
                  selected_before_test='temporal44 (prior SEL1234 selection)',
                  band_n=args.n//2, band_seed=98772),
                  runtime=dict(torch=torch.__version__, device=device,
                      gpu=torch.cuda.get_device_name() if device == 'cuda' else None,
                      tf32=torch.backends.cuda.matmul.allow_tf32),
                  checkpoints={k: dict(path=v, sha256=sha(v)) for k, v in paths.items()},
                  source_sha256={s: sha(s) for s in sources},
                  configs={k: dataclasses.asdict(v) for k, v in configs.items()},
                  results=[], bands=[], aggregates=[])
    def save():
        (args.out/'results.json').write_text(json.dumps(report, indent=2)+'\n')
    save()
    for name, path in paths.items():
        ck = torch.load(path, weights_only=False, map_location=device)
        if ck.get('architecture') == 'temporal':
            pol = TemporalPolicy(hidden=ck['hidden'], history_indices=ck['history_indices'],
                                 history_delays=ck['history_delays']).to(device)
            fn = pol.act
        else:
            pol = Policy(hidden=ck.get('hidden', 96)).to(device)
            fn = lambda env, obs: pol(obs)
        pol.load_state_dict(ck['state_dict'])
        pol.eval()
        scenarios = [('raw640_70hz', s) for s in seeds] if name != 'deployed' else []
        if name in ('mlp25', 'temporal44'):
            scenarios += [(c, seeds[0]) for c in ('raw320_30hz', 'raw640_30hz', 'raw640_70hz_linear_rc')]
        if name == 'mlp25':
            scenarios += [('historical_legacy', seeds[0])]
        if name == 'deployed':
            scenarios += [('raw640_70hz_linear_rc', s) for s in seeds]
        for scenario, seed in scenarios:
            p = configs[scenario]
            start = time.monotonic()
            metrics = evaluate(p, fn, device, n=args.n, seed=seed, horizon=p.task.horizon)
            counts = {k+'_count': round(metrics[k]*args.n) for k in ('success', 'collision', 'miss', 'timeout')}
            exclusive = args.n-counts['success_count']-counts['collision_count']-counts['miss_count']
            row = dict(model=name, scenario=scenario, seed=seed, horizon=p.task.horizon,
                       seconds=time.monotonic()-start, **metrics, **counts,
                       timeout_only_count=exclusive, wilson_95=wilson(metrics['success'], args.n))
            report['results'].append(row)
            save()
            print(json.dumps(row), flush=True)
        if name == 'temporal44':
            p = current
            for dmin, dmax in BANDS:
                row = run_episodes(p, fn, device, args.n//2, 98772, dmin, dmax, p.task.horizon)
                report['bands'].append(dict(model=name, scenario='raw640_70hz',
                    distance_m=[dmin, dmax], n=args.n//2, seed=98772, **row))
                save()
                print(json.dumps(report['bands'][-1]), flush=True)
    for name in paths:
        scenario = 'raw640_70hz_linear_rc' if name == 'deployed' else 'raw640_70hz'
        rows = [r for r in report['results'] if r['model'] == name and r['scenario'] == scenario]
        rates = [r['success'] for r in rows]
        report['aggregates'].append(dict(model=name, scenario=scenario,
            success_count=sum(r['success_count'] for r in rows), episodes=len(rows)*args.n,
            success_mean=statistics.mean(rates), test_seed_sample_std=statistics.stdev(rates),
            pooled_wilson_95=wilson(statistics.mean(rates), len(rows)*args.n)))
    save()
    print(json.dumps(report['aggregates'], indent=2), flush=True)


if __name__ == '__main__':
    main()
