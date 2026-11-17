"""Compare unchanged checkpoints across explicit hardware configurations.

Uses the canonical held-out seed, fresh starts, full configured horizon and
identical random draws per configuration. No training or board communication.
Example (from repository root):
    .venv/bin/python -m tools.eval_hardware --cfg cfg/hardware-current.json \
        --out work/hardware-eval
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import statistics
import time

import torch

from sim.params import load, _to_dict
from train.evaluation import TEST_SEED, evaluate
from train.policy import Policy


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cfg', nargs='+', required=True)
    ap.add_argument('--checkpoints', nargs='+', default=[
        'strategies/temporal_dagger/best/policy.pt', 'strategies/visual_inertial/best/policy.pt', 'strategies/asymmetric_ppo/best/policy.pt'])
    ap.add_argument('--n', type=int, default=2048)
    ap.add_argument('--seed', type=int, default=TEST_SEED)
    ap.add_argument('--seeds', nargs='+', type=int,
                    help='Explicit test seeds; overrides --seed. Never used for checkpoint selection.')
    ap.add_argument('--observation-mode', choices=('native', 'fixed-k', 'blob', 'fixed-k-blob'),
                    default='native', help='Feature-availability ablation; not a calibrated detector model')
    ap.add_argument('--bands', choices=('first', 'all', 'none'), default='first',
                    help='Evaluate distance bands for first/all/no checkpoints')
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    if args.n < 2:
        ap.error('--n must be at least 2')
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    torch.set_num_threads(4)
    torch.backends.cuda.matmul.allow_tf32 = True
    seeds = args.seeds or [args.seed]
    args.out.mkdir(parents=True, exist_ok=True)
    report = dict(protocol=dict(
        test_seed=args.seed, test_seeds=seeds, band_seed=args.seed + 7, n=args.n,
        band_n=args.n // 2, informed_p=0.0, horizon='full per config',
        bands=args.bands, internal_thrust_estimator=True,
        observation_mode=args.observation_mode, unchanged_checkpoints=True),
        runtime=dict(torch=torch.__version__, device=device,
                     gpu=torch.cuda.get_device_name() if device == 'cuda' else None,
                     tf32=torch.backends.cuda.matmul.allow_tf32),
        source_sha256={str(p): sha256(p) for p in (
            Path('sim/params.py'), Path('sim/env.py'), Path('sim/quad.py'),
            Path('sim/camera.py'), Path('sim/thrust.py'), Path('train/evaluation.py'), Path(__file__))},
        configs=[], checkpoints=[], results=[], aggregates=[])
    params = []
    for cfg in args.cfg:
        p = load(cfg)
        params.append(p)
        report['configs'].append(dict(path=cfg, sha256=sha256(cfg), effective=_to_dict(p),
            input_features=dict(
                k_hat=p.task.thrust_feature and args.observation_mode not in ('fixed-k', 'fixed-k-blob'),
                quad=p.cam.quad_features and args.observation_mode not in ('blob', 'fixed-k-blob'))))
    for path in args.checkpoints:
        ck = torch.load(path, map_location=device, weights_only=False)
        temporal = ck.get('architecture') == 'temporal'
        if temporal:
            from train.temporal_policy import TemporalPolicy
            pol = TemporalPolicy(hidden=ck['hidden'], history_indices=ck['history_indices'],
                                 history_delays=ck['history_delays']).to(device)
        else:
            pol = Policy(hidden=ck.get('hidden', 96)).to(device)
        pol.load_state_dict(ck['state_dict'])
        pol.eval()
        report['checkpoints'].append(dict(path=path, sha256=sha256(path), round=ck.get('round')))
        def act_fn(env, obs):
            if args.observation_mode != 'native':
                obs = obs.clone()
                if args.observation_mode in ('blob', 'fixed-k-blob'):
                    obs[:, 11:15] = 0
                if args.observation_mode in ('fixed-k', 'fixed-k-blob'):
                    obs[:, 41] = 0
            return pol.act(env, obs) if temporal else pol(obs)
        for cfg, p in zip(args.cfg, params):
            for seed in seeds:
                start = time.monotonic()
                bands = args.bands == 'all' or (args.bands == 'first' and path == args.checkpoints[0])
                metrics = evaluate(p, act_fn, device, n=args.n,
                                   seed=seed, horizon=p.task.horizon, bands=bands)
                # Preserve raw flags and also report exclusive timeout counts.
                metrics['timeout_only'] = max(0.0, 1.0 - metrics['success'] - metrics['collision'] - metrics.get('miss',0.0))
                metrics['terminal_flag_overlap'] = max(0.0, metrics['timeout'] - metrics['timeout_only'])
                row = dict(cfg=cfg, checkpoint=path, seed=seed, horizon=p.task.horizon,
                           seconds=time.monotonic() - start, **metrics)
                report['results'].append(row)
                (args.out / 'results.json').write_text(json.dumps(report, indent=2) + '\n')
                print(json.dumps(row), flush=True)
    for cfg in args.cfg:
        for path in args.checkpoints:
            rows = [r for r in report['results'] if r['cfg'] == cfg and r['checkpoint'] == path]
            values = [r['success'] for r in rows]
            report['aggregates'].append(dict(cfg=cfg, checkpoint=path, test_seeds=seeds,
                episodes=len(rows)*args.n, success_count=sum(round(v*args.n) for v in values),
                success_mean=statistics.mean(values),
                test_seed_sample_std=statistics.stdev(values) if len(values) > 1 else None))
    (args.out / 'results.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report['aggregates'], indent=2), flush=True)


if __name__ == '__main__':
    main()
