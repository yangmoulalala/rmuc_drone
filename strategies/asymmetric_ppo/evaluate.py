"""Freeze a validation-selected PPO checkpoint, then evaluate held-out episodes."""
import argparse
import dataclasses
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import torch
from sim.params import load


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run', type=Path, help='New run: evaluate its validation-selected best.pt')
    ap.add_argument('--out', type=Path, default=Path('work/asymmetric-ppo-evaluation'))
    ap.add_argument('--n', type=int, default=2048)
    ap.add_argument('--seeds', type=int, nargs='+', default=[98765, 98766, 98767])
    args = ap.parse_args()
    if args.n < 2:
        ap.error('--n must be at least 2')
    cfg = 'cfg/hardware-current.json'
    baseline = Path('strategies/visual_inertial/best/policy.pt')
    checkpoint = args.run/'best.pt' if args.run else Path('strategies/asymmetric_ppo/best/policy.pt')
    digest = hashlib.sha256(checkpoint.read_bytes()).hexdigest()
    if not args.run:
        selected = json.loads(Path('strategies/asymmetric_ppo/best/selection.json').read_text())
        if digest != selected['sha256']:
            raise ValueError('saved validation selection checkpoint changed')
    ck = torch.load(checkpoint, map_location='cpu', weights_only=False)
    if ck['effective_cfg'] != dataclasses.asdict(load(cfg)):
        raise ValueError('checkpoint configuration mismatch')
    args.out.mkdir(parents=True, exist_ok=True)
    freeze = dict(checkpoint=str(checkpoint), sha256=digest, seed=ck['seed'],
                  iteration=ck['round'], eval_sel=ck['eval_sel'], selection_seed=1234,
                  selection_n=512, criterion='best.pt selected only on SEL1234/n512',
                  test_seeds=args.seeds, test_n=args.n, cfg=cfg, horizon=840, informed_p=0.)
    # Freeze identity before consulting test outcomes, refusing to overwrite a prior freeze.
    with (args.out/'frozen-selection.json').open('x') as f:
        f.write(json.dumps(freeze, indent=2)+'\n')
    subprocess.run([sys.executable, '-m', 'tools.eval_hardware', '--cfg', cfg,
                    '--checkpoints', str(baseline), str(checkpoint), '--bands', 'none',
                    '--n', str(args.n), '--seeds', *map(str, args.seeds),
                    '--out', str(args.out/'held-out')], check=True)
    if hashlib.sha256(checkpoint.read_bytes()).hexdigest() != digest:
        raise ValueError('checkpoint changed during evaluation')


if __name__ == '__main__':
    main()
