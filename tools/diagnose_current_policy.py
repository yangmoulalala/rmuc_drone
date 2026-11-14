"""Validation-only diagnosis of the active temporal policy; never selects on test seeds."""
import argparse
import copy
import json
from pathlib import Path

import torch

from sim.env import GapEnv
from sim.expert import expert_action
from sim.params import load
from sim.quad import quat_to_R
from train.bptt import evaluate
from train.temporal_policy import TemporalPolicy


@torch.no_grad()
def failures(p, pol, n, seed):
    torch.manual_seed(seed)
    env = GapEnv(p, 'cuda')
    obs = env.reset(n, gen=torch.Generator(device='cuda').manual_seed(seed), informed_p=0.)
    rows = []
    last_seen = env.d_prev.clone()
    initial_seen = obs[:, 8].clone()
    ever_seen = initial_seen > .5
    initial_distance = env.d_prev.clone()
    for _ in range(p.task.horizon):
        ever_seen |= (obs[:, 8] > .5) & ~env.done
        last_seen = torch.where((obs[:, 8] > .5) & ~env.done, env.d_prev, last_seen)
        prev, prev_d = env.s.p.clone(), env.d_prev.clone()
        obs, _, _, info = env.step(pol.act(env, obs))
        mask = info['hit'] | info['success']
        if mask.any():
            alpha = (prev_d / (prev_d - env.d_prev).clamp_min(1e-6)).clamp(0, 1)
            cross = prev + alpha[:, None] * (env.s.p-prev)
            R = quat_to_R(env.s.q)
            errors, margins, extents = [], [], []
            for axis, size in ((1, p.gate.width), (2, p.gate.height)):
                direction = env.R_G[:, :, axis]
                c = (R.transpose(-1, -2) @ direction.unsqueeze(-1)).squeeze(-1)
                ext = p.body.collision_box_side/2*c[:, :2].abs().sum(-1) + p.body.thickness/2*c[:, 2].abs()
                error = ((cross-env.p_G)*direction).sum(-1)
                errors.append(error); margins.append(size/2-error.abs()-ext); extents.append(ext)
            rows.append(torch.stack((*errors, *margins, *extents, last_seen,
                                     initial_seen, initial_distance), -1)[mask].cpu())
        if env.done.all():
            break
    x = torch.cat(rows)
    groups = {}
    for name, mask in (('initial_visible', initial_seen > .5),
                       ('initial_invisible', initial_seen < .5), ('never_seen', ~ever_seen)):
        groups[name] = dict(n=int(mask.sum()), success=int(env.stat['success'][mask].sum()))
    return dict(n=n, crossed=len(x), success=int(env.stat['success'].sum()), groups=groups,
                horizontal_fail=int((x[:, 2] < 0).sum()), vertical_fail=int((x[:, 3] < 0).sum()),
                impossible_horizontal_even_if_centered=int((x[:, 4] > p.gate.width/2).sum()),
                horizontal_error_mm_mean=float(x[:, 0].mean()*1000),
                vertical_error_mm_mean=float(x[:, 1].mean()*1000),
                horizontal_error_mm_std=float(x[:, 0].std()*1000),
                vertical_error_mm_std=float(x[:, 1].std()*1000),
                last_seen_distance_quantiles=x[:, 6].quantile(torch.tensor([.1, .5, .9])).tolist(),
                initial_visible=float(initial_seen.mean()))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cfg', default='cfg/hardware-current.json')
    ap.add_argument('--checkpoint', default='runs/hw110_14deg_lamp56_20261115_s55/best.pt')
    ap.add_argument('--n', type=int, default=1024)
    ap.add_argument('--failures-only', action='store_true')
    ap.add_argument('--out', type=Path, default=Path('artifacts/policy-improvement-20261115/diagnosis.json'))
    args = ap.parse_args()
    torch.set_num_threads(4)
    p = load(args.cfg)
    ck = torch.load(args.checkpoint, weights_only=False, map_location='cuda')
    pol = TemporalPolicy(hidden=ck['hidden'], history_indices=ck['history_indices'],
                         history_delays=ck['history_delays']).cuda()
    pol.load_state_dict(ck['state_dict']); pol.eval()
    result = dict(cfg=args.cfg, checkpoint=args.checkpoint, seed=1234, n=args.n,
                  failures=failures(p, pol, args.n, 1234), ablations=[])
    print(json.dumps(result['failures']), flush=True)
    for name in (() if args.failures_only else ('native', 'no-noise', 'no-dr', 'expert', 'expert-no-k')):
        q = copy.deepcopy(p)
        if name == 'no-dr':
            q.task.dr = False
        def act(env, obs):
            if name == 'no-noise':
                env.perc.noise = False
            if name == 'expert-no-k':
                env.k_hat.fill_(1.)
            return expert_action(env) if name.startswith('expert') else pol.act(env, obs)
        with torch.no_grad():
            m = evaluate(q, act, 'cuda', n=args.n, seed=1234)
        row = dict(name=name, **m)
        result['ablations'].append(row)
        print(json.dumps(row), flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2)+'\n')


if __name__ == '__main__':
    main()
