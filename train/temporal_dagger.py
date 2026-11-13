"""DAgger with causal observation histories and held-out model selection."""
import argparse
import dataclasses
import hashlib
import json
import math
from pathlib import Path
import time
import torch
from sim.env import GapEnv
from sim.expert import expert_action
from sim.params import load
from train.bptt import evaluate
from train.dagger import BANDS, train
from train.temporal_policy import TemporalPolicy, HISTORY_INDICES, HISTORY_DELAYS


@torch.no_grad()
def collect(p, pol, n, seed, teacher=False):
    xs, ys = [], []
    for i, (lo, hi) in enumerate(BANDS):
        torch.manual_seed(seed+i*101)
        env = GapEnv(p, 'cuda')
        obs = env.reset(n*(3 if i == 0 else 1), d_min=lo, d_max=hi, informed_p=0.)
        pol.reset_history()
        alive = torch.ones(len(obs), dtype=torch.bool, device=obs.device)
        for _ in range(p.task.horizon):
            x = pol.encode(obs)
            label = expert_action(env)
            xs.append(x[alive]); ys.append(label[alive])
            a = label if teacher else pol(x)
            obs, _, done, _ = env.step(a)
            alive &= ~done
            if not alive.any(): break
    return torch.cat(xs), torch.cat(ys)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cfg', default='cfg/hardware-109g-log-thrust.json')
    ap.add_argument('--init', default='runs/hw109_logthrust_20261113_s25/best.pt')
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--seed', type=int, default=41)
    ap.add_argument('--rounds', type=int, default=10)
    ap.add_argument('--iters', type=int, default=2000)
    ap.add_argument('--envs', type=int, default=384)
    ap.add_argument('--resume', action='store_true')
    args = ap.parse_args()
    torch.set_num_threads(4); torch.manual_seed(args.seed)
    p = load(args.cfg); effective = dataclasses.asdict(p)
    if args.out.exists() and not args.resume: ap.error('use new output or --resume')
    args.out.mkdir(parents=True, exist_ok=True)
    start = time.monotonic(); begin = 0; best = -1.
    if args.resume:
        ds = torch.load(args.out/'dataset.pt', weights_only=False, map_location='cuda')
        ck = torch.load(args.out/'last.pt', weights_only=False, map_location='cuda')
        saved = dataclasses.asdict(type(p)())
        for section, values in ds['effective_cfg'].items(): saved[section].update(values)
        if saved != effective: raise ValueError('resume config mismatch')
        if ck['seed'] != args.seed: raise ValueError('resume seed mismatch')
        pol = TemporalPolicy(history_indices=ck['history_indices'],
                             history_delays=ck['history_delays']).cuda()
        pol.load_state_dict(ck['state_dict']); X, Y = ds['X'], ds['Y']; begin = ds['round']+1
        best = torch.load(args.out/'best.pt', weights_only=False)['eval_sel']['success']
    else:
        pol = TemporalPolicy().cuda()
        init = torch.load(args.init, weights_only=False, map_location='cuda')
        pol.initialize(init['state_dict'])
        paths = ['train/temporal_policy.py', __file__, 'train/dagger.py', 'sim/env.py',
                 'sim/expert.py', 'sim/params.py', 'sim/quad.py', 'sim/camera.py', 'sim/adaptation.py']
        manifest = dict(args={k:str(v) if isinstance(v, Path) else v for k,v in vars(args).items()},
            effective_cfg=effective, init_sha256=hashlib.sha256(Path(args.init).read_bytes()).hexdigest(),
            source_sha256={s:hashlib.sha256(Path(s).read_bytes()).hexdigest() for s in paths})
        (args.out/'training-manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        p.to_json(args.out/'config.json')
        X, Y = collect(p, pol, args.envs, args.seed*1000, teacher=True)
        x, y = collect(p, pol, args.envs, args.seed*1000+1)
        X, Y = torch.cat((X,x)), torch.cat((Y,y))
    for r in range(begin, begin+args.rounds+1):
        if r > begin:
            x, y = collect(p, pol, args.envs, args.seed*1000+r+1)
            X, Y = torch.cat((X,x)), torch.cat((Y,y))
        if len(X) > 2200000:
            idx = torch.randperm(len(X), device='cuda')[:2200000]; X,Y = X[idx],Y[idx]
        W = torch.where((X[:,9] < math.log(1.5)) & (X[:,8] > .5), 4., 1.)
        print(f'round {r} samples={len(X)}', flush=True)
        train(pol, X, Y, args.iters, 0.0003, 4096, 'cuda', W=W)
        pol.eval()
        m = evaluate(p, pol.act, 'cuda', n=512, seed=1234)
        print(json.dumps(dict(round=r, **m)), flush=True)
        ck = dict(state_dict=pol.state_dict(), hidden=192, architecture='temporal',
                  history_indices=pol.history_indices, history_delays=pol.history_delays,
                  effective_cfg=effective, cfg=args.cfg, seed=args.seed, round=r, eval_sel=m)
        torch.save(ck, args.out/'last.pt'); torch.save(ck, args.out/f'round-{r:03d}.pt')
        if m['success'] > best:
            best=m['success']; torch.save(ck, args.out/'best.pt')
        with (args.out/'metrics.jsonl').open('a') as f:
            f.write(json.dumps(dict(round=r, seconds=time.monotonic()-start, **m))+'\n')
        tmp = args.out/'dataset.tmp'
        torch.save(dict(X=X,Y=Y,round=r,effective_cfg=effective),tmp)
        tmp.replace(args.out/'dataset.pt')

if __name__ == '__main__': main()
