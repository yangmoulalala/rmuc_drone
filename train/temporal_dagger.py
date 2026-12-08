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
from train.evaluation import evaluate
from train.dagger import BANDS, train
from train.temporal_policy import TemporalPolicy, HISTORY_INDICES, HISTORY_DELAYS
from train.approach_teacher import ContinuousImpactTeacher, RayApproachTeacher, renormalize_policy


@torch.no_grad()
def collect(p, pol, n, seed, teacher=False, teacher_heading='gate'):
    xs, ys = [], []
    bands = ((0.8, 3.0), (3.0, 6.0), (6.0, 11.0), (11.0, 15.0)) if teacher_heading == 'continuous_impact' else BANDS
    for i, (lo, hi) in enumerate(bands):
        torch.manual_seed(seed+i*101)
        env = GapEnv(p, 'cuda')
        obs = env.reset(n*(3 if i == 0 else 1), d_min=lo, d_max=hi, informed_p=0.)
        if teacher_heading == 'continuous_impact':
            labeler = ContinuousImpactTeacher(env)
        elif teacher_heading == 'ray':
            labeler = RayApproachTeacher(env)
        else:
            labeler = expert_action
        pol.reset_history()
        pol.history_period_s = p.body.dt_ctrl
        alive = torch.ones(len(obs), dtype=torch.bool, device=obs.device)
        for _ in range(p.task.horizon):
            x = pol.encode(obs)
            label = labeler(env)
            xs.append(x[alive]); ys.append(label[alive])
            a = label if teacher else pol(x)
            obs, _, done, _ = env.step(a)
            alive &= ~done
            if not alive.any(): break
    return torch.cat(xs), torch.cat(ys)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cfg', default='cfg/hardware-current.json')
    ap.add_argument('--init', default='strategies/temporal_dagger/best/policy.pt')
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--seed', type=int, default=41)
    ap.add_argument('--rounds', type=int, default=10)
    ap.add_argument('--iters', type=int, default=2000)
    ap.add_argument('--envs', type=int, default=384)
    ap.add_argument('--resume', action='store_true')
    ap.add_argument('--teacher-heading', choices=('gate', 'ray', 'continuous_impact'), default='gate',
                    help='Privileged label reference; ray avoids hidden gate-normal; continuous_impact cycles strike+retreat')
    ap.add_argument('--objective', choices=('gap', 'impact', 'continuous_impact'), default=None,
                    help='Optional override for task.objective')
    ap.add_argument('--near-weight', type=float, default=4.)
    ap.add_argument('--near-d', type=float, default=1.5)
    ap.add_argument('--lr', type=float, default=.0003)
    ap.add_argument('--max-data', type=int, default=2200000)
    ap.add_argument('--renormalize', action='store_true',
                    help='Refit fixed input scales on new data, preserving the warm-start function')
    args = ap.parse_args()
    torch.set_num_threads(4); torch.manual_seed(args.seed)
    p = load(args.cfg)
    if args.objective is not None:
        p.task.objective = args.objective
    effective = dataclasses.asdict(p)
    recipe = dict(teacher_heading=args.teacher_heading, near_weight=args.near_weight,
                  near_d=args.near_d, lr=args.lr, max_data=args.max_data,
                  renormalize=args.renormalize)
    default_recipe = dict(teacher_heading='gate', near_weight=4., near_d=1.5,
                          lr=.0003, max_data=2200000, renormalize=False)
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
        if ds.get('training_recipe', default_recipe) != recipe:
            raise ValueError('resume training recipe mismatch; preserve the saved label semantics')
        pol = TemporalPolicy(history_indices=ck['history_indices'],
                             history_delays=ck['history_delays']).cuda()
        pol.load_state_dict(ck['state_dict']); X, Y = ds['X'], ds['Y']; begin = ds['round']+1
        best = torch.load(args.out/'best.pt', weights_only=False)['eval_sel']['success']
    else:
        init = torch.load(args.init, weights_only=False, map_location='cuda')
        if init.get('architecture') == 'temporal':
            pol = TemporalPolicy(hidden=init['hidden'], history_indices=init['history_indices'],
                                 history_delays=init['history_delays']).cuda()
            pol.load_state_dict(init['state_dict'])
        else:
            pol = TemporalPolicy().cuda()
            pol.initialize(init['state_dict'])
        paths = ['train/temporal_policy.py', __file__, 'train/approach_teacher.py', 'train/dagger.py', 'sim/env.py',
                 'sim/expert.py', 'sim/params.py', 'sim/quad.py', 'sim/camera.py', 'sim/adaptation.py']
        manifest = dict(args={k:str(v) if isinstance(v, Path) else v for k,v in vars(args).items()},
            effective_cfg=effective, training_recipe=recipe,
            init_sha256=hashlib.sha256(Path(args.init).read_bytes()).hexdigest(),
            source_sha256={s:hashlib.sha256(Path(s).read_bytes()).hexdigest() for s in paths})
        (args.out/'training-manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        p.to_json(args.out/'config.json')
        X, Y = collect(p, pol, args.envs, args.seed*1000, teacher=True, teacher_heading=args.teacher_heading)
        x, y = collect(p, pol, args.envs, args.seed*1000+1, teacher_heading=args.teacher_heading)
        X, Y = torch.cat((X,x)), torch.cat((Y,y))
        if args.renormalize:
            renormalize_policy(pol, X)
    for r in range(begin, begin+args.rounds+1):
        if r > begin:
            x, y = collect(p, pol, args.envs, args.seed*1000+r+1, teacher_heading=args.teacher_heading)
            X, Y = torch.cat((X,x)), torch.cat((Y,y))
        if len(X) > args.max_data:
            idx = torch.randperm(len(X), device='cuda')[:args.max_data]; X,Y = X[idx],Y[idx]
        if args.teacher_heading == 'continuous_impact':
            W = torch.where(X[:, 9] < math.log(args.near_d), args.near_weight, 1.)
        else:
            W = torch.where((X[:,9] < math.log(args.near_d)) & (X[:,8] > .5), args.near_weight, 1.)
        print(f'round {r} samples={len(X)}', flush=True)
        train(pol, X, Y, args.iters, args.lr, 4096, 'cuda', W=W)
        pol.eval()
        m = evaluate(p, pol.act, 'cuda', n=512, seed=1234)
        print(json.dumps(dict(round=r, **m)), flush=True)
        ck = dict(state_dict=pol.state_dict(), hidden=192, architecture='temporal',
                  history_indices=pol.history_indices, history_delays=pol.history_delays,
                  effective_cfg=effective, cfg=args.cfg, seed=args.seed, round=r, eval_sel=m,
                  training_recipe=recipe)
        torch.save(ck, args.out/'last.pt'); torch.save(ck, args.out/f'round-{r:03d}.pt')
        if m['success'] > best:
            best=m['success']; torch.save(ck, args.out/'best.pt')
        with (args.out/'metrics.jsonl').open('a') as f:
            f.write(json.dumps(dict(round=r, seconds=time.monotonic()-start, **m))+'\n')
        tmp = args.out/'dataset.tmp'
        torch.save(dict(X=X,Y=Y,round=r,effective_cfg=effective,training_recipe=recipe),tmp)
        tmp.replace(args.out/'dataset.pt')

if __name__ == '__main__': main()
