"""DAgger: fix the compounding-error failure of pure behaviour cloning.

Pure cloning of the baseline gets ~0.026 MAE on the actions yet spins out in
closed loop, because small errors put the aircraft into states the baseline
never visited.  DAgger fixes exactly this: roll out the *student*, ask the
baseline what it would have done in those states, and retrain on the union.

    python train/dagger.py --rounds 4 --iters 1500
"""
from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch
import torch.nn.functional as F

from sim.env import GapEnv
from sim.expert import expert_action
from sim.params import Params, load


def baseline(env, obs, k):
    return expert_action(env)
from train.policy import Policy, hover_action

BANDS = ((1.5, 3.0), (3.0, 6.0), (6.0, 11.0), (11.0, 15.0))


@torch.no_grad()
def baseline_dataset(params, device, n_envs, steps, seed=0):
    """(obs, action) pairs from the geometric teacher, over all bands."""
    Xs, Ys = [], []
    for dmin, dmax in BANDS:
        torch.manual_seed(seed)
        env = GapEnv(params, device)
        env._d_max, env._d_min = dmax, dmin
        obs = env.reset(n_envs, horizon=steps)
        alive = torch.ones(n_envs, dtype=torch.bool, device=device)
        for k in range(steps):
            a = baseline(env, obs, k)
            # Finished episodes continue integrating inside the vectorised env.
            # Those post-terminal states are not part of a flight to imitate.
            Xs.append(obs[alive])
            Ys.append(a[alive])
            obs, _, done, _ = env.step(a)
            alive &= ~done
            if not alive.any():
                break
    return torch.cat(Xs), torch.cat(Ys)


@torch.no_grad()
def dagger_round(params, pol, device, n_envs, steps, seed=0, band_mult=(1, 1, 1, 1)):
    """Roll out the student, label the states it actually visits.

    band_mult: episodes per band = n_envs * mult.  The 1.5-3 m band has the
    shortest episodes (fewest samples) and the lowest success, so it can be
    oversampled without touching the other bands."""
    Xs, Ys = [], []
    for (dmin, dmax), mult in zip(BANDS, band_mult):
        n_b = max(1, int(round(n_envs * mult)))
        torch.manual_seed(seed)
        env = GapEnv(params, device)
        env._d_max, env._d_min = dmax, dmin
        obs = env.reset(n_b, horizon=steps)
        alive = torch.ones(n_b, dtype=torch.bool, device=device)
        for k in range(steps):
            with torch.no_grad():
                a = pol(obs)
            obs, _, done, _ = env.step(a)
            alive = alive & ~done
            if alive.any():
                lab = baseline(env, obs, k)     # teacher action at the NEW state
                Xs.append(obs[alive])
                Ys.append(lab[alive])
            if not alive.any():
                break
    return torch.cat(Xs), torch.cat(Ys)


def train(pol, X, Y, iters, lr, batch, device, tag="", W=None):
    """MSE imitation.  W (optional, (n,)): per-sample weights, used as
    sampling probabilities (unbiased w.r.t. the weighted loss, cheaper than
    weighting a uniform minibatch)."""
    n = X.shape[0]
    opt = torch.optim.Adam(pol.parameters(), lr=lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, iters, eta_min=lr * 0.03)
    bs = min(batch, n)
    probs = None if W is None else (W / W.sum())
    for it in range(iters):
        if probs is None:
            sel = torch.randint(n, (bs,), device=device)
        else:
            sel = torch.multinomial(probs, bs, replacement=True)
        loss = F.mse_loss(pol(X[sel]), Y[sel])
        opt.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(pol.parameters(), 5.0)
        opt.step()
        sched.step()
        if it % 500 == 0 or it == iters - 1:
            print(f"  {tag} it={it:5d} mse={loss.item():.5f}", flush=True)
    return pol


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rounds", type=int, default=4)
    ap.add_argument("--iters", type=int, default=1500)
    ap.add_argument("--envs", type=int, default=512)
    ap.add_argument("--steps", type=int, default=300)
    ap.add_argument("--hidden", type=int, default=96)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--batch", type=int, default=4096)
    ap.add_argument("--out", type=str, default="runs/dagger")
    ap.add_argument("--cfg", type=str, default=None)
    ap.add_argument("--init", type=str, default=None, help="start from a BC checkpoint")
    ap.add_argument('--init-student-data', action='store_true',
                    help='New task: collect initial student states under the NEW configuration before fitting')
    ap.add_argument("--resume", type=str, default=None,
                    help="run dir of a previous DAgger run: loads its last.pt AND its "
                         "aggregated dataset (dataset.pt), so the student states "
                         "collected there are not thrown away")
    ap.add_argument("--max-data", type=int, default=4_000_000,
                    help="cap on the aggregated dataset (random subsample beyond)")
    ap.add_argument("--seed", type=int, default=0,
                    help="seeds teacher data, student sampling, minibatches and "
                         "(without --init) the network init.  seed=0 reproduces "
                         "the runs made before this flag existed.")
    ap.add_argument("--near-weight", type=float, default=1.0,
                    help="sampling weight for samples close to the gate "
                         "(log_r obs < log(near-d)).  The crossing is decided in "
                         "the last ~1.5 m, but those frames are a small share of "
                         "a 15 m episode; 1.0 = uniform (old behaviour)")
    ap.add_argument("--near-d", type=float, default=1.5)
    ap.add_argument("--band-mult", type=float, nargs=4, default=[1, 1, 1, 1],
                    metavar=("B1_5_3", "B3_6", "B6_11", "B11_15"),
                    help="student episodes per distance band, as a multiple of --envs")
    args = ap.parse_args()
    if args.init and args.resume:
        ap.error('--init starts a new task; --resume continues an existing dataset; choose one')
    if args.init_student_data and (not args.init or args.resume):
        ap.error('--init-student-data requires a new task with --init')

    device = "cuda" if torch.cuda.is_available() else "cpu"
    torch.manual_seed(args.seed)
    S = 1000 * args.seed          # offset for the per-round sampling seeds
    params = load(args.cfg) if args.cfg else Params()
    args.steps = params.task.horizon
    os.makedirs(args.out, exist_ok=True)
    ds_path = os.path.join(args.out, "dataset.pt")
    if not args.resume and os.path.exists(ds_path):
        ap.error('output already contains a dataset; use --resume or a new --out')
    effective_cfg = dataclasses.asdict(params)
    manifest = dict(args=vars(args), effective_cfg=effective_cfg,
                    torch=torch.__version__, device=device,
                    gpu=torch.cuda.get_device_name() if device == 'cuda' else None,
                    init_sha256=None, source_sha256={})
    if args.init:
        with open(args.init, 'rb') as f:
            manifest['init_sha256'] = hashlib.sha256(f.read()).hexdigest()
    for path in (__file__, 'sim/env.py', 'sim/params.py', 'sim/quad.py',
                 'sim/expert.py', 'sim/camera.py', 'sim/thrust.py', 'train/policy.py'):
        with open(path, 'rb') as f:
            manifest['source_sha256'][path] = hashlib.sha256(f.read()).hexdigest()
    if not args.resume:
        with open(os.path.join(args.out, 'training-manifest.json'), 'w') as f:
            json.dump(manifest, f, indent=2)
        params.to_json(os.path.join(args.out, 'config.json'))

    t0 = time.time()
    round0 = 0
    pol = Policy(hidden=args.hidden, hover_a=hover_action(params)).to(device)
    if args.resume:
        # Without this, every restart rebuilt the dataset from teacher data only
        # and round 0 was plain BC on the old weights -- which is known to fail
        # in closed loop (AGENTS.md Sec.7 #15): v3 round 0 fell 31.8% -> 7.6%.
        src = os.path.join(args.resume, "dataset.pt")
        ds = torch.load(src, map_location=device, weights_only=False)
        if ds.get('effective_cfg') is not None:
            # New optional fields may have been added with compatible defaults.
            saved_cfg = dataclasses.asdict(Params())
            for section, values in ds['effective_cfg'].items():
                saved_cfg[section].update(values)
            if saved_cfg != effective_cfg:
                raise ValueError('resume config differs from the configuration that generated labels')
        X, Y, round0 = ds["X"], ds["Y"], ds["round"] + 1
        if ds.get("cfg") != args.cfg:
            print(f"  WARNING: dataset was collected with cfg={ds.get('cfg')}, "
                  f"now cfg={args.cfg}; labels may come from a different sim", flush=True)
        ck = torch.load(os.path.join(args.resume, "last.pt"), map_location=device,
                        weights_only=False)
        pol.load_state_dict(ck["state_dict"])
        print(f"  resumed {src}: dataset {tuple(X.shape)}, next round {round0}", flush=True)
    else:
        print("collecting teacher data ...", flush=True)
        X, Y = baseline_dataset(params, device, args.envs, args.steps, seed=S)
        print(f"  teacher samples {tuple(X.shape)} in {time.time()-t0:.1f}s", flush=True)
        if args.init:
            pol.load_state_dict(torch.load(args.init, map_location=device,
                                           weights_only=False)["state_dict"])
            if args.init_student_data:
                xs, ys = dagger_round(params, pol, device, args.envs, args.steps,
                                      seed=S+100, band_mult=args.band_mult)
                X, Y = torch.cat([X, xs]), torch.cat([Y, ys])
                print(f'  new-task initial student states {tuple(xs.shape)}', flush=True)
        else:
            with torch.no_grad():     # fixed for the whole run; same rule as bptt.py
                pol.obs_mean.copy_(X.mean(0))
                pol.obs_std.copy_(X.std(0).clamp_min(0.05))
            print("  obs stats fixed from teacher data", flush=True)

    def save_dataset(r):
        # written to a temp file first so an interrupted save cannot leave a
        # truncated dataset.pt behind
        tmp = ds_path + ".tmp"
        torch.save({"X": X, "Y": Y, "round": r, "cfg": args.cfg, "seed": args.seed,
                    "effective_cfg": effective_cfg}, tmp)
        os.replace(tmp, ds_path)

    best = -1.0
    if args.resume:
        prev_best = os.path.join(args.resume, "best.pt")
        if os.path.exists(prev_best) and os.path.abspath(args.resume) == os.path.abspath(args.out):
            best = torch.load(prev_best, map_location="cpu",
                              weights_only=False).get("eval_sel", {}).get("success", -1.0)
    for r in range(round0, round0 + args.rounds + 1):
        print(f"== round {r}/{round0 + args.rounds}  dataset {tuple(X.shape)}", flush=True)
        W = None
        if args.near_weight != 1.0:
            # obs[:, 9] = log(range proxy), obs[:, 8] = valid detection
            import math
            near = (X[:, 9] < math.log(args.near_d)) & (X[:, 8] > 0.5)
            W = torch.where(near, torch.full_like(X[:, 9], args.near_weight),
                            torch.ones_like(X[:, 9]))
            print(f"   near-gate share {near.float().mean().item():.3f}, weight {args.near_weight}",
                  flush=True)
        pol = train(pol, X, Y, args.iters, args.lr, args.batch, device, tag="bc", W=W)
        from train.bptt import evaluate, policy_fn
        pol.eval()
        m = evaluate(params, policy_fn(pol), device, n=512)
        pol.train()
        print("   EVAL(sel) " + " ".join(f"{k}={v:.3f}" for k, v in m.items()), flush=True)
        ck = {"state_dict": pol.state_dict(), "hidden": args.hidden, "eval_sel": m, "round": r,
              "cfg": args.cfg, "effective_cfg": effective_cfg, "seed": args.seed}
        torch.save(ck, os.path.join(args.out, "last.pt"))
        torch.save(ck, os.path.join(args.out, f'round-{r:03d}.pt'))
        with open(os.path.join(args.out, 'metrics.jsonl'), 'a') as f:
            f.write(json.dumps(dict(round=r, samples=len(X), seconds=time.time()-t0, **m)) + '\n')
        if m["success"] > best:
            best = m["success"]
            torch.save(ck, os.path.join(args.out, "best.pt"))
        # dataset that produced THIS last.pt -> resuming continues from here
        save_dataset(r)
        if r == round0 + args.rounds:
            break
        # sample the student's own state distribution and label it.  The seed
        # depends on the global round index so a resumed run does not resample
        # the same episodes as the run it resumes from.
        Xs, Ys = dagger_round(params, pol, device, args.envs, args.steps, seed=S + r + 1,
                              band_mult=args.band_mult)
        print(f"   student states {tuple(Xs.shape)}", flush=True)
        X = torch.cat([X, Xs], 0)
        Y = torch.cat([Y, Ys], 0)
        # keep the dataset from growing without bound
        if X.shape[0] > args.max_data:
            keep = torch.randint(X.shape[0], (args.max_data,), device=device)
            X, Y = X[keep], Y[keep]

    print(f"saved {args.out}/last.pt  ({time.time()-t0:.0f}s)")


if __name__ == "__main__":
    main()
