"""Behaviour cloning from the geometric baseline, then BPTT fine-tuning.

Why: the baseline already traverses the gate 100% of the time at every
distance.  BPTT from a random init cannot find "fly forward AND centre" in a
few hundred iterations, because at 3 m the gate is only ~70 px wide, i.e.
uv ~ 0.06, so the centring signal is tiny compared to the time-to-go cost.
Booting from a working controller is both faster and far more reliable.

    python train/bc.py --iters 3000

Then fine-tune with
    python train/bptt.py --init runs/bc/last.pt ...
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import torch
import torch.nn.functional as F

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sim.env import GapEnv                      # noqa: E402
from sim.params import Params, load             # noqa: E402
from train.policy import Policy                 # noqa: E402
from sim.expert import expert_action            # noqa: E402


def baseline(env, obs, k):
    return expert_action(env)


def collect(params, device, d_min, d_max, n_envs, steps, seed=0):
    """Roll the baseline out and return (obs, action) pairs."""
    torch.manual_seed(seed)
    env = GapEnv(params, device)
    env._d_max, env._d_min = d_max, d_min
    obs = env.reset(n_envs, horizon=steps)
    O, A = [], []
    with torch.no_grad():
        for k in range(steps):
            a = baseline(env, obs, k)
            O.append(obs)
            A.append(a)
            obs, _, done, _ = env.step(a)
            if done.all():
                break
    return torch.cat(O, 0), torch.cat(A, 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iters", type=int, default=3000)
    ap.add_argument("--envs", type=int, default=1024)
    ap.add_argument("--steps", type=int, default=280)
    ap.add_argument("--hidden", type=int, default=96)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--batch", type=int, default=4096)
    ap.add_argument("--out", type=str, default="runs/bc")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--cfg", type=str, default=None)
    args = ap.parse_args()

    torch.manual_seed(args.seed)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    params = load(args.cfg) if args.cfg else Params()
    os.makedirs(args.out, exist_ok=True)

    print(f"collecting baseline rollouts on {device} ...", flush=True)
    t0 = time.time()
    # a spread of distances so the clone generalises to the whole funnel
    Xs, Ys = [], []
    for dmin, dmax in ((1.5, 3.0), (3.0, 6.0), (6.0, 11.0), (11.0, 15.0)):
        X, Y = collect(params, device, dmin, dmax, args.envs, params.task.horizon,
                       seed=args.seed)
        Xs.append(X)
        Ys.append(Y)
        print(f"  d0=[{dmin},{dmax}]  samples {tuple(X.shape)}", flush=True)
    X = torch.cat(Xs, 0)
    Y = torch.cat(Ys, 0)
    print(f"  total {tuple(X.shape)} in {time.time()-t0:.1f}s", flush=True)

    pol = Policy(hidden=args.hidden).to(device)
    # same normalisation rule as train/bptt.py (std floor 0.05), baked in
    with torch.no_grad():
        pol.obs_mean.copy_(X.mean(0))
        pol.obs_std.copy_(X.std(0).clamp_min(0.05))
    n = X.shape[0]
    idx = torch.arange(n, device=device)
    opt = torch.optim.Adam(pol.parameters(), lr=args.lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, args.iters, eta_min=args.lr * 0.02)
    bs = min(args.batch, n)
    for it in range(args.iters):
        sel = idx[torch.randint(n, (bs,), device=device)]
        pred = pol(X[sel])
        loss = F.mse_loss(pred, Y[sel])
        opt.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(pol.parameters(), 5.0)
        opt.step()
        sched.step()
        if it % 200 == 0 or it == args.iters - 1:
            with torch.no_grad():
                ae = (pol(X[::7]) - Y[::7]).abs().mean().item()
            print(f"it={it:5d} mse={loss.item():.5f} mae={ae:.4f}", flush=True)
    torch.save({"state_dict": pol.state_dict(), "hidden": args.hidden},
               os.path.join(args.out, "last.pt"))
    print(f"saved {args.out}/last.pt")


if __name__ == "__main__":
    main()
