"""Does a fixed-batch improvement TRANSFER to fresh batches?

The training loop resamples every iteration.  A step that lowers the loss on
the batch it was computed from is only useful if it also lowers it on average
over fresh batches.  If it does not, the batch is too small and the gradient is
pure noise -- the fix is more envs, not a different optimiser.

Reports: fixed-batch loss and the mean loss over K fresh batches, before and
after N optimiser steps.

    python tools/transfer.py --init runs/dagger/last.pt
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402

FIXED_SEED = 7
FRESH_SEEDS = [101, 202, 303, 404, 505, 606]


def rollout(env, pol, horizon, seed, grad=False):
    torch.manual_seed(seed)
    obs = env.reset(env.n)
    tot = torch.zeros(env.n, device=obs.device)
    ctx = torch.enable_grad() if grad else torch.no_grad()
    with ctx:
        for _ in range(horizon):
            obs, c, done, _ = env.step(pol(obs))
            tot = tot + c
    return tot.mean(), env.stat


def evaluate(env, pol, horizon, tag):
    f, _ = rollout(env, pol, horizon, FIXED_SEED)
    fr = []
    succ = []
    for s in FRESH_SEEDS:
        L, st = rollout(env, pol, horizon, s)
        fr.append(float(L))
        succ.append(float(st["success"].mean()))
    m = sum(fr) / len(fr)
    sd = (sum((x - m) ** 2 for x in fr) / max(1, len(fr) - 1)) ** 0.5
    print(f"  {tag:10s} fixed {float(f):8.3f}   fresh {m:8.3f} +- {sd:6.3f}"
          f"   succ {sum(succ)/len(succ):.3f}")
    return float(f), m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--init", type=str, default="runs/dagger/last.pt")
    ap.add_argument("--envs", type=int, default=64)
    ap.add_argument("--horizon", type=int, default=100)
    ap.add_argument("--steps", type=int, default=10)
    ap.add_argument("--lr", type=float, default=1e-4)
    args = ap.parse_args()

    dev = "cuda" if torch.cuda.is_available() else "cpu"
    p = Params()
    p.task.horizon = 200
    env = GapEnv(p, dev)
    env._d_max, env._d_min = 3.0, p.task.d_min
    env.n = args.envs

    pol = Policy(hidden=96).to(dev)

    print(f"envs={args.envs}  H={args.horizon}  lr={args.lr}")
    evaluate(env, pol, args.horizon, "before")

    # Fixed-batch descent first, to confirm it works on that batch alone.
    opt = torch.optim.Adam(pol.parameters(), lr=args.lr)
    for i in range(args.steps):
        loss, _ = rollout(env, pol, args.horizon, FIXED_SEED, grad=True)
        opt.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(pol.parameters(), 5.0)
        opt.step()
        if i % 5 == 0:
            evaluate(env, pol, args.horizon, f"step {i}")

    evaluate(env, pol, args.horizon, "after")


if __name__ == "__main__":
    main()
