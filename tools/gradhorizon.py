"""Does the BPTT gradient blow up with horizon?

A gradient norm of 1e4 against a clip of 5 means every Adam step is a pure
direction step of essentially arbitrary length.  That alone explains a loss
that walks uphill on a fixed batch.

Two candidate causes, and they need different fixes:

  * a few non-differentiable corners / clamps in the COST  -> gradient spikes
    that are large but go away when the offending states are left.
  * an unstable mode in the DYNAMICS                          -> the norm grows
    geometrically with the horizon, and no amount of clipping fixes it.

So: measure ||dL/dtheta|| as a function of truncation length, and separately
as a function of the number of envs (a spike from a rare state scales with n,
an unstable mode does not).

    python tools/gradhorizon.py --init runs/dagger/last.pt
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402


def grad_norm(env, pol, horizon, seed=7):
    torch.manual_seed(seed)
    obs = env.reset(env.n)
    total = 0.0
    for _ in range(horizon):
        a = pol(obs)
        obs, cost, done, _ = env.step(a)
        total = total + cost.mean()
    pol.zero_grad(set_to_none=True)
    total.backward()
    gn = sum(float((pr.grad ** 2).sum()) for pr in pol.parameters()
              if pr.grad is not None) ** 0.5
    return float(total), float(gn), env.stat


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--init", type=str, default="runs/dagger/last.pt")
    ap.add_argument("--envs", type=int, default=16)
    args = ap.parse_args()

    dev = "cpu"
    p = Params()
    env = GapEnv(p, dev)
    env._d_max, env._d_min = 3.0, p.task.d_min
    env.n = args.envs

    pol = Policy(hidden=96).to(dev)
    ck = torch.load(args.init, map_location=dev, weights_only=False)
    pol.load_state_dict(ck["state_dict"])

    print(f"envs={args.envs}  (gradient vs truncation length)\n")
    print(f"{'H':>5s} {'loss':>10s} {'grad_norm':>12s} {'per-step':>10s}"
          f" {'ratio':>8s} {'succ':>6s}")
    prev = None
    for H in (1, 2, 4, 6, 8, 10, 12, 16, 20, 25, 30, 40):
        env.n = args.envs
        p.task.horizon = max(H, 60)
        L, g, s = grad_norm(env, pol, H)
        # gradient accumulates only over H steps: normalise by sqrt(H) as a
        # reference for "random-walk-like" growth
        print(f"{H:5d} {L:10.2f} {g:12.2f} {g/(H**0.5):10.2f}"
              f" {(g/prev if prev else 0):8.2f} {s['success'].mean().item():6.3f}")
        prev = g

    print(f"\nenvs sweep at H=20 (a rare-state spike scales with n, a")
    print(f"true unstable mode does not)")
    print(f"{'n':>5s} {'loss':>10s} {'grad_norm':>12s} {'per env':>10s}")
    for n in (1, 2, 4, 8, 16, 32, 64):
        env.n = n
        L, g, s = grad_norm(env, pol, 20)
        print(f"{n:5d} {L:10.2f} {g:12.2f} {g/n:10.2f}")


if __name__ == "__main__":
    main()
