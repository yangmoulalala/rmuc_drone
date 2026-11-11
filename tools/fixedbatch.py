"""Does the BPTT loss DECREASE on a FIXED batch?

This separates two very different failures that look identical in the training
log:

  A. wrong gradient  -> the loss rises even on the batch it was just computed
                        from.  That is a bug in the differentiable path.
  B. sampling drift  -> the loss falls on a fixed batch but rises on freshly
                        sampled ones, because the policy moves into states the
                        cost function values differently.

The training log cannot tell them apart, because every iteration resamples the
environment AND the perception noise, so "loss" is a fresh random variable.

Both the initial states and the perception noise come from the global torch
RNG, so seeding it identically before every rollout makes the whole rollout
deterministic given the policy.  That is the fixed batch.

    python tools/fixedbatch.py --init runs/dagger/last.pt
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402


def rollout_loss(env, policy, horizon, seed=7, grad=True):
    """One rollout on the FIXED batch (states + noise both from `seed`)."""
    torch.manual_seed(seed)
    obs = env.reset(env.n)
    total = torch.zeros(env.n, device=obs.device)
    ctx = torch.enable_grad() if grad else torch.no_grad()
    with ctx:
        for _ in range(horizon):
            a = policy(obs)
            obs, cost, done, _ = env.step(a)
            total = total + cost
    return total.mean(), env.stat


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--init", type=str, default="runs/dagger/last.pt")
    ap.add_argument("--steps", type=int, default=25)
    ap.add_argument("--lr", type=float, default=3e-5)
    ap.add_argument("--envs", type=int, default=96)
    ap.add_argument("--horizon", type=int, default=100)
    ap.add_argument("--d-max", type=float, default=3.0)
    args = ap.parse_args()

    dev = "cuda" if torch.cuda.is_available() else "cpu"
    p = Params()
    p.task.horizon = args.horizon
    env = GapEnv(p, dev)
    env._d_max, env._d_min = args.d_max, p.task.d_min
    env.n = args.envs

    pol = Policy(hidden=96).to(dev)
    ck = torch.load(args.init, map_location=dev, weights_only=False)
    pol.load_state_dict(ck["state_dict"])

    opt = torch.optim.Adam(pol.parameters(), lr=args.lr)

    base, s = rollout_loss(env, pol, args.horizon, grad=False)
    print(f"fixed-batch loss, no update yet: {base.item():.4f}"
          f"   succ {s['success'].mean().item():.3f}")

    for i in range(args.steps):
        loss, _ = rollout_loss(env, pol, args.horizon, grad=True)
        opt.zero_grad(set_to_none=True)
        loss.backward()
        gn = torch.nn.utils.clip_grad_norm_(pol.parameters(), 5.0).item()
        opt.step()
        after, s2 = rollout_loss(env, pol, args.horizon, grad=False)
        flag = "OK" if after.item() < loss.item() else "WORSE"
        print(f"  it {i:3d}  grad_flow {loss.item():9.4f}"
              f"   after step {after.item():9.4f}  {flag}"
              f"   grad_norm {gn:8.3f}   succ {s2['success'].mean().item():.3f}")
        if not torch.isfinite(after):
            print("  NaN, abort")
            break


if __name__ == "__main__":
    main()
