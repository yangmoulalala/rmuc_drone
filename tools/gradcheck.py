"""Finite-difference gradient check of the trained loss w.r.t. the policy.

If BPTT makes the loss worse at lr=1e-5, either the gradient is wrong or the
loss is stochastic.  This separates the two:

  1. rollout(noise off), same seed      -> deterministic loss, check dL/dtheta
     against a finite difference along a random direction.
  2. rollout(noise on), 8 repeats        -> the noise floor of the loss.

If case 1 passes and case 2's spread is >> the step size, then BPTT is
descending a noisy objective and any single rollout is an unreliable estimate;
the fix is many rollouts / a frozen-noise evaluation, not a smaller lr.
"""
import sys

sys.path.insert(0, "/home/yang/drone")

import torch

from sim.env import GapEnv
from sim.params import Params
from train.policy import Policy

torch.manual_seed(0)
dev = "cpu"
p = Params()
env = GapEnv(p, dev)
env._d_max, env._d_min = 3.0, 1.5
env.n = 64

ck = torch.load("runs/dagger/last.pt", map_location=dev, weights_only=False)
pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
pol.load_state_dict(ck["state_dict"])


def loss_of(policy, horizon=150, seed=0):
    g = torch.Generator(device=dev).manual_seed(seed)
    obs = env.reset(env.n, gen=g)
    tot = torch.zeros(env.n, device=dev)
    for _ in range(horizon):
        a = policy(obs)
        obs, c, done, _ = env.step(a)
        tot = tot + c
        if done.all():
            break
    return tot.mean()


# ---------------------------------------------------------------- 1. noise
pol.eval()
print("== rollout-to-rollout spread (same weights, different env noise)")
with torch.no_grad():
    Ls = [loss_of(pol, seed=s).item() for s in range(6)]
print("   ", "  ".join(f"{x:.2f}" for x in Ls))
print(f"    mean {sum(Ls)/len(Ls):.2f}   std {torch.tensor(Ls).std():.2f}"
      f"   range {max(Ls)-min(Ls):.2f}")

# ------------------------------------------------------- 2. finite diff
print("\n== directional derivative, deterministic rollout")
g = torch.Generator(device=dev).manual_seed(0)
d = [torch.randn(q.shape, generator=g) for q in pol.parameters()]
norm = torch.sqrt(sum((x * x).sum() for x in d))
d = [x / norm for x in d]

for eps in (1e-3, 1e-4):
    pol.zero_grad(set_to_none=True)
    L0 = loss_of(pol, seed=7)
    L0.backward()
    ad = sum((q.grad * x).sum() for q, x in zip(pol.parameters(), d)).item()

    with torch.no_grad():
        for q, x in zip(pol.parameters(), d):
            q.add_(eps * x)
    Lp = loss_of(pol, seed=7).item()
    with torch.no_grad():
        for q, x in zip(pol.parameters(), d):
            q.sub_(eps * x)
    fd = (Lp - L0.item()) / eps
    print(f"   eps={eps:.0e}   analytic {ad:+10.4f}   finite-diff {fd:+10.4f}"
          f"   ratio {ad/fd if fd else float('nan'):+.4f}")

# ------------------------------------------------- 3. per-term magnitudes
print("\n== is the loss dominated by terms that cannot be improved?")
print("   (compare the success-episode cost 25 and the collision 100+)")
