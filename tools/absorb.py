"""What is the absorbing state at cost ~398?

With an oversized step the loss jumps to ~398.84 and then stops changing at
all -- bit for bit identical for the rest of the run.  A loss that is EXACTLY
constant means every environment is in a state where the cost no longer depends
on the action: the policy has saturated and the aircraft is doing something
degenerate, and the gradient has gone to zero.

This matters because it is the attractor the training loop falls into, so it is
worth knowing what it looks like.

    python tools/absorb.py
"""
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402


def describe(env, pol, horizon, tag):
    torch.manual_seed(7)
    obs = env.reset(env.n)
    tot = torch.zeros(env.n)
    acts = []
    for _ in range(horizon):
        a = pol(obs)
        acts.append(a.detach())
        obs, c, done, _ = env.step(a)
        tot = tot + c
    A = torch.stack(acts)                       # H x n x 4
    s = env.stat
    n = env.n
    print(f"--- {tag}")
    print(f"    loss {tot.mean().item():9.3f}  succ {s['success'].mean().item():.3f}"
          f"  coll {s['collision'].mean().item():.3f}"
          f"  tmo {s['timeout'].mean().item():.3f}")
    print(f"    action mean  {A.mean((0,1)).tolist()}")
    print(f"    action std   {A.std((0,1)).tolist()}")
    print(f"    action |a|>0.97 fraction {(A.abs()>0.97).float().mean().item():.3f}")
    print(f"    speed  {env.s.v.norm(dim=-1).mean().item():6.3f} m/s"
          f"   tilt (z_b.z) {((1 - env.s.q[:,0]**2 - env.s.q[:,1]**2 - env.s.q[:,2]**2)**0.5).mean().item():+.3f}")
    d = env._signed_dist(env.s.p, env.p_G, env.R_G)
    print(f"    dist to gate  {d.mean().item():6.2f} m  (min {d.min().item():.2f})")


def main():
    dev = "cpu"
    p = Params()
    p.task.horizon = 100
    env = GapEnv(p, dev)
    env._d_max, env._d_min = 3.0, p.task.d_min
    env.n = 32

    pol = Policy(hidden=96).to(dev)
    pol.load_state_dict(torch.load("runs/dagger/last.pt", map_location=dev,
                                   weights_only=False)["state_dict"])
    describe(env, pol, 20, "checkpoint runs/dagger/last.pt, H=20")

    # reproduce the absorbing step: one huge SGD step, then look
    torch.manual_seed(7)
    obs = env.reset(env.n)
    opt = torch.optim.SGD(pol.parameters(), lr=1e-2)
    tot = 0.0
    for _ in range(20):
        obs, c, done, _ = env.step(pol(obs))
        tot = tot + c.mean()
    pol.zero_grad(set_to_none=True)
    tot.backward()
    opt.step()
    describe(env, pol, 20, "after one SGD lr=1e-2 step (the 1354 jump)")

    for _ in range(3):
        torch.manual_seed(7)
        obs = env.reset(env.n)
        tot = 0.0
        for _ in range(20):
            obs, c, done, _ = env.step(pol(obs))
            tot = tot + c.mean()
        pol.zero_grad(set_to_none=True)
        tot.backward()
        opt.step()
    describe(env, pol, 20, "after 4 such steps (the 398 plateau)")


if __name__ == "__main__":
    main()
