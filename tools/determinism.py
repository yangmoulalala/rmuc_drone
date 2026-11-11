"""Is the rollout loss even DETERMINISTIC for a fixed initial batch?

Before any conclusion about gradient descent is trustworthy, the loss must be
reproducible. Two calls with identical parameters and identical seeds have to
return identical numbers. If they do not, then "the loss went up after a step"
is meaningless -- it may just be a different noise draw.
"""
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402


def loss_once(env, pol, horizon, seed):
    torch.manual_seed(seed)
    obs = env.reset(env.n)
    tot = torch.zeros(env.n)
    with torch.no_grad():
        for _ in range(horizon):
            obs, c, done, _ = env.step(pol(obs))
            tot = tot + c
    return tot.mean().item(), env.stat["success"].mean().item()


def main():
    dev = "cpu"
    p = Params()
    p.task.horizon = 100
    env = GapEnv(p, dev)
    env._d_max, env._d_min = 3.0, p.task.d_min
    env.n = 32
    pol = Policy(hidden=96).to(dev)
    ck = torch.load("runs/dagger/last.pt", map_location=dev, weights_only=False)
    pol.load_state_dict(ck["state_dict"])

    print("same seed, five repeats:")
    for i in range(5):
        L, s = loss_once(env, pol, 16, 7)
        print(f"  {i}  loss {L:.8f}  succ {s:.3f}")

    print("\ndifferent seeds (this is the sampling variance of the batch):")
    vals = []
    for sd in range(6):
        L, s = loss_once(env, pol, 16, 100 + sd)
        vals.append(L)
        print(f"  seed {100+sd}  loss {L:.4f}  succ {s:.3f}")
    print(f"  spread {max(vals)-min(vals):.4f}")


if __name__ == "__main__":
    main()
