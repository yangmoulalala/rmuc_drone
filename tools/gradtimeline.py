"""Which TIMESTEP does the backward pass explode at?

The closed loop is stable (tools/chaos.py: lambda = -0.007/step), so a
perturbation in the state does NOT grow forward in time.  Yet the gradient norm
goes 40 (H=20) -> 41147 (H=100): a factor of 1000 for a 5x longer horizon.  A
stable system cannot produce that by accumulating H similar-sized terms, so
something in the BACKWARD path is amplifying.

This sums the gradient of each individual timestep's cost separately and prints
||dL_t/dtheta|| against t.  If the curve grows towards the END of the rollout,
the explosion is in the terminal / late-time terms.  If it grows towards the
START, it is in the early transient.

    python tools/gradtimeline.py --init runs/dagger/last.pt
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--init", type=str, default="runs/dagger/last.pt")
    ap.add_argument("--envs", type=int, default=32)
    ap.add_argument("--horizon", type=int, default=100)
    args = ap.parse_args()

    p = Params()
    p.task.horizon = args.horizon + 50
    env = GapEnv(p, "cpu")
    env._d_max, env._d_min = 3.0, p.task.d_min
    env.n = args.envs

    pol = Policy(hidden=96)
    pol.load_state_dict(torch.load(args.init, map_location="cpu",
                                   weights_only=False)["state_dict"])

    torch.manual_seed(5)
    obs = env.reset(env.n)
    costs = []
    for _ in range(args.horizon):
        a = pol(obs)
        obs, c, done, _ = env.step(a)
        costs.append(c.mean())

    print(f"envs={args.envs}  H={args.horizon}")
    print(f"{'t':>4s} {'cost_t':>10s} {'|dL_t/dtheta|':>15s} {'cumulative':>12s}")
    cum = 0.0
    rows = []
    for t in range(len(costs) - 1, -1, -1):
        pol.zero_grad(set_to_none=True)
        costs[t].backward(retain_graph=True)
        g = sum(float((q.grad ** 2).sum()) for q in pol.parameters()
                if q.grad is not None) ** 0.5
        rows.append((t, float(costs[t]), g))
    rows.sort()
    running = 0.0
    for t, c, g in rows:
        running += g * g
        if t % 5 == 0 or t >= len(rows) - 5 or g > 50:
            print(f"{t:4d} {c:10.4f} {g:15.3f} {running**0.5:12.3f}")


if __name__ == "__main__":
    main()
