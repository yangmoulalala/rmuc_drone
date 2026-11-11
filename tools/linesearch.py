"""Line search along the BPTT gradient on a fixed batch.

If the gradient were usable, a small enough step MUST decrease the loss (that
is what "descent direction" means).  This finds out how small "small enough"
is, and compares that with the learning rate training actually uses.

Diagnosis being tested: the gradient norm is ~1e4 but training clips it to 5.
Clipping throws away the magnitude, so with lr=1e-4 the step length is
lr * 5 = 5e-4 while the gradient predicts a first-order decrease of
||g|| * 5e-4 = 5.  On a loss of ~6 that is a 100% overshoot -- a wild jump,
not a descent step.  The gradient direction may be perfectly fine; the STEP
LENGTH is ~500x too big.

    python tools/linesearch.py --init runs/dagger/last.pt
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402

SEED = 7


def fixed_loss(env, pol, horizon, grad=False):
    torch.manual_seed(SEED)
    obs = env.reset(env.n)
    tot = torch.zeros(env.n)
    ctx = torch.enable_grad() if grad else torch.no_grad()
    with ctx:
        for _ in range(horizon):
            obs, c, done, _ = env.step(pol(obs))
            tot = tot + c
    return tot.mean()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--init", type=str, default="runs/dagger/last.pt")
    ap.add_argument("--envs", type=int, default=32)
    ap.add_argument("--horizon", type=int, default=20)
    args = ap.parse_args()

    dev = "cpu"
    p = Params()
    p.task.horizon = 100
    env = GapEnv(p, dev)
    env._d_max, env._d_min = 3.0, p.task.d_min
    env.n = args.envs

    pol = Policy(hidden=96).to(dev)
    ck = torch.load(args.init, map_location=dev, weights_only=False)
    pol.load_state_dict(ck["state_dict"])
    theta0 = [pr.detach().clone() for pr in pol.parameters()]

    L0 = fixed_loss(env, pol, args.horizon, grad=True)
    pol.zero_grad(set_to_none=True)
    L0.backward()
    grads = [pr.grad.detach().clone() for pr in pol.parameters()]
    gn = sum(float((g ** 2).sum()) for g in grads) ** 0.5
    L0v = float(L0)
    print(f"H={args.horizon}  envs={args.envs}  loss={L0v:.6f}  |grad|={gn:.3f}")
    print(f"first-order prediction for a step of length s: dL = -|grad|*s")
    print(f"so a step of length s={1e-4/gn:.2e} predicts dL = -1e-4 (safe)\n")

    def set_step(s):
        """move theta by s * unit-gradient"""
        with torch.no_grad():
            for pr, g, t0 in zip(pol.parameters(), grads, theta0):
                pr.copy_(t0 - s * g / max(gn, 1e-12))

    print(f"{'step_len s':>12s} {'loss':>12s} {'dL actual':>12s}"
          f" {'dL predicted':>13s}")
    best = (0.0, L0v)
    for s in (0.0, 1e-8, 3e-8, 1e-7, 3e-7, 1e-6, 3e-6, 1e-5, 3e-5,
              1e-4, 3e-4, 1e-3, 3e-3, 5e-3):
        set_step(s)
        L = float(fixed_loss(env, pol, args.horizon))
        print(f"{s:12.1e} {L:12.6f} {L-L0v:+12.6f} {-gn*s:+13.6f}")
        if L < best[1]:
            best = (s, L)

    print(f"\nbest step length {best[0]:.2e} -> loss {best[1]:.6f}"
          f"  ({100*(best[1]-L0v)/L0v:+.2f}%)")
    print(f"training uses clip=5, lr=1e-4  =>  effective step 5e-4")
    print(f"ratio to the best step: {5e-4/max(best[0],1e-30):.0f}x too big"
          if best[0] > 0 else "")


if __name__ == "__main__":
    main()
