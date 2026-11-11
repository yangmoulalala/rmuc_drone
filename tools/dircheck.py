"""Is the BPTT gradient DIRECTION correct?  (noise off, so the map is smooth)

The line search shows the best attainable decrease at H=100 is 0.01%, while the
first-order prediction says `|g| * s` should be 200x larger.  A gradient whose
predicted decrease is 200x the achievable one is either (a) not the gradient of
this function, or (b) evaluated across a discontinuity, where the finite
difference and the analytic derivative disagree by construction.

Perception adds Gaussian noise and randomly drops frames.  A dropped frame is a
hard branch: the observation jumps, and with it the policy's action.  The
analytic gradient sees only the branch it passed through, while the finite
difference sees both.  So the test is run with `noise=False`.

cos(angle) between the analytic gradient and the centred finite difference
along the gradient direction:
     cos ~ 1   the gradient is right, the problem is scale/curvature
     cos ~ 0   the gradient is not a descent direction at all
     cos ~ -1  the sign is inverted

    python tools/dircheck.py --init runs/dagger/last.pt --horizon 20
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402


def make(noise):
    p = Params()
    p.task.horizon = 400
    env = GapEnv(p, "cpu")
    env._d_max, env._d_min = 3.0, p.task.d_min
    if not noise:
        # force determinism: no sensor noise, no dropped frames.  A dropped
        # frame is a hard branch in the observation, where the analytic
        # gradient (one branch) and a finite difference (both branches)
        # disagree by construction.
        env.perc.cam.px_noise = 0.0
        env.perc.cam.corner_px_noise = 0.0
        env.perc.cam.dropout_prob = 0.0
    return env


def loss_of(env, pol, horizon, seed=5):
    torch.manual_seed(seed)
    obs = env.reset(env.n)
    tot = torch.zeros(env.n)
    for _ in range(horizon):
        obs, c, done, _ = env.step(pol(obs))
        tot = tot + c
    return tot.mean()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--init", type=str, default="runs/dagger/last.pt")
    ap.add_argument("--envs", type=int, default=64)
    ap.add_argument("--horizon", type=int, default=20)
    args = ap.parse_args()

    pol = Policy(hidden=96)
    pol.load_state_dict(torch.load(args.init, map_location="cpu",
                                   weights_only=False)["state_dict"])

    for noise in (False, True):
        env = make(noise)
        env.n = args.envs
        tag = "noise ON " if noise else "noise OFF"

        # reproducibility
        Ls = []
        for _ in range(3):
            with torch.no_grad():
                Ls.append(float(loss_of(env, pol, args.horizon)))
        rep = max(Ls) - min(Ls)

        L0 = loss_of(env, pol, args.horizon)
        pol.zero_grad(set_to_none=True)
        L0.backward()
        g = [q.grad.detach().clone() for q in pol.parameters()]
        gn = sum(float((x ** 2).sum()) for x in g) ** 0.5
        gh = [x / gn for x in g]

        print(f"\n=== {tag}  H={args.horizon} n={args.envs}  "
              f"loss {float(L0):.5f}  repeat spread {rep:.2e}  |g| {gn:.1f}")

        if gn < 1e-8:
            print("    gradient is zero")
            continue

        for eps in (1e-4, 1e-3):
            with torch.no_grad():
                for q, x in zip(pol.parameters(), gh):
                    q.add_(eps * x)
            with torch.no_grad():
                Lp = float(loss_of(env, pol, args.horizon))
            with torch.no_grad():
                for q, x in zip(pol.parameters(), gh):
                    q.sub_(2 * eps * x)
            with torch.no_grad():
                Lm = float(loss_of(env, pol, args.horizon))
            with torch.no_grad():
                for q, x in zip(pol.parameters(), gh):
                    q.add_(eps * x)             # restore

            fd = (Lp - Lm) / (2 * eps)          # d L / d s along unit dir
            ana = gn                            # analytic, same units
            cos = ana / fd if abs(fd) > 1e-12 else float("nan")
            print(f"    eps={eps:.0e}  analytic {ana:+11.3f}"
                  f"   centred FD {fd:+11.3f}   cos-angle {cos:+7.4f}")


if __name__ == "__main__":
    main()
