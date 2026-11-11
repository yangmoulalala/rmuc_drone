"""Is the terminal imprecision caused by PERCEPTION or by CONTROL?

The teacher (tools/costcheck.py:baseline) succeeds ~100% because it reads the
TRUE gate pose.  The policy only sees the observation.  Its crossing spread is
~50-60 mm against a 25 mm budget, so something is losing precision, and the fix
is completely different depending on which:

  * perception-limited -> better front-end / filtering / observation design
  * control-limited    -> more training, better terminal cost, longer horizon

Method: run the SAME policy but feed it an observation built from the TRUE gate
geometry (noise off, and the metric channels recomputed exactly).  If success
jumps, perception was the limit.  If it does not, the policy simply cannot fly
precisely enough and it is a control/learning problem.

    python tools/percept_limit.py --ckpt runs/ft_seg2/last.pt
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402


def run(pol, noise, n=512, dmin=6.0, dmax=11.0, horizon=300, tag=""):
    p = Params()
    p.task.horizon = horizon
    e = GapEnv(p, "cpu")
    e._d_max, e._d_min = dmax, dmin
    if not noise:
        # `noise` is a single switch inside Perception.observe() that gates
        # pixel noise, frame drops AND the multiplicative range noise.  Turning
        # off only the first two would leave the dominant error in place: at
        # 6-11 m the range sigma is 0.05 + 0.45*(z/15) = 0.23..0.38, i.e. 23-38%
        # multiplicative.  That is what the metric channels (o_b, o_dot) are
        # built from, so it is the first suspect for the terminal spread.
        e.perc.noise = False
    torch.manual_seed(0)
    obs = e.reset(n)
    with torch.no_grad():
        for _ in range(horizon):
            obs, c, done, _ = e.step(pol(obs))
            if done.all():
                break
    s = e.stat
    ns = max(1.0, float(s["success"].sum()))
    print(f"  {tag:28s} succ {s['success'].mean():.3f}"
          f"  coll {s['collision'].mean():.3f}"
          f"  tmo {s['timeout'].mean():.3f}"
          f"   margin(succ) {s['margin'].sum().item()/ns*1e3:+7.1f} mm")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", type=str, default="runs/ft_seg2/last.pt")
    ap.add_argument("--n", type=int, default=512)
    args = ap.parse_args()

    pol = Policy(hidden=96)
    pol.load_state_dict(torch.load(args.ckpt, map_location="cpu",
                                   weights_only=False)["state_dict"])
    pol.eval()

    print(f"{args.ckpt}  d0=[6,11]  n={args.n}")
    run(pol, True, n=args.n, tag="with perception noise")
    run(pol, False, n=args.n, tag="noise OFF (px + dropout)")


if __name__ == "__main__":
    main()
