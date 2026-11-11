"""Evaluate a checkpoint on the DISTRIBUTION IT WAS TRAINED ON vs the real task.

Training with informed reset samples mid-approach starts.  Evaluation on fresh
starts then measures a different distribution.  If the gap is large, the
training signal was aimed at the wrong states and no amount of training will
show up in the real metric.

This runs one checkpoint on both distributions, per distance band.

    python tools/distmatch.py --ckpt runs/ft_seg2/last.pt
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402

BANDS = ((1.5, 3.0, 150), (3.0, 6.0, 220), (6.0, 11.0, 300), (11.0, 15.0, 400))


def run(pol, dmin, dmax, horizon, informed_p, n=512):
    p = Params()
    p.task.horizon = horizon
    e = GapEnv(p, "cpu")
    e._d_max, e._d_min = dmax, dmin
    torch.manual_seed(0)
    obs = e.reset(n, informed_p=informed_p, horizon=horizon)
    with torch.no_grad():
        for _ in range(horizon):
            obs, c, done, _ = e.step(pol(obs))
            if done.all():
                break
    s = e.stat
    return (float(s["success"].mean()), float(s["collision"].mean()),
            float(s["timeout"].mean()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", type=str, default="runs/ft_seg2/last.pt")
    ap.add_argument("--n", type=int, default=512)
    args = ap.parse_args()

    pol = Policy(hidden=96)
    pol.load_state_dict(torch.load(args.ckpt, map_location="cpu",
                                   weights_only=False)["state_dict"])
    pol.eval()

    print(f"{args.ckpt}")
    print(f"{'band':>12s} {'fresh-start':>28s} {'informed':>28s}")
    print(f"{'':>12s} {'succ':>8s} {'coll':>8s} {'tmo':>8s} "
          f"{'succ':>8s} {'coll':>8s} {'tmo':>8s}")
    for dmin, dmax, h in BANDS:
        a = run(pol, dmin, dmax, h, 0.0, args.n)
        b = run(pol, dmin, dmax, h, 0.5, args.n)
        print(f"{dmin:5.1f}-{dmax:5.1f} {a[0]:8.3f} {a[1]:8.3f} {a[2]:8.3f} "
              f"{b[0]:8.3f} {b[1]:8.3f} {b[2]:8.3f}")


if __name__ == "__main__":
    main()
