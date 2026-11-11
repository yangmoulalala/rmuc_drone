"""Terminal-outcome economics: is crashing cheaper than failing to arrive?

BPTT minimises the total cost, so it will happily choose the cheapest FAILURE
if that is cheaper than trying and failing.  The per-step costs accumulate over
the episode, which means the cost of a timeout secretly grows with the horizon
while the cost of a crash is frozen at the moment of impact.  If that makes
"crash early" cheaper than "hover", the policy is being paid to crash, and the
learned behaviour will be aggressive-and-crashy, not accurate.

This prints the total episode cost of each outcome, computed from the real cost
function, plus the impact time, so the ordering can be judged in absolute
terms rather than by weight names.

    python tools/outcome.py
"""
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from tools.costcheck import baseline, hover    # noqa: E402
from tools.costorder import biased             # noqa: E402


def run(pol, n=256, dmax=3.0, dmin=1.5, horizon=150, tag=""):
    p = Params()
    p.task.horizon = horizon
    e = GapEnv(p, "cpu")
    e._d_max, e._d_min = dmax, dmin
    obs = e.reset(n)
    tot = torch.zeros(n)
    t_end = torch.zeros(n)
    for k in range(horizon):
        obs, c, done, _ = e.step(pol(e, obs, k))
        tot = tot + c
        t_end = torch.where((t_end == 0) & done, torch.full_like(t_end, k + 1.0), t_end)
    s = e.stat
    ns = s["success"] > 0
    nc = s["collision"] > 0
    nt = s["timeout"] > 0
    fr = lambda m: float(tot[m].mean()) if bool(m.any()) else float("nan")
    ft = lambda m: float(t_end[m].mean()) if bool(m.any()) else float("nan")
    print(f"{tag:26s} succ {fr(ns):7.1f} (t={ft(ns):5.1f})"
          f"   coll {fr(nc):7.1f} (t={ft(nc):5.1f})"
          f"   tmo {fr(nt):7.1f} (t={ft(nt):5.1f})")
    return fr(ns), fr(nc), fr(nt)


if __name__ == "__main__":
    print("total episode cost by OUTCOME  (want: succ < coll < timeout)\n")
    run(hover, tag="HOVER -> always timeout")
    run(baseline, tag="BASELINE -> success")
    for off in (0.030, 0.045, 0.060):
        run(biased(off), tag=f"aim {off*1e3:.0f} mm off -> crash")
