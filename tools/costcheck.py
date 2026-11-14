"""Cost sanity check.

1. hover policy  -> what does the cost look like, is the ordering
                    success < collision < timeout preserved?
2. a hand written geometric controller -> can the env even be solved?
"""
import sys

sys.path.insert(0, "/home/yang/drone")

import math

import torch

from sim.env import GapEnv
from sim.params import Params
from sim.quad import quat_to_R

torch.manual_seed(0)
dev = "cuda" if torch.cuda.is_available() else "cpu"
p = Params()
p.task.horizon = 150


def run(pol, n=256, dmax=3.0, dmin=1.5, horizon=150, tag=""):
    e = GapEnv(p, dev)
    e._d_max, e._d_min = dmax, dmin
    obs = e.reset(n)
    tot = torch.zeros(n, device=dev)
    first_done = torch.zeros(n, device=dev)
    for k in range(horizon):
        a = pol(e, obs, k)
        obs, c, done, _ = e.step(a)
        tot = tot + c
        first_done = torch.where((first_done == 0) & done, torch.full_like(first_done, float(k)), first_done)
    s = e.stat
    nf = float(n)
    print(f"--- {tag} d0 in [{dmin},{dmax}] n={n}")
    print(f"    cost/episode  mean {tot.mean().item():8.2f}  min {tot.min().item():8.2f}  max {tot.max().item():8.2f}")
    print(f"    succ {s['success'].sum().item()/nf:.3f}  coll {s['collision'].sum().item()/nf:.3f}"
          f"  miss {s['miss'].sum().item()/nf:.3f}  tmo {s['timeout'].sum().item()/nf:.3f}")
    print(f"    steps-to-end  mean {first_done.mean().item():.1f}")
    return e, tot


def hover(e, obs, k):
    from train.policy import hover_action
    a = torch.zeros(obs.shape[0], 4, device=obs.device)
    a[:, 0] = hover_action(e.p)
    return a


# ---------------------------------------------------------------- baseline
# Body-rate controller.  We cheat and read the TRUE gate pose from the env --
# this is only a sanity check / behaviour cloning teacher, NOT the policy.
def baseline(e, obs, k):
    """Privileged geometric controller; see sim/expert.py (single source)."""
    from sim.expert import expert_action
    return expert_action(e)


if __name__ == "__main__":
    import argparse
    from sim.params import load
    ap = argparse.ArgumentParser()
    ap.add_argument('--cfg', help='Explicit hardware config; omit for legacy diagnostic')
    args = ap.parse_args()
    if args.cfg:
        p = load(args.cfg)
    run(hover, n=256, tag="HOVER", horizon=p.task.horizon)
    run(baseline, n=256, tag="BASELINE", horizon=p.task.horizon)
