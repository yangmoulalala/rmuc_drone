"""Is the cost ORDERING still success < collision < timeout?

The three outcomes must be ranked, because that ordering is the only thing
that makes the terminal state informative.  We make a "deliberately bad"
controller by biasing the pure-pursuit aim point so the aircraft flies at the
gate but off-centre, and sweep the bias until it starts hitting the frame.

    python tools/costorder.py
"""
import sys
import copy

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from tools.costcheck import baseline, hover    # noqa: E402

torch.manual_seed(0)


def run(pol, n=256, dmax=3.0, dmin=1.5, horizon=150, tag="", params=None):
    p = copy.deepcopy(params) if params is not None else Params()
    p.task.horizon = horizon
    e = GapEnv(p, "cpu")
    e._d_max, e._d_min = dmax, dmin
    obs = e.reset(n)
    tot = torch.zeros(n)
    for _ in range(horizon):
        a = pol(e, obs, 0)
        obs, c, done, _ = e.step(a)
        tot = tot + c
    s = e.stat
    ns = max(1.0, float(s["success"].sum()))
    nc = max(1.0, float(s["collision"].sum()))
    print(f"{tag:28s} cost {tot.mean().item():7.2f}"
          f"  succ {s['success'].sum().item()/n:5.1%}"
          f"  coll {s['collision'].sum().item()/n:5.1%}"
          f"  tmo {s['timeout'].sum().item()/n:5.1%}"
          f"   margin succ {s['margin'].sum().item()/ns*1e3:+7.1f} mm"
          f"  hit {s['margin_hit'].sum().item()/nc*1e3:+7.1f} mm")
    return tot.mean().item()


def biased(offset_m):
    """Pure pursuit, but aiming `offset_m` to the side of the gate centre."""
    def pol(e, obs, k):
        import sim.env as E
        old = e.p_G
        e.p_G = old + offset_m * e.R_G[:, :, 1]
        try:
            return baseline(e, obs, k)
        finally:
            e.p_G = old
    return pol


if __name__ == "__main__":
    import argparse
    from sim.params import load
    ap = argparse.ArgumentParser()
    ap.add_argument('--cfg', help='Explicit current/historical hardware config')
    args = ap.parse_args()
    params = load(args.cfg) if args.cfg else Params()
    horizon = params.task.horizon if args.cfg else 150
    print(f'outcome ordering check: {args.cfg or "legacy diagnostic"}')
    timeout_cost = run(hover, tag="HOVER (never arrives)", params=params, horizon=horizon)
    costs = []
    for off in (0.0, 0.01, 0.02, 0.025, 0.03, 0.04, 0.06):
        costs.append(run(biased(off), tag=f"pursuit, offset {off*1e3:4.0f} mm", params=params, horizon=horizon))
    assert costs[0] < costs[-1] < timeout_cost, (costs[0], costs[-1], timeout_cost)
    print('PASS: success < collision < timeout mean episode cost')
