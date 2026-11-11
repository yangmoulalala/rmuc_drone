"""Per-term episode cost for a controller, split by outcome.

    python tools/costbreak.py [--ckpt runs/x/best.pt] [--cfg cfg/tuned.json]

Answers: is SUCCESS actually the cheapest outcome at every distance?
If a fast crash is cheaper than a slow success, BPTT will (correctly) learn
to crash -- no optimiser fix can help.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

from sim.env import GapEnv
from sim.params import Params, load

ap = argparse.ArgumentParser()
ap.add_argument("--ckpt", default=None)
ap.add_argument("--cfg", default=None)
ap.add_argument("--n", type=int, default=256)
ap.add_argument("--vwork", type=float, default=None, help="baseline cruise speed")
args = ap.parse_args()
dev = "cuda" if torch.cuda.is_available() else "cpu"
p = load(args.cfg) if args.cfg else Params()
if args.vwork:
    p.task.v_work = args.vwork

if args.ckpt:
    from train.policy import Policy
    ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
    pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
    pol.load_state_dict(ck["state_dict"])
    fn = lambda e, o, k: pol(o)          # noqa: E731
else:
    import tools.costcheck as cc
    cc.p = p
    fn = cc.baseline

for dmin, dmax in ((1.5, 3), (3, 6), (6, 11), (11, 15)):
    torch.manual_seed(0)
    e = GapEnv(p, dev)
    e._d_max, e._d_min = dmax, dmin
    obs = e.reset(args.n, horizon=p.task.horizon)
    acc = {}
    tot = torch.zeros(args.n, device=dev)
    with torch.no_grad():
        for k in range(p.task.horizon):
            alive = (~e.done).float()
            obs, c, done, _ = e.step(fn(e, obs, k))
            tot += c
            for kk, v in e.cost_terms.items():
                w = 1.0 if kk in ("term", "cross", "prog") else p.body.dt_ctrl
                acc[kk] = acc.get(kk, 0) + v * w * alive
            if done.all():
                break
    s = e.stat
    nc = (s["success"] + s["collision"]).sum().clamp_min(1)
    print(f"== d0 [{dmin},{dmax}]  succ {s['success'].mean():.2f} coll {s['collision'].mean():.2f} "
          f"tmo {s['timeout'].mean():.2f}  v_gate {(s['v_gate'].sum() / nc).item():.2f}")
    for name, m in (("SUCC", s["success"] > 0), ("COLL", s["collision"] > 0), ("TMO", s["timeout"] > 0)):
        if m.sum() == 0:
            continue
        parts = "  ".join(f"{kk}={v[m].mean().item():.1f}" for kk, v in acc.items()
                          if v[m].abs().mean() > 0.05)
        print(f"   {name:4s} n={int(m.sum())} total={tot[m].mean().item():6.1f} | {parts}")
