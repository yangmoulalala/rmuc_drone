"""Gradient norm per cost term (w.r.t. policy params) near the gate.

    python tools/gradsplit.py --ckpt runs/x/last.pt [--cfg cfg/tuned.json] [--soft 0.003]

Answers: which terms actually push the policy, and does the collision
penalty carry any gradient at all (it is zero when coll_soft == 0)?
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

from sim.env import GapEnv
from sim.params import Params, load
from train.policy import Policy

ap = argparse.ArgumentParser()
ap.add_argument("--ckpt", required=True)
ap.add_argument("--cfg", default=None)
ap.add_argument("--soft", type=float, nargs="*", default=[0.0, 0.003])
ap.add_argument("--n", type=int, default=4096)
ap.add_argument("--steps", type=int, default=40)
args = ap.parse_args()
dev = "cuda" if torch.cuda.is_available() else "cpu"
p = load(args.cfg) if args.cfg else Params()
ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
pol.load_state_dict(ck["state_dict"])
params = list(pol.parameters())
ONE_SHOT = ("cross", "term", "prog")

for soft in args.soft:
    p.task.coll_soft = soft
    torch.manual_seed(3)
    e = GapEnv(p, dev)
    # near-gate informed starts so crossings happen inside the window
    o = e.reset(args.n, d_min=0.45, d_max=1.5, informed_p=1.0, horizon=args.steps + 20)
    acc = {}
    for _ in range(args.steps):
        o, c, d, _ = e.step(pol(o))
        for kk, v in e.cost_live.items():
            w = 1.0 if kk in ONE_SHOT else p.body.dt_ctrl
            acc[kk] = acc.get(kk, 0) + (v * w).sum()
    out = {}
    for kk, v in acc.items():
        if not torch.is_tensor(v) or not v.requires_grad:
            out[kk] = 0.0
            continue
        g = torch.autograd.grad(v / args.n, params, retain_graph=True, allow_unused=True)
        out[kk] = float(sum(gi.norm() ** 2 for gi in g if gi is not None) ** 0.5)
    hits = int(e.stat["collision"].sum())
    succ = int(e.stat["success"].sum())
    terms = "  ".join(f"{k}={v:.2f}" for k, v in sorted(out.items(), key=lambda x: -x[1]))
    print(f"coll_soft={soft}  succ={succ} hits={hits}  |grad| per term: {terms}")
