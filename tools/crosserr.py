"""Crossing-error distribution at the gate plane: policy vs privileged expert.

    python tools/crosserr.py --ckpt runs/x/last.pt [--cfg cfg/tuned.json]

Answers: is the student's terminal failure lateral (e_u), vertical (e_v),
yaw, or bias vs scatter?  Uses the same exact-plane interpolation as env.step.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

from sim.env import GapEnv
from sim.expert import expert_action
from sim.params import Params, load
from sim.quad import quat_to_R
from train.policy import Policy

ap = argparse.ArgumentParser()
ap.add_argument("--ckpt", required=True)
ap.add_argument("--cfg", default=None)
ap.add_argument("--n", type=int, default=1024)
ap.add_argument("--dmin", type=float, default=1.5)
ap.add_argument("--dmax", type=float, default=15.0)
args = ap.parse_args()
dev = "cuda" if torch.cuda.is_available() else "cpu"
p = load(args.cfg) if args.cfg else Params()
ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
pol.load_state_dict(ck["state_dict"])
pol.eval()

H = p.task.horizon
for tag, fn in (("student", lambda e, o: pol(o)), ("expert", lambda e, o: expert_action(e))):
    torch.manual_seed(0)
    e = GapEnv(p, dev)
    e._d_min, e._d_max = args.dmin, args.dmax
    o = e.reset(args.n, informed_p=0.0, horizon=H)
    rec = torch.full((args.n, 4), float("nan"), device=dev)
    with torch.no_grad():
        for k in range(H):
            pp, dprev = e.s.p.clone(), e.d_prev.clone()
            o, c, d, info = e.step(fn(e, o))
            cr = info["success"] | info["hit"]
            if cr.any():
                dn = e._signed_dist(e.s.p, e.p_G, e.R_G)
                al = (dprev / (dprev - dn).clamp_min(1e-6)).clamp(0, 1)
                pc = pp + al.unsqueeze(-1) * (e.s.p - pp)
                R = quat_to_R(e.s.q)
                eu, ev, mg = e._aperture(pc, e.R_G, R)
                yaw = torch.rad2deg(torch.atan2((R[:, :, 0] * e.R_G[:, :, 1]).sum(-1),
                                                (-R[:, :, 0] * e.R_G[:, :, 0]).sum(-1)))
                rec[cr] = torch.stack([eu * 1e3, ev * 1e3, yaw, mg * 1e3], -1)[cr]
            if e.done.all():
                break
    r = rec[~torch.isnan(rec[:, 0])]
    succ = e.stat["success"].mean().item()
    print(f"{tag:8s} crossed={len(r):4d} succ={succ:.3f} | "
          f"e_u {r[:, 0].mean():+6.1f}±{r[:, 0].std():5.1f} mm | "
          f"e_v {r[:, 1].mean():+6.1f}±{r[:, 1].std():5.1f} mm | "
          f"yaw {r[:, 2].mean():+5.1f}±{r[:, 2].std():4.1f} deg | "
          f"margin median {r[:, 3].median():+6.1f} mm")
