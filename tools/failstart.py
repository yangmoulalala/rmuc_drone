"""Which START conditions fail?  Success vs initial distance / lateral offset /
bearing / yaw error, for one checkpoint, fresh starts in one band.

    python tools/failstart.py --ckpt runs/x/last.pt [--dmin 1.5 --dmax 3]

Also reports how the failures cross (e_u, e_v, yaw at the plane) so we can
tell "lateral miss" from "vertical miss" from "arrives tilted".
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

from sim.env import GapEnv
from sim.params import Params, load
from sim.quad import quat_to_R
from train.policy import Policy

ap = argparse.ArgumentParser()
ap.add_argument("--ckpt", required=True)
ap.add_argument("--cfg", default="cfg/tuned.json")
ap.add_argument("--n", type=int, default=4096)
ap.add_argument("--dmin", type=float, default=1.5)
ap.add_argument("--dmax", type=float, default=3.0)
args = ap.parse_args()
dev = "cuda" if torch.cuda.is_available() else "cpu"
p = load(args.cfg) if args.cfg else Params()
ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
pol.load_state_dict(ck["state_dict"])
pol.eval()

torch.manual_seed(0)
e = GapEnv(p, dev)
e._d_min, e._d_max = args.dmin, args.dmax
o = e.reset(args.n, informed_p=0.0, horizon=p.task.horizon)
rel0 = e.s.p - e.p_G
d0 = (rel0 * e.R_G[:, :, 0]).sum(-1)
lat0 = torch.sqrt((rel0 * e.R_G[:, :, 1]).sum(-1) ** 2 + (rel0 * e.R_G[:, :, 2]).sum(-1) ** 2)
bear0 = torch.rad2deg(torch.atan2(lat0, d0))
R0 = quat_to_R(e.s.q)
to_gate = -rel0 / rel0.norm(dim=-1, keepdim=True)
yaw0 = torch.rad2deg(torch.acos((R0[:, :, 0] * to_gate).sum(-1).clamp(-1, 1)))
k_true = e.dr["thrust_gain"] * p.body.mass / e.dr["mass"]
dz0 = (rel0 * e.R_G[:, :, 2]).sum(-1)

cross = torch.full((args.n, 3), float("nan"), device=dev)
with torch.no_grad():
    for k in range(p.task.horizon):
        pp, dprev = e.s.p.clone(), e.d_prev.clone()
        o, c, d, info = e.step(pol(o))
        cr = info["success"] | info["hit"]
        if cr.any():
            dn = e._signed_dist(e.s.p, e.p_G, e.R_G)
            al = (dprev / (dprev - dn).clamp_min(1e-6)).clamp(0, 1)
            pc = pp + al.unsqueeze(-1) * (e.s.p - pp)
            R = quat_to_R(e.s.q)
            eu, ev, _ = e._aperture(pc, e.R_G, R)
            yaw = torch.rad2deg(torch.atan2((R[:, :, 0] * e.R_G[:, :, 1]).sum(-1),
                                            (-R[:, :, 0] * e.R_G[:, :, 0]).sum(-1)))
            cross[cr] = torch.stack([eu * 1e3, ev * 1e3, yaw], -1)[cr]
        if e.done.all():
            break
succ = e.stat["success"] > 0
print(f"{args.ckpt}  band [{args.dmin},{args.dmax}]  n={args.n}  succ {succ.float().mean():.3f}")


def table(name, x, edges):
    print(f"  success vs {name}:")
    for a, b in zip(edges[:-1], edges[1:]):
        m = (x >= a) & (x < b)
        if m.sum() < 20:
            continue
        print(f"    [{a:6.2f},{b:6.2f})  n={int(m.sum()):5d}  succ {succ[m].float().mean():.3f}")


table("start distance d0 (m)", d0, [1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.01])
table("start bearing off-axis (deg)", bear0, [0, 5, 10, 15, 20, 25, 35])
table("start vertical offset dz0 (m)", dz0, [-1.2, -0.6, -0.3, -0.1, 0.1, 0.3, 0.6, 1.2])
table("initial yaw error (deg)", yaw0, [0, 4, 8, 12, 16, 30])
table("true thrust efficiency k", k_true, [0.80, 0.90, 0.97, 1.03, 1.10, 1.25])

f = ~succ & ~torch.isnan(cross[:, 0])
s = succ & ~torch.isnan(cross[:, 0])
for tag, m in (("FAIL", f), ("SUCC", s)):
    if m.sum() == 0:
        continue
    c = cross[m]
    print(f"  {tag} n={int(m.sum())}: e_u {c[:,0].mean():+6.1f}±{c[:,0].std():5.1f}  "
          f"e_v {c[:,1].mean():+6.1f}±{c[:,1].std():5.1f}  yaw {c[:,2].mean():+5.1f}±{c[:,2].std():4.1f}")
if f.sum() > 0:
    c = cross[f]
    lat = (c[:, 0].abs() > 25).float().mean()
    ver = (c[:, 1].abs() > 55).float().mean()
    print(f"  failures with |e_u|>25 mm: {lat:.2f}   |e_v|>55 mm: {ver:.2f}")
