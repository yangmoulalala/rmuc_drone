"""Collect data for the results page: per-round DAgger curves from logs,
held-out band results, and sample trajectories of the best policy vs expert.

    python tools/collect_viz.py --ckpt runs/h192near_r22.pt --out runs/viz_data.json
"""
import argparse
import json
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

from sim.env import GapEnv
from sim.expert import expert_action
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy

ap = argparse.ArgumentParser()
ap.add_argument("--ckpt", default="runs/h192near_r22.pt")
ap.add_argument("--cfg", default="cfg/tuned.json")
ap.add_argument("--out", default="runs/viz_data.json")
ap.add_argument("--ntraj", type=int, default=48)
args = ap.parse_args()
dev = "cuda" if torch.cuda.is_available() else "cpu"

# ---------------------------------------------------------------- curves
CURVES = {
    "宽 96（41 维，旧专家）": ["runs/dg_s0.log", "runs/dg_s1.log", "runs/dg_s2.log"],
    "宽 96（42 维 k_hat）": ["runs/dg_k42_s0.log"],
    "宽 96 + 近门×4": ["runs/dg_k42nw4_s0.log"],
    "宽 192": ["runs/dg_k42h192_s0.log"],
    "宽 192 续训（近门×4 → 近距×3）": ["runs/dg_k42h192_s0.log", "runs/dg_h192ft_s0.log",
                                    "runs/dg_h192near_s0.log"],
    "宽 256 加大": ["runs/dg_h256big_s0.log"],
    "宽 384 + 近门×4": ["runs/dg_h384nw4_s0.log"],
    "复现 种子 1（配方）": ["runs/dg_rec192_s1.log"],
    "复现 种子 2（配方）": ["runs/dg_rec192_s2.log"],
}
pat = re.compile(r"EVAL\(sel\) success=([0-9.]+)")


def read_curve(path):
    if not os.path.exists(path):
        return []
    return [float(m.group(1)) for m in pat.finditer(open(path, errors="ignore").read())]


curves = {}
for name, paths in CURVES.items():
    if name.startswith("宽 192 续训"):
        base = read_curve(paths[0])[:19]                   # rounds 0..18 of h192 (branch point 15)
        base = read_curve(paths[0])[:16]                   # h192 rounds 0..15
        ft = read_curve(paths[1])                          # rounds 16..
        near = read_curve(paths[2])                        # rounds 19..
        ys = base + ft[:3] + near
    elif len(paths) == 1:
        ys = read_curve(paths[0])
    else:
        cs = [read_curve(p) for p in paths]
        n = min(len(c) for c in cs) if cs else 0
        ys = [sum(c[i] for c in cs) / len(cs) for i in range(n)]
    if ys:
        curves[name] = ys

# ---------------------------------------------------------------- trajectories
p = load(args.cfg)
ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
pol.load_state_dict(ck["state_dict"])
pol.eval()


def rollout(fn, n, seed, dmin, dmax):
    torch.manual_seed(seed)
    gen = torch.Generator(device=dev).manual_seed(seed)
    e = GapEnv(p, dev)
    e._d_min, e._d_max = dmin, dmax
    o = e.reset(n, gen=gen, informed_p=0.0, horizon=p.task.horizon)
    pts = [[] for _ in range(n)]
    outcome = ["timeout"] * n
    cross = [None] * n
    with torch.no_grad():
        for k in range(p.task.horizon):
            rel = e.s.p - e.p_G
            x = (rel * e.R_G[:, :, 0]).sum(-1)
            y = (rel * e.R_G[:, :, 1]).sum(-1)
            z = (rel * e.R_G[:, :, 2]).sum(-1)
            v = e.s.v.norm(dim=-1)
            alive = (~e.done).tolist()
            for i in range(n):
                if alive[i]:
                    pts[i].append([round(float(x[i]), 3), round(float(y[i]), 3),
                                   round(float(z[i]), 3), round(float(v[i]), 2)])
            pp, dprev = e.s.p.clone(), e.d_prev.clone()
            o, c, d, info = e.step(fn(e, o))
            cr = info["success"] | info["hit"]
            if cr.any():
                dn = e._signed_dist(e.s.p, e.p_G, e.R_G)
                al = (dprev / (dprev - dn).clamp_min(1e-6)).clamp(0, 1)
                pc = pp + al.unsqueeze(-1) * (e.s.p - pp)
                eu, ev, mg = e._aperture(pc, e.R_G, quat_to_R(e.s.q))
                for i in torch.nonzero(cr).flatten().tolist():
                    outcome[i] = "success" if bool(info["success"][i]) else "collision"
                    cross[i] = [round(float(eu[i]) * 1e3, 1), round(float(ev[i]) * 1e3, 1),
                                round(float(mg[i]) * 1e3, 1)]
            if e.done.all():
                break
    return [dict(pts=pts[i], outcome=outcome[i], cross=cross[i]) for i in range(n)]


traj = {
    "student": rollout(lambda e, o: pol(o), args.ntraj, 98765, 1.5, 15.0),
    "expert": rollout(lambda e, o: expert_action(e), args.ntraj, 98765, 1.5, 15.0),
}
# crossing scatter (more samples, crossing points only)
scat = {}
for tag, fn in (("student", lambda e, o: pol(o)), ("expert", lambda e, o: expert_action(e))):
    rs = rollout(fn, 1024, 4242, 1.5, 15.0)
    scat[tag] = [dict(c=r["cross"], o=r["outcome"]) for r in rs if r["cross"] is not None]
    for r in traj[tag]:
        pass

out = dict(curves=curves, traj=traj, scatter=scat,
           gate=dict(w=p.gate.width, h=p.gate.height),
           body=dict(half_span=p.body.half_span, half_t=p.body.thickness / 2))
with open(args.out, "w") as f:
    json.dump(out, f, ensure_ascii=False, separators=(",", ":"))
print("wrote", args.out, {k: len(v) for k, v in curves.items()},
      "traj", len(traj["student"]), "scatter", {k: len(v) for k, v in scat.items()})
