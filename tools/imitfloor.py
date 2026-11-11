"""How well can the 42-dim observation predict the expert's action, per distance?

    python tools/imitfloor.py --ckpt runs/x/last.pt [--cfg cfg/tuned.json]

Rolls out the STUDENT (its own state distribution, as DAgger trains on),
labels each state with the expert, and reports the student's action error
by distance-to-gate band, plus the closed-loop crossing error.  If the error
near the gate is large compared with far away, the near field is where
imitation is failing (data, capacity, or missing information).
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

from sim.env import GapEnv
from sim.expert import expert_action
from sim.params import Params, load
from train.policy import Policy

ap = argparse.ArgumentParser()
ap.add_argument("--ckpt", required=True)
ap.add_argument("--cfg", default="cfg/tuned.json")
ap.add_argument("--n", type=int, default=1024)
args = ap.parse_args()
dev = "cuda" if torch.cuda.is_available() else "cpu"
p = load(args.cfg) if args.cfg else Params()
ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
pol.load_state_dict(ck["state_dict"])
pol.eval()

edges = [0.0, 0.3, 0.6, 1.0, 1.5, 3.0, 6.0, 16.0]
sq = torch.zeros(len(edges) - 1, 4, device=dev)
cnt = torch.zeros(len(edges) - 1, device=dev)
torch.manual_seed(0)
e = GapEnv(p, dev)
o = e.reset(args.n, informed_p=0.0, horizon=p.task.horizon)
with torch.no_grad():
    for k in range(p.task.horizon):
        alive = ~e.done
        a = pol(o)
        ae = expert_action(e)
        d = e._signed_dist(e.s.p, e.p_G, e.R_G)
        for i in range(len(edges) - 1):
            m = alive & (d >= edges[i]) & (d < edges[i + 1])
            if m.any():
                sq[i] += ((a - ae)[m] ** 2).sum(0)
                cnt[i] += m.sum()
        o, *_ = e.step(a)
        if e.done.all():
            break
print(f"student {args.ckpt}: succ {e.stat['success'].mean():.3f}")
print("dist band     n      rmse  T      wx     wy     wz")
for i in range(len(edges) - 1):
    if cnt[i] == 0:
        continue
    r = (sq[i] / cnt[i]).sqrt()
    print(f"{edges[i]:4.1f}-{edges[i+1]:4.1f} m {int(cnt[i]):7d}   "
          + "  ".join(f"{v:.3f}" for v in r.tolist()))
