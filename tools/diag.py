"""Break the baseline's outcome down by failure mode.

For every episode record, at the moment of crossing (or the closest approach):
    |e_u|, |e_v|, yaw error to the gate, roll, tilt, margin, speed
so we can see exactly which budget is exhausted.
"""
import sys

sys.path.insert(0, "/home/yang/drone")

import math

import torch

import tools.costcheck as cc
from sim.env import GapEnv
from sim.params import Params
from sim.quad import quat_to_R


def diag(n=256, dmax=3.0, dmin=1.5, horizon=150, seed=0, pol=None, tag=""):
    torch.manual_seed(seed)
    p = Params()
    p.task.horizon = horizon
    e = GapEnv(p, "cpu")
    e._d_max, e._d_min = dmax, dmin
    obs = e.reset(n)
    pol = pol or cc.baseline
    tot = torch.zeros(n)
    rec = {k: torch.full((n,), float("nan")) for k in
           ("eu", "ev", "yaw", "roll", "tilt", "marg", "v", "steps")}
    done_mask = torch.zeros(n, dtype=torch.bool)
    for k in range(horizon):
        a = pol(e, obs, k)
        obs, c, done, _ = e.step(a)
        tot = tot + c
        # record at the first frame where we are within the bar thickness
        d = e._signed_dist(e.s.p, e.p_G, e.R_G)
        near = (d < 0.10) & (~done_mask)
        if near.any():
            eu, ev, mg = e._aperture(e.s.p, e.R_G, quat_to_R(e.s.q))
            R = quat_to_R(e.s.q)
            n_G = e.R_G[:, :, 0]
            u_G = e.R_G[:, :, 1]
            zb = R[:, :, 2]
            # heading error: angle between body x and the gate normal
            xb = R[:, :, 0]
            yaw = torch.rad2deg(torch.acos(
                (xb * -n_G).sum(-1).clamp(-1, 1)))
            roll = torch.rad2deg(torch.asin((zb * u_G).sum(-1).clamp(-1, 1)))
            tilt = torch.rad2deg(torch.acos(zb[:, 2].clamp(-1, 1)))
            v = e.s.v.norm(dim=-1)
            for kk, vv in (("eu", eu), ("ev", ev), ("yaw", yaw), ("roll", roll),
                           ("tilt", tilt), ("marg", mg), ("v", v)):
                rec[kk] = torch.where(near, vv.detach(), rec[kk])
            rec["steps"] = torch.where(near, torch.full_like(tot, float(k)), rec["steps"])
            done_mask = done_mask | near
        if done.all():
            break

    s = e.stat
    nf = float(n)
    succ = s["success"] > 0
    coll = s["collision"] > 0
    miss = s["miss"] > 0
    print(f"=== {tag} n={n} d0=[{dmin},{dmax}] horizon={horizon}")
    print(f"  succ {succ.float().mean():.3f}  coll {coll.float().mean():.3f}"
          f"  miss {miss.float().mean():.3f}  tmo {(~done_mask & ~succ & ~coll & ~miss).float().mean():.3f}")
    print(f"  cost: succ {tot[succ].mean() if succ.any() else float('nan'):7.2f}"
          f"   coll {tot[coll].mean() if coll.any() else float('nan'):7.2f}"
          f"   all {tot.mean():7.2f}")
    for kk in ("marg", "eu", "ev", "yaw", "roll", "tilt", "v", "steps"):
        x = rec[kk]
        ok = torch.isfinite(x)
        if ok.sum() == 0:
            continue
        xv = x[ok]
        unit = 1e3 if kk in ("marg", "eu", "ev") else 1.0
        print(f"  {kk:5s} |.|50%={xv.abs().median()*unit:7.2f}"
              f"  90%={xv.abs().quantile(0.9)*unit:7.2f}"
              f"  max={xv.abs().max()*unit:7.2f}   n={int(ok.sum())}")


if __name__ == "__main__":
    diag(tag="BASELINE", seed=0)
    diag(tag="HOVER", pol=cc.hover, seed=0)
