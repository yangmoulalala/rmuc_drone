"""At the gate plane: is the miss a BIAS or a SPREAD?

The two need opposite fixes, and the absolute-value summary in tools/diag.py
cannot distinguish them:

  * SPREAD (zero-mean, wide): the policy is imprecise.  Fix = more precision,
    more training signal on the terminal cost.
  * BIAS (offset mean, narrow): the policy aims at the wrong point.  No amount
    of extra training fixes that; the target itself is wrong.

Reports signed e_u / e_v at the crossing, split by outcome, with mean (bias)
and std (spread), plus the correlation between them and the attitude at the
crossing (a yaw error and a lateral offset are geometrically coupled: the
footprint widens with yaw, so the same position can pass or fail).

    python tools/bias.py --ckpt runs/ft_seg2/last.pt --dmax 11 --dmin 6
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from sim.quad import quat_to_R                 # noqa: E402
from train.policy import Policy                # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", type=str, default="runs/ft_seg2/last.pt")
    ap.add_argument("--n", type=int, default=512)
    ap.add_argument("--dmin", type=float, default=6.0)
    ap.add_argument("--dmax", type=float, default=11.0)
    ap.add_argument("--horizon", type=int, default=300)
    args = ap.parse_args()

    p = Params()
    p.task.horizon = args.horizon
    e = GapEnv(p, "cpu")
    e._d_max, e._d_min = args.dmax, args.dmin
    pol = Policy(hidden=96)
    pol.load_state_dict(torch.load(args.ckpt, map_location="cpu",
                                   weights_only=False)["state_dict"])
    pol.eval()

    torch.manual_seed(0)
    obs = e.reset(args.n)
    n = args.n
    rec = {k: torch.full((n,), float("nan")) for k in ("eu", "ev", "marg", "yaw", "roll")}
    seen = torch.zeros(n, dtype=torch.bool)

    with torch.no_grad():
        for _ in range(args.horizon):
            obs, c, done, _ = e.step(pol(obs))
            # sample just before the plane, where the outcome is still undecided
            d = e._signed_dist(e.s.p, e.p_G, e.R_G)
            near = (d < 0.08) & (d > 0.0) & (~seen)
            if near.any():
                R = quat_to_R(e.s.q)
                eu, ev, mg = e._aperture(e.s.p, e.R_G, R)
                n_G = e.R_G[:, :, 0]
                yaw = torch.rad2deg(torch.acos(
                    (R[:, :, 0] * -n_G).sum(-1).clamp(-1, 1)))
                roll = torch.rad2deg(torch.asin(
                    (R[:, :, 2] * e.R_G[:, :, 1]).sum(-1).clamp(-1, 1)))
                for k, v in (("eu", eu), ("ev", ev), ("marg", mg),
                             ("yaw", yaw), ("roll", roll)):
                    rec[k] = torch.where(near, v.detach(), rec[k])
                seen = seen | near
            if done.all():
                break

    s = e.stat
    succ = s["success"] > 0
    coll = s["collision"] > 0
    ok = torch.isfinite(rec["eu"])

    def stat(mask, name):
        m = mask & ok
        if m.sum() < 3:
            print(f"  {name:10s} n={int(m.sum())}  (too few)")
            return
        eu = rec["eu"][m] * 1e3
        ev = rec["ev"][m] * 1e3
        mg = rec["marg"][m] * 1e3
        print(f"  {name:10s} n={int(m.sum()):4d}"
              f"   e_u mean {eu.mean():+7.2f} std {eu.std():6.2f} mm"
              f"   e_v mean {ev.mean():+7.2f} std {ev.std():6.2f} mm")
        print(f"  {'':10s}      margin mean {mg.mean():+7.2f}"
              f"  frac<0 {(mg < 0).float().mean():.2f}"
              f"   yaw {rec['yaw'][m].mean():5.1f}deg"
              f"   roll {rec['roll'][m].mean():5.1f}deg")

    print(f"=== {args.ckpt}  d0=[{args.dmin},{args.dmax}]  n={args.n}")
    print(f"  succ {succ.float().mean():.3f}  coll {coll.float().mean():.3f}")
    stat(torch.ones(n, dtype=torch.bool), "ALL")
    stat(succ, "SUCCESS")
    stat(coll, "COLLISION")

    # how much of the spread is explained by yaw?  margin ~ W/2 - |e_u| - ext(yaw)
    m = ok & (torch.isfinite(rec["marg"]))
    if m.sum() > 10:
        x = torch.stack([rec["eu"][m] * 1e3, rec["yaw"][m],
                         rec["roll"][m], torch.ones(int(m.sum()))], 1)
        y = rec["marg"][m] * 1e3
        coef = torch.linalg.lstsq(x, y.unsqueeze(-1)).solution.squeeze(-1)
        pred = x @ coef
        r2 = 1 - ((y - pred) ** 2).sum() / ((y - y.mean()) ** 2).sum()
        print(f"\n  margin = {coef[0]:+.3f}*e_u_mm {coef[1]:+.3f}*yaw"
              f" {coef[2]:+.3f}*roll {coef[3]:+.2f}    R^2={r2:.3f}")


if __name__ == "__main__":
    main()
