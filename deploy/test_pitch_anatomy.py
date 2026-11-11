"""What actually kills the 0-degree camera, if it is not "cannot see the gate"?

part B of test_pitch_mechanism showed blob_ok 0.812 (vs 0.888 at 12 deg) yet
success 0.148.  A 9% drop in detection cannot explain that.  So the mechanism
is something else.  Measure it instead of guessing:

  - failure mode split: hit vs timeout
  - where in the approach the detection is LOST (range at first loss)
  - the gate's pixel v while approaching (does it leave the frame?)
  - quad_ok rate in the LAST 0.5 m, where the crossing decision is made

An up-tilt exists so the gate stays in frame as the nose pitches down at
speed.  The hypothesis is that without it the gate drops below the image
BOTTOM during the final shallow approach; but that is a hypothesis, so it is
printed as a measurement.
"""
from __future__ import annotations

import sys

import numpy as np
import torch

from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy

CKPT = "runs/rec192_s1_r7.pt"


def run(true_tilt, seed=98765, n=256, horizon=400, dmin=1.5, dmax=15.0):
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = horizon
    p.cam.tilt_deg = true_tilt
    env = GapEnv(p, "cpu")
    env._d_max, env._d_min = dmax, dmin
    obs = env.reset(n, informed_p=0.0)

    ck = torch.load(CKPT, map_location="cpu", weights_only=False)
    pol = Policy(42, ck["hidden"])
    pol.load_state_dict(ck["state_dict"])
    pol.eval()

    # per-env: range at first detection loss while near the gate
    lost_r = np.full(n, np.nan)
    v_pix, rng_near, near_blob, near_quad = [], [], 0, 0
    n_near = 0

    for k in range(horizon):
        rel = env.p_G - env.s.p
        rng = rel.norm(dim=-1).numpy()
        ok = env.feat["blob_ok"].numpy().astype(bool)
        qok = env.feat["quad_ok"].numpy().astype(bool)
        uv = env.feat["uv"].numpy()

        near = rng < 1.0
        if near.any():
            n_near += int(near.sum())
            near_blob += int((ok & near).sum())
            near_quad += int((qok & near).sum())
            rng_near.append(rng[near])
            v_pix.append(uv[near, 1])

        newly_lost = (~ok) & np.isnan(lost_r) & (rng < 1.5)
        lost_r[newly_lost] = rng[newly_lost]

        with torch.no_grad():
            a = pol(obs)
        obs, c, done, _ = env.step(a)
        if done.any():
            obs = env.reset_where(done, obs)
        if done.all():
            break

    s = env.stat
    succ = float((s["success"] > 0).float().mean())
    hit = float((s["collision"] > 0).float().mean())
    tmo = float((s["timeout"] > 0).float().mean())
    return dict(succ=succ, hit=hit, tmo=tmo, lost_r=lost_r,
                near_blob=near_blob / max(n_near, 1),
                near_quad=near_quad / max(n_near, 1),
                v_pix=np.concatenate(v_pix) if v_pix else np.array([]))


def main():
    print("failure anatomy vs the TRUE mount tilt (self-consistent, full horizon)")
    print("cfg/tuned, TEST_SEED=98765, n=256 per band, fresh start\n")
    print(f"{'tilt':>7}{'succ':>8}{'hit':>8}{'tmo':>8}"
          f"{'blob<1m':>10}{'quad<1m':>10}{'lost@':>9}{'v_px p50':>10}")
    for t in (12.0, 8.0, 4.0, 0.0):
        r = run(t)
        lr = r["lost_r"]
        lr = lr[~np.isnan(lr)]
        lp = f"{np.median(lr):.2f}m" if len(lr) else "  never"
        v50 = np.median(r["v_pix"]) if len(r["v_pix"]) else float("nan")
        print(f"{t:6.1f}°{r['succ']:8.3f}{r['hit']:8.3f}{r['tmo']:8.3f}"
              f"{r['near_blob']:10.3f}{r['near_quad']:10.3f}{lp:>9}"
              f"{v50:10.2f}")
    print("\n'blob<1m' / 'quad<1m': detection rate in the last metre.")
    print("'lost@': median range at which a valid detection first disappears")
    print("        while within 1.5 m (lower = it loses the gate EARLIER).")
    print("'v_px p50': median gate pixel-v within 1 m (+ = below centre).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
