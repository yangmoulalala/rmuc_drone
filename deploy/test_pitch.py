"""How sensitive is the policy to a WRONG camera pitch?

The mount tilt enters the observation in three places:
  1. R_bc, used to turn the pixel ray into a body-frame direction (obs 35-40)
  2. uv / log_r / aspect, which are measured in the CAMERA frame (obs 6-10)
  3. g_b, because attitude is body-frame (obs 0-2)

So a 12 deg assumption on a 8 deg mount is a systematic model error, not noise.
This measures the closed-loop success rate vs. the TRUE mount tilt, with the
policy always believing 12 deg.  It answers: how accurately must the pitch be
measured/known before the policy degrades?
"""
from __future__ import annotations

import sys

import numpy as np
import torch

from sim.env import GapEnv
from sim.params import load
from train.policy import Policy

BANDS = ((1.5, 3.0, 150), (3.0, 6.0, 220), (6.0, 11.0, 300), (11.0, 15.0, 400))


def run(true_tilt, seed=98765, n=256, dmin=1.5, dmax=15.0, horizon=400,
        ckpt="runs/rec192_s1_r7.pt"):
    """Simulate a vehicle whose camera is really mounted at `true_tilt`; the
    policy is unchanged (it was trained with 12 deg and gets a 12 deg R_bc via
    the front-end's own inverse projection)."""
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = horizon
    p.cam.tilt_deg = true_tilt          # the REAL mount
    env = GapEnv(p, "cpu")
    env._d_max, env._d_min = dmax, dmin
    obs = env.reset(n, informed_p=0.0)

    ck = torch.load(ckpt, map_location="cpu", weights_only=False)
    pol = Policy(42, ck["hidden"])
    pol.load_state_dict(ck["state_dict"])
    pol.eval()

    for k in range(horizon):
        with torch.no_grad():
            a = pol(obs)
        obs, c, done, _ = env.step(a)
        if done.all():
            break
    s = env.stat
    return float((s["success"] > 0).float().mean())


def main():
    # NOTE: this only rotates the CAMERA.  The policy's R_bc is part of the
    # front-end (deploy/obs_state.py), so a mount error means the front-end uses
    # the wrong R_bc.  We emulate that by leaving the policy untouched while the
    # simulator's camera moves -- i.e. the front-end would report numbers that
    # are wrong for the assumed geometry.
    print("closed-loop success vs TRUE camera pitch (policy assumes 12 deg)")
    print("cfg/tuned, TEST_SEED, n=256, full horizon\n")
    print(f"{'true tilt':>10}{'success':>10}{'delta vs 12':>13}")
    base = None
    for t in (12.0, 10.0, 8.0, 6.0, 15.0, 18.0, 0.0):
        s = run(t)
        if base is None:
            base = s
        print(f"{t:9.1f}°{s:10.3f}{s - base:+13.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
