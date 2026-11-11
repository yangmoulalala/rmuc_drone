"""Camera pitch: two DIFFERENT questions, measured separately.

Q1 (recalibrated): the camera is really mounted at T, and the front-end's
    inverse-projection R_bc is recalibrated to T too.  Only the PHYSICS changes
    (where the gate lands in the image, how much vertical FOV is left when the
    nose pitches down).  Policy weights untouched.

Q2 (mis-calibrated): the camera is at 12 deg, but the front-end BELIEVES it is
    at T.  o_b is then built with the wrong rotation, adding a systematic
    tan(dTilt) * range error -- 0.21 m per metre at 12 deg.  This is what
    happens when you eyeball the mount angle or the bracket flexes.

Both are closed-loop, fresh start, full horizon, cfg/tuned.
"""
from __future__ import annotations

import sys

import torch

from sim.camera import rotation_matrices
from sim.env import GapEnv
from sim.params import load
from train.policy import Policy

BANDS = ((1.5, 3.0, 150), (3.0, 6.0, 220), (6.0, 11.0, 300), (11.0, 15.0, 400))


class WrongInverseTilt(GapEnv):
    """Real camera at cam.tilt_deg; the front-end's INVERSE projection (used for
    obs 35-40) uses `assumed_tilt` instead.  Projection is untouched."""

    assumed_tilt = 12.0

    def _obs(self):
        real = self.perc.R_bc
        self.perc.R_bc = rotation_matrices(self.assumed_tilt, self.device,
                                           self.dtype)
        try:
            return super()._obs()
        finally:
            self.perc.R_bc = real


def run(true_tilt=12.0, assumed_tilt=None, seed=98765, n=256,
        dmin=1.5, dmax=15.0, horizon=400, ckpt="runs/rec192_s1_r7.pt"):
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = horizon
    p.cam.tilt_deg = true_tilt
    if assumed_tilt is None:
        env = GapEnv(p, "cpu")                 # self-consistent (Q1)
    else:
        env = WrongInverseTilt(p, "cpu")        # Q2
        env.assumed_tilt = assumed_tilt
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
    return float((env.stat["success"] > 0).float().mean())


def main():
    print("Q1: camera really at T, front-end recalibrated to T (self-consistent)")
    print("    -> only the physics changes\n")
    print(f"{'true=assumed':>14}{'success':>10}{'delta':>9}")
    base = run(12.0)
    for t in (12.0, 10.0, 8.0, 6.0, 4.0, 15.0, 18.0, 20.0, 0.0):
        s = run(t)
        print(f"{t:13.1f}°{s:10.3f}{s - base:+9.3f}")

    print("\nQ2: camera really at 12°, front-end BELIEVES T (mis-calibrated)")
    print("    -> o_b gains a systematic tan(dTilt)*range error\n")
    print(f"{'assumed':>14}{'dTilt':>8}{'success':>10}{'delta':>9}")
    for t in (12.0, 11.0, 10.0, 8.0, 14.0, 16.0, 6.0):
        s = run(12.0, assumed_tilt=t)
        print(f"{t:13.1f}°{t - 12.0:+8.1f}°{s:10.3f}{s - base:+9.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
