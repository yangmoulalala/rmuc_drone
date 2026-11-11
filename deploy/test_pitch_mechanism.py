"""Why a wrong camera pitch is harmless, while a wrong MOUNT ANGLE is not.

These are two different failure modes and they must not be confused.

A. MIS-CALIBRATION (camera really at 12 deg, front-end BELIEVES 6 deg)
   Measured: success 0.977, i.e. free.  The reason is NOT "rotation about the
   optical axis" (an earlier claim of mine, which was wrong).  The actual
   algebra:  the front-end computes

       o_b_hat = z_est * R_assumed @ ray_c ,   ray_c = R_true^T @ v_hat_b

   so   o_b_hat = (z_est / |v_b|) * (R_assumed R_true^T) v_b = s * (R_d v_b)

   R_d = R_assumed R_true^T is a pure rotation by dTilt about the BODY Y axis
   (R_bc's columns y_cb, z_cb rotate in the body x-z plane; x_cb is constant).
   Therefore o_b_hat is the TRUE vector, rotated by dTilt, and rescaled by
   s = z_est/|v_b| which is a range proxy, NOT a gain error.

   A pure rotation of the bearing is an ANGULAR error.  Its lateral miss is

       miss = |v_b| * sin(dTilt)

   which goes to ZERO as the aircraft reaches the gate.  The approach PATH is
   tilted by dTilt; the ENDPOINT is unchanged.  For a convergence task that is
   nearly free, which is exactly what was measured (0.977 at dTilt=6 deg).

B. TRUE MOUNT CHANGE (camera really at 6 deg, front-end recalibrated to 6 deg)
   Measured: success 0.840, and 0.055 at 0 deg.  Nothing is inconsistent here;
   what changed is WHAT THE CAMERA CAN SEE.  An up-tilt exists so that as the
   nose pitches down at speed the gate stays in the upper part of the frame.
   Remove it and the gate leaves the top of the vertical FOV, so the detector
   loses the gate exactly during the fast approach.
   asymmetric: over-tilt (18-20 deg) is mild, under-tilt is catastrophic.

This script measures both claims instead of asserting them:

  part A  angle between o_b and the true camera->gate vector, vs range.
          If the story is right this is FLAT at dTilt for every range.
  part B  fraction of frames with a usable detection, vs the TRUE mount tilt.
          If the story is right this collapses as the tilt goes to 0.

    python -m deploy.test_pitch_mechanism
"""
from __future__ import annotations

import sys

import numpy as np
import torch

from deploy.test_pitch_decoupled import WrongInverseTilt
from sim.camera import rotation_matrices
from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy

CKPT = "runs/rec192_s1_r7.pt"


def _policy():
    ck = torch.load(CKPT, map_location="cpu", weights_only=False)
    pol = Policy(42, ck["hidden"])
    pol.load_state_dict(ck["state_dict"])
    pol.eval()
    return pol


def true_ob(env, p):
    """Camera -> gate, in the body frame, TRUE geometry (no assumption)."""
    rel = env.p_G - env.s.p
    R = quat_to_R(env.s.q)
    rel_b = torch.einsum("nji,nj->ni", R, rel)
    cam = torch.tensor([p.cam.offset_x, 0.0, p.cam.offset_z],
                       dtype=rel_b.dtype)
    return rel_b - cam


def part_a(true_tilt=12.0, assumed_tilt=6.0, seed=98765, n=256, steps=120):
    """Angle error introduced by a wrong inverse-projection R_bc, vs range."""
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = 10 ** 6
    p.cam.tilt_deg = true_tilt
    env = WrongInverseTilt(p, "cpu")
    env.assumed_tilt = assumed_tilt
    env._d_max, env._d_min = 15.0, 1.5
    obs = env.reset(n, informed_p=0.0)
    pol = _policy()

    ang, rng = [], []
    for k in range(steps):
        gt = true_ob(env, p)
        ob = obs[:, 35:38]
        # angle between the reported vector and the truth
        cosd = (ob * gt).sum(-1) / (ob.norm(dim=-1) * gt.norm(dim=-1) + 1e-9)
        ang.append(torch.acos(cosd.clamp(-1.0, 1.0)).numpy())
        rng.append(gt.norm(dim=-1).numpy())
        with torch.no_grad():
            a = pol(obs)
        obs, c, done, _ = env.step(a)
        if done.any():
            obs = env.reset_where(done, obs)
        if done.all():
            break
    ang = np.concatenate(ang)
    rng = np.concatenate(rng)

    print(f"part A: angle between o_b and the true bearing "
          f"(true {true_tilt:.0f} deg, assumed {assumed_tilt:.0f} deg)")
    print(f"  predicted by the geometry: |dTilt| = "
          f"{abs(true_tilt - assumed_tilt):.1f} deg, flat in range\n")
    print(f"  {'range bin':>14}{'n':>8}{'angle deg':>12}{'lateral miss':>14}")
    edges = [0.0, 0.5, 1.0, 2.0, 3.0, 5.0, 8.0, 16.0]
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (rng >= lo) & (rng < hi)
        if m.sum() < 50:
            continue
        am = np.degrees(np.median(ang[m]))
        miss = np.median(rng[m]) * np.sin(np.radians(am))
        print(f"  {f'{lo:.1f}-{hi:.1f} m':>14}{m.sum():8d}{am:12.2f}"
              f"{miss:12.3f} m")
    print("  => flat angle, and the resulting miss shrinks with range:")
    print("     the endpoint is correct, only the approach path tilts.\n")
    return ang, rng


def part_b(seed=98765, n=256, horizon=400):
    """Detection availability vs the TRUE mount tilt (self-consistent setup)."""
    print("part B: can the camera still SEE the gate? "
          "(front-end recalibrated, only physics changes)")
    print(f"  {'true tilt':>10}{'blob_ok':>10}{'quad_ok':>10}{'success':>10}")
    for t in (12.0, 15.0, 18.0, 10.0, 8.0, 6.0, 0.0):
        torch.manual_seed(seed)
        p = load("cfg/tuned.json")
        p.task.horizon = horizon
        p.cam.tilt_deg = t
        env = GapEnv(p, "cpu")
        env._d_max, env._d_min = 15.0, 1.5
        obs = env.reset(n, informed_p=0.0)
        pol = _policy()

        blob_n = quad_n = tot = 0
        for k in range(horizon):
            blob_n += int(env.feat["blob_ok"].sum())
            quad_n += int(env.feat["quad_ok"].sum())
            tot += n
            with torch.no_grad():
                a = pol(obs)
            obs, c, done, _ = env.step(a)
            if done.any():
                obs = env.reset_where(done, obs)
            if done.all():
                break
        succ = float((env.stat["success"] > 0).float().mean())
        print(f"  {t:9.1f}°{blob_n / tot:10.3f}{quad_n / tot:10.3f}"
              f"{succ:10.3f}")
    print("  => 0 deg is not a calibration issue, it is a VISIBILITY collapse.\n")
    return 0


def main():
    part_a()
    part_b()
    print("summary")
    print("  - mis-calibrated tilt: bearing rotates by dTilt, miss ~ range*sin(dTilt),")
    print("    so the gate is still crossed.  +/-6 deg costs nothing (measured).")
    print("  - wrong PHYSICAL tilt: the gate leaves the vertical FOV, detection")
    print("    collapses, success collapses.  THIS is the number that must be")
    print("    measured on the real airframe, not the calibration.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
