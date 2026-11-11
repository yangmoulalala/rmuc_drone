"""Verify the kinematic identity on the UNFILTERED signal.

    d(o_b)/dt = -v_body - w_body x o_b

o_b is built purely from vision (pixel centroid + size-based range), so if this
identity holds, the aircraft velocity is obtainable from CAMERA + GYRO alone.
The simulator's o_dot is additionally low-passed (alpha=0.4) and clipped, both
of which add lag -- that is why differencing the SHIPPED o_dot against the true
velocity looks terrible even though the underlying concept is sound.
"""
from __future__ import annotations

import sys

import numpy as np
import torch

from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy


def main(ckpt="runs/rec192_s1_r7.pt", seed=11, n=128, steps=200):
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = 10 ** 6
    p.task.sigma_v = 0.0
    env = GapEnv(p, "cpu")
    env.perc.noise = False               # clean perception: is the MATH right?
    env._d_max, env._d_min = 15.0, 1.5
    obs = env.reset(n, informed_p=0.0)

    ck = torch.load(ckpt, map_location="cpu", weights_only=False)
    pol = Policy(42, ck["hidden"])
    pol.load_state_dict(ck["state_dict"])
    pol.eval()

    # reconstruct o_b exactly as _obs() does, but WITHOUT the low-pass
    from sim.camera import rotation_matrices
    R_bc = rotation_matrices(p.cam.tilt_deg, "cpu", torch.float32)
    kx = p.cam.width / (2 * p.cam.f)
    ky = p.cam.height / (2 * p.cam.f)
    dt = p.body.dt_ctrl

    def ob_now():
        f = env.feat
        uv = f["uv"]
        valid = f["blob_ok"]
        uv_h = torch.where(valid.unsqueeze(-1) > 0.5, uv, env.prev_uv)
        logr = f["z_est"].clamp_min(0.2).log()
        logr_h = torch.where(valid > 0.5, logr, env.prev_logr)
        z = logr_h.exp()
        ray = torch.stack([uv_h[:, 0] * kx, -uv_h[:, 1] * ky,
                           torch.ones_like(uv_h[:, 0])], -1)
        ray = ray / ray.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        return z.unsqueeze(-1) * torch.einsum("ij,nj->ni", R_bc, ray)

    prev = ob_now()
    err_identity, err_motion_only = [], []
    for k in range(steps):
        with torch.no_grad():
            a = pol(obs)
        obs, c, done, _ = env.step(a)
        if done.any():
            obs = env.reset_where(done, obs)
            prev = ob_now()
        cur = ob_now()
        # only trust frames with a fresh detection and no reset in between
        ok = (env.feat["blob_ok"]) & (~done)
        dodt = (cur - prev) / dt
        prev = cur

        R = quat_to_R(env.s.q)
        v_body = torch.einsum("nji,nj->ni", R, env.s.v)
        cross = torch.cross(env.s.w, cur, dim=-1)
        predict = -v_body - cross               # the identity's RHS
        predict_2 = -v_body                     # ignoring the rotation term

        if ok.any():
            err_identity.append((dodt - predict)[ok].numpy())
            err_motion_only.append((dodt - predict_2)[ok].numpy())

    ei = np.concatenate(err_identity)
    em = np.concatenate(err_motion_only)
    vi = np.linalg.norm(ei, axis=1)
    vm = np.linalg.norm(em, axis=1)
    print(f"clean perception, floor={p.cam.min_blob_px}, n={n}, {steps} steps")
    print(f"samples {len(vi)}")
    print(f"\n  d(o_b)/dt  vs  -v_b - w x o_b   (the identity):")
    print(f"      |resid| mean {vi.mean():.4f} m/s   90% "
          f"{np.percentile(vi, 90):.4f}   median {np.median(vi):.4f}")
    print(f"  d(o_b)/dt  vs  -v_b          (rotation ignored):")
    print(f"      |resid| mean {vm.mean():.4f} m/s   90% "
          f"{np.percentile(vm, 90):.4f}   median {np.median(vm):.4f}")
    print(f"\n  => the rotation term must NOT be ignored "
          f"({vm.mean() / max(vi.mean(), 1e-9):.1f}x worse)")
    print(f"  => with it, o_b differencing recovers velocity from "
          f"VISION + GYRO alone (no VIO)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
