"""Separate "the concept is right" from "the noise kills it".

o_dot = d(o_b)/dt.  o_b is built from z_est, which is a size-based range
estimate with 5-50% multiplicative noise (sim/camera.py).  Differencing it over
one frame divides by dt=1/30, amplifying that noise 30x.  So the question is
whether o_dot carries velocity information AT ALL once noise is on.

Three conditions, same trajectory, same seed:
    A. perception noise OFF, sim sigma_v=0   -> the pure estimator
    B. perception noise ON,  sim sigma_v=0   -> what the camera actually gives
    C. perception noise ON,  sim sigma_v=0.05-> what training actually saw
"""
from __future__ import annotations

import sys

import numpy as np
import torch

from deploy.obs_state import ObsAssembler
from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy


def run(perc_noise, sigma_v, ckpt="runs/rec192_s1_r7.pt", seed=11, n=128,
        steps=300, alpha=None):
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = 10 ** 6
    p.task.sigma_v = sigma_v
    env = GapEnv(p, "cpu")
    env.perc.noise = perc_noise
    env._d_max, env._d_min = 15.0, 1.5
    obs = env.reset(n, informed_p=0.0)

    ck = torch.load(ckpt, map_location="cpu", weights_only=False)
    pol = Policy(42, ck["hidden"])
    pol.load_state_dict(ck["state_dict"])
    pol.eval()

    asm = [ObsAssembler(dt_ctrl=p.body.dt_ctrl, cam_width=p.cam.width,
                        cam_height=p.cam.height, f=p.cam.f,
                        tilt_deg=p.cam.tilt_deg,
                        max_thrust=p.body.max_thrust, mass=p.body.mass)
           for _ in range(n)]
    g_w = torch.tensor([0.0, 0.0, -1.0]).expand(n, 3)

    def feed():
        f = env.feat
        g_b = torch.einsum("nji,nj->ni", quat_to_R(env.s.q), g_w).numpy()
        w_np, uv_np, nb_np = env.s.w.numpy(), f["uv"].numpy(), f["n_b"].numpy()
        v_np, q_np = f["blob_ok"].numpy(), f["quad_ok"].numpy()
        z_np, asp_np = f["z_est"].numpy(), f["aspect"].numpy()
        kh = env.k_hat.numpy()
        o = np.empty((n, 42), dtype=np.float32)
        for i in range(n):
            o[i] = asm[i].frame(g_b=g_b[i], w=w_np[i], uv=uv_np[i],
                                valid=bool(v_np[i]), quad_ok=bool(q_np[i]),
                                z_est=float(z_np[i]), aspect=float(asp_np[i]),
                                n_b=nb_np[i], k_hat=float(kh[i]))
        return o

    feed()
    ef, vt = [], []
    for k in range(steps):
        with torch.no_grad():
            a = pol(obs)
        an = a.numpy()
        for i in range(n):
            asm[i].push_action(an[i])
        obs, c, done, _ = env.step(a)
        if done.any():
            obs = env.reset_where(done, obs)
            for i in np.where(done.numpy())[0]:
                asm[i].reset()
        o = feed()

        R = quat_to_R(env.s.q)
        v_body = torch.einsum("nji,nj->ni", R, env.s.v).numpy()
        v_rel = -v_body                      # gate is static
        ok = (o[:, 8] > 0.5) & (o[:, 18] < 0.19)   # fresh detection
        if ok.sum():
            ef.append(o[ok, 38:41] - v_rel[ok])
            vt.append(v_rel[ok])
    ef = np.concatenate(ef)
    vt = np.concatenate(vt)
    nrm = np.linalg.norm(ef, axis=1)
    cor = np.corrcoef(ef[:, 0] + vt[:, 0], vt[:, 0])[0, 1]
    return nrm, cor, vt


def main():
    print(f"{'condition':34}{'|err| mean':>12}{'|err| 90%':>11}"
          f"{'corr(vx)':>10}")
    for tag, pn, sv in (
            ("A. noise OFF, sigma_v=0     ", False, 0.0),
            ("B. noise ON,  sigma_v=0     ", True, 0.0),
            ("C. noise ON,  sigma_v=0.05  ", True, 0.05)):
        nrm, cor, vt = run(pn, sv)
        print(f"{tag}{nrm.mean():12.3f}{np.percentile(nrm,90):11.3f}{cor:10.3f}")
    print(f"\ntrue |v| ~ {np.linalg.norm(vt,axis=1).mean():.2f} m/s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
