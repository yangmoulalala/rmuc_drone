"""Exact accounting of what o_dot (obs 38-40) actually contains.

o_b is the camera->gate vector expressed in the BODY frame.  Two things change
it over one frame:
    1. the aircraft moves w.r.t. the (static) gate        -> -v_body
    2. the BODY FRAME itself rotates                      -> -w_body x o_b

    d/dt(o_b) = -v_body - w_body x o_b

Term 2 is the "rotational masquerade": a stationary, yawing aircraft sees o_b
swing around, which a naive differencing scheme reports as velocity.  Term 2 is
exactly recoverable from the IMU, because w_body is measured.  So the deployable
estimator is

    v_body ~= -( o_dot + w_body x o_b )

i.e. NO VIO / optical flow / external state estimator is required -- only the
gyro, which the vehicle already has.  This script verifies that identity and
measures the residual after correction.

    python -m deploy.test_velocity_exact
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
        steps=300):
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
    res = {k: [] for k in ("raw", "corrected", "analytic", "true", "oxr")}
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
        w_b = env.s.w.numpy()
        ob = o[:, 35:38].astype(np.float64)
        od = o[:, 38:41].astype(np.float64)
        corr = np.cross(w_b, ob)              # the rotational masquerade term

        ok = (o[:, 8] > 0.5) & (o[:, 18] < 0.19)
        if ok.sum():
            res["raw"].append(od[ok] + v_body[ok])
            res["corrected"].append((od[ok] + corr[ok]) + v_body[ok])
            res["true"].append(v_body[ok])
            res["oxr"].append(corr[ok])
    return {k: np.concatenate(v) for k, v in res.items() if v}


def main():
    print("residual after adding the term, vs ground truth body velocity\n")
    print(f"{'condition':30}{'term2 |w x o_b|':>17}{'resid raw':>12}"
          f"{'resid +w x o_b':>17}")
    for tag, pn, sv in (
            ("noise OFF, sigma_v=0", False, 0.0),
            ("noise ON,  sigma_v=0", True, 0.0),
            ("noise ON,  sigma_v=.05", True, 0.05)):
        r = run(pn, sv)
        def nz(a):
            return np.linalg.norm(a, axis=1)
        print(f"{tag:30}{nz(r['oxr']).mean():17.3f}"
              f"{nz(r['raw']).mean():12.3f}{nz(r['corrected']).mean():17.3f}")
    print(f"\ntrue body speed: "
          f"{np.linalg.norm(r['true'],axis=1).mean():.3f} m/s")
    print("\n'resid +w x o_b' is the deployable velocity estimate's error.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
