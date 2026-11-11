"""Isolate WHERE the deploy path differs from PyTorch.

Two questions, answered separately:
  A. Does numpy forward == torch forward on identical observations?
     (if no -> the exported weights / arithmetic are wrong)
  B. Does ObsAssembler == env._obs() on identical trajectories?
     (deploy/test_obs.py answers this; repeated here at higher n)

If both are exact, a closed-loop difference can only be trajectory divergence
from float32 rounding -- a chaotic system amplifies 1e-7 differences, and the
only meaningful statement is "same distribution", checked with n large enough.

    python -m deploy.test_exact
"""
from __future__ import annotations

import sys

import numpy as np
import torch

from deploy.obs_state import ObsAssembler
from deploy.test_closed_loop import NpPolicy
from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy


def main(ckpt="runs/rec192_s1_r7.pt", seed=98765):
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = 10 ** 6
    p.task.sigma_v = 0.0
    n = 256
    env = GapEnv(p, "cpu")
    env._d_max, env._d_min = 15.0, 1.5
    obs = env.reset(n, informed_p=0.0)

    ck = torch.load(ckpt, map_location="cpu", weights_only=False)
    tpol = Policy(42, ck["hidden"])
    tpol.load_state_dict(ck["state_dict"])
    tpol.eval()
    npol = NpPolicy(ckpt)

    # ---------- A. forward pass on identical inputs --------------------
    g = torch.Generator().manual_seed(7)
    x = torch.randn(5000, 42, generator=g) * torch.tensor(
        [3.5, 0.5, 0.25, 0.3, 0.1, 0.1] + [0.3] * 13 + [0.25] * 16
        + [3.5, 0.7, 1.2, 5.4, 2.5, 3.4, 0.08])
    with torch.no_grad():
        y_t = tpol(x).numpy()
    y_n = npol(x.numpy())
    dA = np.abs(y_t - y_n)
    print(f"A. numpy forward vs torch forward, n={len(x)}")
    print(f"   max|dA| = {dA.max():.3e}   mean = {dA.mean():.3e}")

    # ---------- B. observation assembly --------------------------------
    asm = [ObsAssembler(dt_ctrl=p.body.dt_ctrl, cam_width=p.cam.width,
                        cam_height=p.cam.height, f=p.cam.f,
                        tilt_deg=p.cam.tilt_deg,
                        max_thrust=p.body.max_thrust, mass=p.body.mass)
           for _ in range(n)]
    g_w = torch.tensor([0.0, 0.0, -1.0]).expand(n, 3)
    worst, worst_ch = 0.0, -1
    steps = 200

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
    for k in range(steps):
        mine = np.stack([a.last for a in asm])
        d = np.abs(mine - obs.numpy())
        if d.max() > worst:
            worst = float(d.max())
            worst_ch = int(d.argmax() % 42)
        with torch.no_grad():
            a = tpol(obs)
        an = a.numpy()
        for i in range(n):
            asm[i].push_action(an[i])
        obs, c, done, _ = env.step(a)
        if done.any():
            obs = env.reset_where(done, obs)
            for i in np.where(done.numpy())[0]:
                asm[i].reset()
        feed()

    print(f"\nB. ObsAssembler vs env._obs(), n={n} x {steps} steps "
          f"({n * steps} vectors)")
    print(f"   max|diff| = {worst:.3e}  (channel {worst_ch})")
    ok = dA.max() < 1e-5 and worst < 2e-4
    print(f"\n{'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
