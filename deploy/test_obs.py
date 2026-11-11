"""Verify deploy/obs_state.py reproduces sim/env.py's observation assembly.

The policy weights are trivial to port; the 42-vector is not.  It carries
history: uv_prev, a 4-deep action queue, the o_dot low-pass, the age counter,
ZOH of uv/log_r on dropped frames.  Get any one wrong and the network silently
sees inputs it never saw in training -- no crash, no warning, just a crash into
the gate frame.

    python -m deploy.test_obs [--ckpt runs/rec192_s1_r7.pt] [--n 64] [--steps 120]
"""
from __future__ import annotations

import argparse
import sys

import numpy as np
import torch

from deploy.obs_state import OBS_DIM, ObsAssembler
from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy

NAMES = (["g_b[0]", "g_b[1]", "g_b[2]", "w[0]", "w[1]", "w[2]", "uv[0]", "uv[1]",
          "valid", "log_r", "aspect", "n_b[0]", "n_b[1]", "n_b[2]", "mode",
          "uv_prev[0]", "uv_prev[1]", "dlogr", "age"]
         + [f"a_hist[{i}]" for i in range(16)]
         + ["o_b[0]", "o_b[1]", "o_b[2]", "o_dot[0]", "o_dot[1]", "o_dot[2]",
            "k_hat-1"])


def to_np(t):
    return t.detach().cpu().numpy().astype(np.float64)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", default="runs/rec192_s1_r7.pt")
    ap.add_argument("--n", type=int, default=64)
    ap.add_argument("--steps", type=int, default=120)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    torch.manual_seed(args.seed)
    p = load("cfg/tuned.json")
    p.task.horizon = 10 ** 6
    p.task.sigma_v = 0.0   # test the deterministic path; deployment supplies real VIO error
    env = GapEnv(p, "cpu")
    env._d_max, env._d_min = 15.0, 1.5

    ck = torch.load(args.ckpt, map_location="cpu", weights_only=False)
    pol = Policy(42, ck["hidden"])
    pol.load_state_dict(ck["state_dict"])
    pol.eval()

    n = args.n
    obs = env.reset(n, informed_p=0.0)

    asm = [ObsAssembler(dt_ctrl=p.body.dt_ctrl,
                        cam_width=p.cam.width, cam_height=p.cam.height,
                        f=p.cam.f, tilt_deg=p.cam.tilt_deg,
                        max_thrust=p.body.max_thrust, mass=p.body.mass)
           for _ in range(n)]

    g_w = torch.tensor([0.0, 0.0, -1.0]).expand(n, 3)
    worst, worst_ch, worst_step = 0.0, -1, -1
    checked = 0
    mismatch_by_ch = np.zeros(OBS_DIM)

    def check(obs_sim, k):
        nonlocal worst, worst_ch, worst_step, checked
        mine = np.stack([a.last for a in asm])
        sim = to_np(obs_sim)
        d = np.abs(mine - sim)
        mismatch_by_ch[:] = np.maximum(mismatch_by_ch, d.max(axis=0))
        if d.max() > worst:
            worst = float(d.max())
            worst_ch = int(d.argmax() % OBS_DIM)
            worst_step = k
        checked += 1

    # obs(0) comes out of reset(); the assembler was just constructed.
    for i in range(n):
        f = env.feat
        g_b = to_np(torch.einsum("nji,nj->ni", quat_to_R(env.s.q), g_w))
        asm[i].frame(g_b=g_b[i], w=to_np(env.s.w)[i],
                     uv=to_np(f["uv"])[i], valid=bool(to_np(f["blob_ok"])[i]),
                     quad_ok=bool(to_np(f["quad_ok"])[i]),
                     z_est=float(to_np(f["z_est"])[i]),
                     aspect=float(to_np(f["aspect"])[i]),
                     n_b=to_np(f["n_b"])[i],
                     k_hat=float(to_np(env.k_hat)[i]))
    check(obs, 0)

    for k in range(1, args.steps):
        with torch.no_grad():
            a = pol(obs)
        a_np = to_np(a)
        for i in range(n):
            asm[i].push_action(a_np[i])

        obs, cost, done, info = env.step(a)

        f = env.feat
        g_b = to_np(torch.einsum("nji,nj->ni", quat_to_R(env.s.q), g_w))
        w_np = to_np(env.s.w)
        uv_np, nb_np = to_np(f["uv"]), to_np(f["n_b"])
        v_np, q_np = to_np(f["blob_ok"]), to_np(f["quad_ok"])
        z_np, asp_np = to_np(f["z_est"]), to_np(f["aspect"])
        kh = to_np(env.k_hat)
        for i in range(n):
            asm[i].frame(g_b=g_b[i], w=w_np[i], uv=uv_np[i],
                         valid=bool(v_np[i]), quad_ok=bool(q_np[i]),
                         z_est=float(z_np[i]), aspect=float(asp_np[i]),
                         n_b=nb_np[i], k_hat=float(kh[i]))

        if done.any():
            dm = done.cpu().numpy()
            obs = env.reset_where(done, obs)
            f = env.feat
            g_b = to_np(torch.einsum("nji,nj->ni", quat_to_R(env.s.q), g_w))
            w_np = to_np(env.s.w)
            uv_np, nb_np = to_np(f["uv"]), to_np(f["n_b"])
            v_np, q_np = to_np(f["blob_ok"]), to_np(f["quad_ok"])
            z_np, asp_np = to_np(f["z_est"]), to_np(f["aspect"])
            kh = to_np(env.k_hat)
            for i in np.where(dm)[0]:
                asm[i].reset()
                asm[i].frame(g_b=g_b[i], w=w_np[i], uv=uv_np[i],
                             valid=bool(v_np[i]), quad_ok=bool(q_np[i]),
                             z_est=float(z_np[i]), aspect=float(asp_np[i]),
                             n_b=nb_np[i], k_hat=float(kh[i]))

        check(obs, k)

    print(f"obs assembly: n={n} steps={args.steps} compared={checked} "
          f"({checked * n} vectors)")
    print(f"  max |diff| = {worst:.3e}   (channel {worst_ch} "
          f"= {NAMES[worst_ch] if 0 <= worst_ch < len(NAMES) else '?'}, "
          f"step {worst_step})")
    bad = [NAMES[i] for i in range(OBS_DIM) if mismatch_by_ch[i] > 2e-4]
    if bad:
        print(f"  channels off by >1e-5: {bad}")
    ok = worst < 2e-4
    print(f"  {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
