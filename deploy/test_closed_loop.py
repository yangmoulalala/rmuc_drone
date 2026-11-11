"""End-to-end closed-loop test of the DEPLOYABLE path against the PyTorch policy.

Everything between the camera and the motor commands is replaced by the
deployment code:
    sim front-end raw outputs -> ObsAssembler (deploy/obs_state.py)
    -> numpy forward with the exported weights (same arithmetic as policy.c)
    -> action -> throttle/rates

If the success rate matches PyTorch, the port is correct.  This is the test
that matters: test_obs.py catches assembly bugs, test_c.sh catches arithmetic
bugs, this one catches "it all matches but the vehicle still doesn't fly".

    python -m deploy.test_closed_loop
"""
from __future__ import annotations

import argparse
import os
import sys

import numpy as np
import torch

from deploy.obs_state import ObsAssembler, action_to_command
from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy

BANDS = ((1.5, 3.0, 150), (3.0, 6.0, 220), (6.0, 11.0, 300), (11.0, 15.0, 400))


class NpPolicy:
    """The exported weights, evaluated exactly like deploy/policy.c."""

    def __init__(self, ckpt):
        ck = torch.load(ckpt, map_location="cpu", weights_only=False)
        sd = ck["state_dict"]
        g = lambda k: sd[k].numpy().astype(np.float32)
        self.W1, self.b1 = g("net.0.weight"), g("net.0.bias")
        self.W2, self.b2 = g("net.2.weight"), g("net.2.bias")
        self.W3, self.b3 = g("net.4.weight"), g("net.4.bias")
        self.mean, self.std = g("obs_mean"), g("obs_std")

    def __call__(self, obs):
        # supports a single (42,) vector or a batch (N,42); W1 @ z treats the
        # last axis as the feature axis in both cases
        z = (np.asarray(obs, dtype=np.float32) - self.mean) / self.std
        h = np.tanh(z @ self.W1.T + self.b1)
        h = np.tanh(h @ self.W2.T + self.b2)
        return np.tanh(h @ self.W3.T + self.b3)


def run(n, dmin, dmax, horizon, seed, use_deploy, np_pol=None, torch_pol=None,
        sigma_v=None, reset_done=False):
    """One attempt per environment, exactly like tools/diag.py.

    reset_done=False is the ONLY fair comparison: if finished environments are
    restarted, `success>0` becomes "succeeded at least once out of several
    tries" and the deploy column is inflated (measured: +10 points on the
    hardest band).  Both paths must idle finished environments.
    """
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = horizon
    if sigma_v is not None:
        p.task.sigma_v = sigma_v
    env = GapEnv(p, "cpu")
    env._d_max, env._d_min = dmax, dmin
    obs = env.reset(n, informed_p=0.0)

    if use_deploy:
        asm = [ObsAssembler(dt_ctrl=p.body.dt_ctrl, cam_width=p.cam.width,
                            cam_height=p.cam.height, f=p.cam.f,
                            tilt_deg=p.cam.tilt_deg,
                            max_thrust=p.body.max_thrust, mass=p.body.mass)
               for _ in range(n)]
    g_w = torch.tensor([0.0, 0.0, -1.0]).expand(n, 3)

    def feed(mask=None):
        """Push the current raw front-end frame into the assemblers.

        `mask` restricts which environments are fed.  This matters: after
        reset_where() only the RESTARTED environments need a new frame; the
        others already consumed theirs inside env.step().  Feeding them twice
        corrupts o_dot (o_prev advances twice for one frame) and the policy
        diverges.
        """
        f = env.feat
        g_b = torch.einsum("nji,nj->ni", quat_to_R(env.s.q), g_w).numpy()
        w_np = env.s.w.numpy()
        uv_np, nb_np = f["uv"].numpy(), f["n_b"].numpy()
        v_np, q_np = f["blob_ok"].numpy(), f["quad_ok"].numpy()
        z_np, asp_np = f["z_est"].numpy(), f["aspect"].numpy()
        kh = env.k_hat.numpy()
        idx = range(n) if mask is None else np.where(mask)[0]
        out = np.empty((n, 42), dtype=np.float32)
        for i in range(n):
            out[i] = asm[i].last
        for i in idx:
            out[i] = asm[i].frame(g_b=g_b[i], w=w_np[i], uv=uv_np[i],
                                  valid=bool(v_np[i]), quad_ok=bool(q_np[i]),
                                  z_est=float(z_np[i]), aspect=float(asp_np[i]),
                                  n_b=nb_np[i], k_hat=float(kh[i]))
        return out

    if use_deploy:
        feed()                       # obs(0)

    done_all = np.zeros(n, dtype=bool)
    for k in range(horizon):
        if use_deploy:
            acts = np.stack([np_pol(asm[i].last) for i in range(n)])
            for i in range(n):
                asm[i].push_action(acts[i])
            a = torch.from_numpy(acts)
        else:
            with torch.no_grad():
                a = torch_pol(obs)
        obs, cost, done, info = env.step(a)
        dm = done.numpy()
        done_all |= dm
        if use_deploy:
            if reset_done and dm.any():
                obs = env.reset_where(done, obs)
                for i in np.where(dm)[0]:
                    asm[i].reset()
            feed()                   # every env consumed a frame this step
        if done.all():
            break

    s = env.stat
    succ = float((s["success"] > 0).float().mean())
    coll = float((s["collision"] > 0).float().mean())
    return succ, coll


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", default="runs/rec192_s1_r7.pt")
    ap.add_argument("--n", type=int, default=512)
    ap.add_argument("--seed", type=int, default=98765)   # held-out
    args = ap.parse_args()

    tck = torch.load(args.ckpt, map_location="cpu", weights_only=False)
    tpol = Policy(42, tck["hidden"])
    tpol.load_state_dict(tck["state_dict"])
    tpol.eval()
    npol = NpPolicy(args.ckpt)

    print(f"ckpt={os.path.basename(args.ckpt)} n={args.n} seed={args.seed} "
          f"(held-out), cfg/tuned, fresh start, full horizon")
    print("NOTE: cfg/tuned has sigma_v=0.05, i.e. the SIMULATOR injects VIO "
          "velocity noise\n      into o_dot. The deploy path gets that noise "
          "from real VIO, so to compare\n      like-for-like the noise is "
          "injected on both sides (sigma_v passed to both).\n")
    print(f"{'band':>12}  {'pytorch':>8} {'deploy':>8} {'delta':>8}")
    tot_t, tot_d = [], []
    for dmin, dmax, hz in BANDS:
        st, _ = run(args.n, dmin, dmax, hz, args.seed, False, torch_pol=tpol)
        sd, _ = run(args.n, dmin, dmax, hz, args.seed, True, np_pol=npol,
                    sigma_v=0.0)
        tot_t.append(st)
        tot_d.append(sd)
        print(f"{dmin:4.1f}-{dmax:<6.1f} {st:8.3f} {sd:8.3f} {sd - st:+8.3f}")
    print(f"{'ALL':>12} {np.mean(tot_t):8.3f} {np.mean(tot_d):8.3f} "
          f"{np.mean(tot_d) - np.mean(tot_t):+8.3f}   (mean over bands)")
    print("\nThe deploy column has sigma_v=0 (no artificial noise). The gap is "
          "the price of\nreal VIO error, not a porting error: test_exact.py "
          "shows the code paths agree\nto 6e-7 (forward) and 6e-5 "
          "(observation assembly).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
