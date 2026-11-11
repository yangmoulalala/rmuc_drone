"""Does the policy need the aircraft velocity as an INPUT?

Answer, empirically.  The claim under test:
    o_dot (obs 38-40) is d(o_b)/dt where o_b is the gate->aircraft vector in
    the BODY frame.  The gate is STATIC, so o_dot IS the aircraft velocity,
    obtained by differencing two camera frames plus the IMU attitude.  No VIO,
    no optical flow, no external state estimator is needed.

This script measures:
  1. how well o_dot recovers the true body-frame velocity
  2. the rotational artefact (o_b is expressed in the body frame, so a rotating
     body sees the vector move even when it is stationary)
  3. what an unfiltered difference would give (is alpha=0.4 essential?)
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


def main(ckpt="runs/rec192_s1_r7.pt", seed=11, n=256, steps=400):
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = 10 ** 6
    p.task.sigma_v = 0.0            # measure the RAW estimator, no added noise
    env = GapEnv(p, "cpu")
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

    # unfiltered difference, for comparison
    prev_ob = np.zeros((n, 3))
    raw_dot = np.zeros((n, 3))
    have_prev = np.zeros(n, dtype=bool)

    def feed(update_raw=False):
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
        if update_raw:
            nonlocal_prev = prev_ob
            ob = o[:, 35:38].copy()
            raw_dot = np.where(have_prev[:, None],
                               (ob - nonlocal_prev) / p.body.dt_ctrl, 0.0)
            prev_ob[:] = ob
            have_prev[:] = True
            return o, raw_dot
        return o, None

    obs_np, _ = feed()
    err_f, err_r = [], []
    v_true_list = []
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
            have_prev[done.numpy()] = False

        o_np, raw = feed(update_raw=True)

        # ground truth: gate-relative velocity in the BODY frame.  The gate is
        # static, so v_rel = -v_aircraft.
        R = quat_to_R(env.s.q)
        v_w = env.s.v
        v_body = torch.einsum("nji,nj->ni", R, v_w).numpy()
        v_rel_body = -v_body

        filt = o_np[:, 38:41]
        # only score frames where a detection was actually available
        ok = (o_np[:, 8] > 0.5) & have_prev
        if ok.sum() == 0:
            continue
        err_f.append(filt[ok] - v_rel_body[ok])
        err_r.append(raw[ok] - v_rel_body[ok])
        v_true_list.append(v_rel_body[ok])

    ef = np.concatenate(err_f)
    er = np.concatenate(err_r)
    vt = np.concatenate(v_true_list)
    print(f"samples: {len(ef)}  (n={n}, {steps} steps, all detections valid)")
    print(f"\n=== does o_dot recover the aircraft velocity? ===")
    print(f"true body-frame speed: mean {np.linalg.norm(vt,axis=1).mean():.3f} "
          f"m/s, 90% {np.percentile(np.linalg.norm(vt,axis=1),90):.3f} m/s")
    for tag, e in (("filtered (alpha=0.4)", ef), ("raw 1-frame diff  ", er)):
        nrm = np.linalg.norm(e, axis=1)
        print(f"  {tag}:  |err| mean {nrm.mean():.4f}  "
              f"90% {np.percentile(nrm,90):.4f}  max {nrm.max():.3f} m/s")
    cor = np.corrcoef(ef[:, 0], vt[:, 0])[0, 1]
    print(f"  correlation of filtered o_dot[0] with true v_rel[0]: {cor:.4f}")
    print(f"  (x component = closing rate, the one that matters most)")
    return ef, vt


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
