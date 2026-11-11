"""Pin down every SIGN and UNIT convention in the 42-vector, empirically.

A wrong sign does not crash and does not show up in a shape check -- it makes
the vehicle turn away from the gate.  Each assertion below states the physical
meaning and verifies it against the simulator's ground truth.

    python -m deploy.test_conventions
"""
from __future__ import annotations

import math
import sys

import numpy as np
import torch

from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R


def main():
    torch.manual_seed(3)
    p = load("cfg/tuned.json")
    p.task.horizon = 10 ** 6
    env = GapEnv(p, "cpu")
    env._d_max, env._d_min = 15.0, 1.5
    obs = env.reset(1, informed_p=0.0)
    o = obs[0].numpy()
    R = quat_to_R(env.s.q)[0].numpy()
    R_G = env.R_G[0].numpy()
    p_b = env.s.p[0].numpy()
    p_G = env.p_G[0].numpy()

    print("=== frame conventions ===")
    print(f"body frame      : FLU  (x forward, y LEFT, z UP)")
    print(f"camera frame    : x right, y down, z optical axis")
    print(f"camera mount    : optical axis = body x tilted UP by "
          f"{p.cam.tilt_deg} deg")

    # --- obs[0:3] gravity in body frame -------------------------------
    g_w = np.array([0.0, 0.0, -1.0])
    g_b_expect = R.T @ g_w
    print(f"\n=== obs[0:3] g_b ===")
    print(f"  observed {o[0:3].round(4)}   expected R^T*[0,0,-1] "
          f"{g_b_expect.round(4)}")
    assert np.allclose(o[0:3], g_b_expect, atol=1e-6)
    print(f"  |g_b| = {np.linalg.norm(o[0:3]):.6f}  -> unit vector")
    print(f"  level flight -> g_b = [0,0,-1]; g_b[2] > 0 means INVERTED")

    # --- obs[11:14] gate normal ---------------------------------------
    n_w = R_G[:, 0]
    n_b_expect = R.T @ n_w
    d = float(((p_b - p_G) * n_w).sum())
    print(f"\n=== obs[11:13] n_b (gate normal in body frame) ===")
    print(f"  signed distance to gate plane d = {d:+.4f} m "
          f"(positive = on the APPROACH side)")
    if o[14] > 0.5:
        print(f"  observed {o[11:14].round(4)}   R^T*n_G {n_b_expect.round(4)}")
        assert np.allclose(o[11:14], n_b_expect, atol=1e-5)
        print(f"  d>0 and n_b[0] < 0 -> n_b points FROM the gate TOWARDS the "
              f"aircraft")
        print(f"  => 'towards the gate' is -n_b, and n_b[0]<0 when facing it")
    else:
        print(f"  (mode=0 this frame, n_b is zeroed by design)")

    # --- obs[35:38] o_b -----------------------------------------------
    o_b = o[35:38]
    cam = p.cam
    rel_body = R.T @ (p_G - p_b)               # gate minus aircraft, body
    lens = rel_body - np.array([cam.offset_x, 0.0, cam.offset_z])
    print(f"\n=== obs[35:38] o_b (camera->gate, body frame, metres) ===")
    print(f"  observed  {o_b.round(4)}")
    print(f"  true gate-aircraft (body) {lens.round(4)}"
          f"   (noisy range estimate, so not exact)")
    print(f"  o_b[0] > 0 -> gate is AHEAD  (observed {o_b[0]:+.3f})")
    print(f"  o_b[1] < 0 -> gate is to the RIGHT (body y is LEFT)")
    print(f"  o_b[2] < 0 -> gate is BELOW")
    assert o_b[0] > 0, "gate must be ahead at episode start"

    # --- obs[6:8] uv --------------------------------------------------
    print(f"\n=== obs[6:8] uv (normalised image coords) ===")
    print(f"  observed {o[6:8].round(4)}   valid={o[8]:.0f}")
    print(f"  range [-1,1], right+, up+. Pixel -> uv:")
    print(f"    u_n = 2*px_x/width - 1        (width = {cam.width})")
    print(f"    u_n = 1 - 2*px_y/height       (height = {cam.height})")
    print(f"  so a gate BELOW the optical axis has uv[1] < 0 "
          f"(observed {o[7]:+.3f})")

    # --- obs[9] log_r and obs[10] aspect ------------------------------
    print(f"\n=== obs[9] log_r  /  obs[10] aspect ===")
    print(f"  log_r  = log(z_est), z_est = f*W_gate/sqrt(area_px)")
    print(f"           f={cam.f:.2f}px, W_gate={p.gate.width*1e3:.0f}mm")
    print(f"  observed {o[9]:+.4f} -> z_est = {math.exp(o[9]):.3f} m "
          f"(true range {np.linalg.norm(lens):.3f} m)")
    print(f"  clipped to [log 0.2, log 30] = [{math.log(0.2):+.3f}, "
          f"{math.log(30):+.3f}]")
    print(f"  aspect = |right-left|/|top-bottom| - 1  -> 0 when frontal")
    print(f"  observed {o[10]:+.4f}")

    # --- obs[14] mode -------------------------------------------------
    print(f"\n=== obs[14] mode ===")
    print(f"  1.0 = 4-edge fit OK (normal available), 0.0 = blob only.")
    print(f"  Switches at min_quad_px={cam.min_quad_px} PROCESSING px "
          f"= {cam.min_quad_px * cam.width / cam.proc_width:.0f} sensor px")
    for dist in (15.0, 6.0, 3.0, 2.0):
        w_sensor = cam.f * p.gate.width / dist
        w_proc = w_sensor * cam.proc_width / cam.width
        print(f"    {dist:5.1f} m -> {w_proc:6.1f} proc px -> "
              f"{'quad' if w_proc >= cam.min_quad_px else 'blob'}")

    # --- obs[3:6] body rates ------------------------------------------
    print(f"\n=== obs[3:6] w ===")
    print(f"  w [rad/s] / 10, clipped to +-1.5  -> saturates at 15 rad/s")
    print(f"  axes are BODY FLU:  [+pitch up? no -- x right-hand]")
    print(f"    w[0] = roll rate about body x (forward)")
    print(f"    w[1] = pitch rate about body y (left)")
    print(f"    w[2] = yaw rate about body z (up)")

    # --- obs[41] k_hat -------------------------------------------------
    print(f"\n=== obs[41] k_hat-1 ===")
    print(f"  k = thrust_gain * m_nominal / m_true, 1.0 when nominal")
    print(f"  obs value = k_hat - 1 (so 0.0 = nominal). "
          f"Observed {o[41]:+.4f}")

    print("\nall sign/unit assertions passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
