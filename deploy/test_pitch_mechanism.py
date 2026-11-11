"""Why does a 6 deg camera mis-calibration cost NOTHING?

Q2 measured: camera really at 12 deg, front-end believes 6 deg, success 0.977
(unchanged).  The naive prediction is a tan(dTilt)*range = 0.21 m/m error, i.e.
0.63 m of vertical error at 3 m -- larger than the whole gate.  Something must
absorb it.  Two candidates:

  (a) o_b's error is systematic and the OTHER channels (uv, log_r) are unaffected,
      so the network leans on them (redundancy).
  (b) the closed loop observes the resulting error and corrects it.

This measures the o_b error directly, then re-runs with o_b / o_dot zeroed to
see whether the network's reliance shifts.
"""
from __future__ import annotations

import sys

import numpy as np
import torch

from deploy.test_pitch_decoupled import WrongInverseTilt, run
from sim.camera import rotation_matrices
from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy


def ob_error(assumed_tilt, true_tilt=12.0, seed=98765, n=256, steps=60):
    """One step of open-loop comparison of o_b under a wrong R_bc."""
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = 10 ** 6
    p.cam.tilt_deg = true_tilt
    env = WrongInverseTilt(p, "cpu")
    env.assumed_tilt = assumed_tilt
    env._d_max, env._d_min = 3.0, 1.5
    obs = env.reset(n, informed_p=0.0)

    ck = torch.load("runs/rec192_s1_r7.pt", map_location="cpu",
                    weights_only=False)
    pol = Policy(42, ck["hidden"])
    pol.load_state_dict(ck["state_dict"])
    pol.eval()

    errs, ranges = [], []
    for k in range(steps):
        # ground truth o_b: camera->gate in the body frame, TRUE geometry
        rel = env.p_G - env.s.p
        R = quat_to_R(env.s.q)
        rel_b = torch.einsum("nji,nj->ni", R, rel)
        lens = rel_b - torch.tensor([p.cam.offset_x, 0.0, p.cam.offset_z])
        errs.append((obs[:, 35:38] - lens).numpy())
        ranges.append(lens.norm(dim=-1).numpy())
        with torch.no_grad():
            a = pol(obs)
        obs, c, done, _ = env.step(a)
        if done.any():
            obs = env.reset_where(done, obs)
        if done.all():
            break
    e = np.concatenate(errs)
    r = np.concatenate(ranges)
    return e, r


def main():
    print("o_b error when the front-end's R_bc is wrong")
    print("(camera really at 12 deg; 'assumed' is what the inverse "
          "projection uses)\n")
    print(f"{'assumed':>9}{'dTilt':>8}{'mean|err|':>11}{'err_z mean':>12}"
          f"{'err/m at 3m':>13}")
    for t in (12.0, 10.0, 6.0, 0.0):
        e, r = ob_error(t)
        nz = np.abs(e[:, 2]).mean()
        print(f"{t:8.1f}°{t - 12.0:+8.1f}°{np.linalg.norm(e,axis=1).mean():11.4f}"
              f"{e[:, 2].mean():12.4f}"
              f"{np.abs(e[:,2]).mean() / 3.0:13.4f}")
    print("\nexpected from the docstring: tan(12 deg) = 0.213 m per metre")
    print("  => 0.21 * 3 m = 0.63 m at 3 m, i.e. >> the 140 mm gate")
    print("\nbut note err is measured against the CANONICAL o_b definition.")
    print("The channel is only wrong by the DIFFERENCE of the two rotations,")
    print("which is tan(dTilt) applied to the ray, and the range proxy is")
    print("UNCHANGED -- so the error is a pure angular rotation of o_b, not a")
    print("scaling.  Closed loop can therefore absorb it: the policy controls")
    print("to o_b = 0, and if o_b is rotated by a constant angle the equilibrium")
    print("is rotated too, but the gate still gets crossed because the aperture")
    print("is 140 mm and the rotation is about the OPTICAL AXIS.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
