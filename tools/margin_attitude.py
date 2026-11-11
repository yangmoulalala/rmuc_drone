"""Margins as a function of the attitude the policy actually flies.

Two questions the design doc answers wrongly:
  1. "yaw is unconstrained" -- it fits, but the MARGIN is not constant in yaw.
  2. does a tilted body help (ZJU's trick)?  Only transiently: at a straight
     line the thrust vector must equal gravity, so body-z must be vertical and
     the only free attitude DOF is yaw.
"""
import math
import sys

sys.path.insert(0, "/home/yang/drone")

import numpy as np                        # noqa: E402

from sim.params import Params            # noqa: E402
from tools.tiltcheck import R_zyx, margins   # noqa: E402


def worst_roll_pitch(p):
    best = None
    for roll in np.arange(-90, 91, 2.5):
        for pitch in np.arange(-90, 91, 2.5):
            R = R_zyx(0.0, math.radians(pitch), math.radians(roll))
            mu, mv = margins(R, p)
            w = min(mu, mv)
            if best is None or w > best[0]:
                best = (w, roll, pitch, mu, mv)
    return best


def main():
    p = Params()
    print("== free roll+pitch, yaw aligned  (an ATTITUDE-only optimum) ==")
    w, roll, pitch, mu, mv = worst_roll_pitch(p)
    print(f"  best worst-margin {w*1e3:+.2f} mm at roll={roll:+.1f} deg "
          f"pitch={pitch:+.1f} deg   (mu={mu*1e3:+.2f}, mv={mv*1e3:+.2f})")
    print("  -> but holding that attitude needs lateral accel "
          f"{9.81*math.tan(math.radians(max(abs(roll), abs(pitch)))):.1f} m/s^2")

    print("\n== the number that matters: margin vs YAW ERROR (level) ==")
    print("  yaw   margin_u   margin_v   worst")
    for yaw in (0, 2, 4, 6, 8, 10, 12, 15, 20, 25, 30, 45):
        R = R_zyx(math.radians(yaw), 0, 0)
        mu, mv = margins(R, p)
        print(f"{yaw:5d}  {mu*1e3:+9.2f}  {mv*1e3:+9.2f}  {min(mu,mv)*1e3:+8.2f}")

    print("\n== margin vs NOSE-DOWN PITCH (level, yaw 0) ==")
    print(" pitch   margin_u   margin_v   worst")
    for pit in (0, 2, 4, 6, 8, 10, 12, 15, 20):
        R = R_zyx(0.0, math.radians(pit), 0.0)
        mu, mv = margins(R, p)
        print(f"{pit:5d}  {mu*1e3:+9.2f}  {mv*1e3:+9.2f}  {min(mu,mv)*1e3:+8.2f}")

    print("\n== margin vs ROLL (level yaw 0).  Roll is the killer: ==")
    print(" roll    margin_u   margin_v   worst")
    for r in (0, 2, 4, 6, 8, 10, 12, 15):
        R = R_zyx(0.0, 0.0, math.radians(r))
        mu, mv = margins(R, p)
        print(f"{r:5d}  {mu*1e3:+9.2f}  {mv*1e3:+9.2f}  {min(mu,mv)*1e3:+8.2f}")

    # combined worst case actually observed in evaluation: yaw 10, roll 8
    print("\n== observed policy attitude at crossing (yaw~10, roll~8) ==")
    for yaw, r in ((0, 0), (10, 0), (0, 8), (10, 8), (10, 15), (15, 20)):
        R = R_zyx(math.radians(yaw), 0.0, math.radians(r))
        mu, mv = margins(R, p)
        print(f"  yaw {yaw:2d} roll {r:2d} -> worst margin {min(mu,mv)*1e3:+7.2f} mm")


if __name__ == "__main__":
    main()
