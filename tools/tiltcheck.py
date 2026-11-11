"""Does tilting the body ever BUY margin?

ZJU's narrow-gap trick: "the quadrotor must adjust its attitude to leverage a
momentary tilted attitude and its asymmetric body geometry to traverse the
plane".  For their 250 mm / 820 g aircraft rolling 80 deg turns the projected
width into the body thickness.

Our footprint is 4 prop discs, so the question is quantitative: sweep roll and
yaw and evaluate the exact support function

    h(d) = a(|d.xb| + |d.yb|) + r*sqrt(1-(d.zb)^2) + (t/2)|d.zb|

along the gate's u and v axes.  Print the min over attitude of the WORST of the
two margins, so "level, yaw-aligned" can be compared against tilted flight.
"""
import math
import sys

sys.path.insert(0, "/home/yang/drone")

import numpy as np                        # noqa: E402

from sim.params import Params            # noqa: E402


def R_zyx(yaw, pitch, roll):
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx          # columns = body axes in world


def support(d, R, a, r, ht):
    xb, yb, zb = R[:, 0], R[:, 1], R[:, 2]
    dx, dy, dz = abs(d @ xb), abs(d @ yb), abs(d @ zb)
    return a * (dx + dy) + r * math.sqrt(max(1.0 - dz * dz, 0.0)) + ht * dz


def margins(R, p):
    a = p.body.arm
    r = p.body.prop_r
    ht = p.body.thickness / 2
    u = np.array([0.0, 1.0, 0.0])     # gate u (horizontal)
    v = np.array([0.0, 0.0, 1.0])     # gate v (vertical)
    mu = p.gate.width / 2 - support(u, R, a, r, ht)
    mv = p.gate.height / 2 - support(v, R, a, r, ht)
    return mu, mv


def main():
    p = Params()
    n = int(p.gate.width / 2 * 1e3)

    print("half-gate = %.1f mm; level horizontal margin = %.2f mm, vertical = %.2f mm"
          % (n, *[x * 1e3 for x in margins(R_zyx(0, 0, 0), p)]))

    print("\n== roll sweep, yaw aligned with the gate normal (yaw=0) ==")
    print(" roll  pitch   span_mm   margin_u    margin_v   worst")
    best = None
    for roll in range(0, 181, 15):
        for pitch in (0, 15, 30, 45, 60):
            R = R_zyx(0.0, math.radians(pitch), math.radians(roll))
            mu, mv = margins(R, p)
            w = min(mu, mv)
            span = 2 * (n - mu * 1e3)
            print(f"{roll:5d} {pitch:5d}  {span:8.2f}  {mu*1e3:+9.2f}  {mv*1e3:+9.2f}"
                  f"  {w*1e3:+8.2f}")
            if best is None or w > best[0]:
                best = (w, roll, pitch, mu, mv)
    print(f"\nbest roll/pitch for the WORST margin: roll={best[1]} pitch={best[2]}"
          f" -> margin_u={best[3]*1e3:+.2f} mm  margin_v={best[4]*1e3:+.2f} mm")

    # yaw freedom at the best roll
    print("\n== yaw sweep at roll=0, pitch=0 (is yaw really free?) ==")
    for yaw in range(0, 91, 10):
        R = R_zyx(math.radians(yaw), 0, 0)
        mu, mv = margins(R, p)
        print(f" yaw {yaw:3d}  margin_u {mu*1e3:+8.2f} mm   margin_v {mv*1e3:+8.2f} mm"
              f"   worst {min(mu,mv)*1e3:+8.2f} mm")


if __name__ == "__main__":
    main()
