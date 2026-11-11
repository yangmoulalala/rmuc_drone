import sys

sys.path.insert(0, "/home/yang/drone")

import torch

import tools.costcheck as cc
from sim.env import GapEnv
from sim.params import Params
from sim.quad import quat_to_R

torch.manual_seed(3)
p = Params()
p.task.horizon = 150
e = GapEnv(p, "cpu")
e._d_max, e._d_min = 2.4, 2.4
obs = e.reset(1)
print("d0", e.d_prev.tolist())
print("p0", e.s.p.tolist())
for k in range(60):
    a = cc.baseline(e, obs, k)
    obs, c, done, _ = e.step(a)
    d = e._signed_dist(e.s.p, e.p_G, e.R_G)
    eu, ev, mg = e._aperture(e.s.p, e.R_G, quat_to_R(e.s.q))
    R = quat_to_R(e.s.q)
    tilt = torch.rad2deg(torch.acos(R[0, 2, 2].clamp(-1, 1)))
    vf = (-(e.s.v * e.R_G[:, :, 0]).sum(-1))
    if k % 4 == 0 or done.any():
        print(f"{k:3d} d={d[0]:6.3f} eu={eu[0]*1e3:8.1f} ev={ev[0]*1e3:8.1f} "
              f"vf={vf[0]:6.2f} tilt={tilt:5.1f} a={[round(float(x),2) for x in a[0]]} "
              f"c={float(c[0]):7.2f} done={bool(done[0])}")
    if done.any():
        break
