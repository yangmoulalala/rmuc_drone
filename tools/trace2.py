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

for k in range(60):
    # recompute the commanded quantities exactly as the baseline does
    R = quat_to_R(e.s.q)
    n_G, u_G, v_G = e.R_G[:, :, 0], e.R_G[:, :, 1], e.R_G[:, :, 2]
    rel = e.s.p - e.p_G
    d = (rel * n_G).sum(-1)
    x_u = (rel * u_G).sum(-1)
    v_u = (e.s.v * u_G).sum(-1)
    v_f = -(e.s.v * n_G).sum(-1)
    v_f_des = (d * 1.4).clamp(0.45, 3.2)
    tgo = d.clamp_min(0.05) / v_f_des
    a_u_cmd = ((x_u / tgo).clamp(-2, 2) * -1 - v_u) / 0.18
    a_u_cmd = a_u_cmd.clamp(-8, 8)

    a = cc.baseline(e, obs, k)
    obs, c, done, _ = e.step(a)

    R2 = quat_to_R(e.s.q)
    tilt = torch.rad2deg(torch.acos(R2[0, 2, 2].clamp(-1, 1)))
    # the horizontal accel the ACTUAL attitude can produce along u_G
    a_u_act = 9.81 * (R2[0, :, 2] * u_G[0]).sum()
    # how much of that is available: body z projected on u_G, times thrust accel
    if k >= 20 and k % 5 == 0 or done.any():
        print(f"{k:3d} d={d[0]:5.3f} x_u={x_u[0]*1e3:7.1f} v_u={v_u[0]:6.2f} "
              f"a_cmd={a_u_cmd[0]:6.2f} a_act={a_u_act:6.2f} tilt={tilt:5.1f} done={bool(done[0])}")
    if done.any():
        break
