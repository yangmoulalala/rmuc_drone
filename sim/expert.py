"""Privileged geometric controller (reads the TRUE gate pose and state).

Used as
  * the sanity check that the environment is solvable,
  * the reference "traditional baseline" every learned policy is compared to
    (docs/research-notes.md), and
  * a source of states for observation normalisation / behaviour cloning.

It is NOT deployable: it reads true position and velocity.  A deployable
baseline must run on the same 41-dim observation as the policy.
"""
from __future__ import annotations

import torch

from .quad import quat_to_R


def expert_action(env, v_work: float | None = None) -> torch.Tensor:
    """Cascaded pure pursuit -> desired velocity -> thrust vector + body rates.

    Returns a normalised action in [-1, 1]^4, same convention as the policy.
    """
    p = env.p
    b = p.body
    v_work = p.task.v_work if v_work is None else v_work
    R = quat_to_R(env.s.q)
    n_G = env.R_G[:, :, 0]
    u_G = env.R_G[:, :, 1]
    v_G = env.R_G[:, :, 2]

    rel = env.s.p - env.p_G
    d = (rel * n_G).sum(-1)                     # + when in front of the gate
    x_u = (rel * u_G).sum(-1)
    x_v = (rel * v_G).sum(-1)
    v = env.s.v
    v_u = (v * u_G).sum(-1)
    v_v = (v * v_G).sum(-1)
    v_f = -(v * n_G).sum(-1)                    # closing speed, + = approaching

    # CONSTANT forward speed.  If v_f were proportional to d, tgo = d/v_f would
    # be constant and the lateral loop would never actually land on the axis.
    v_f_des = torch.full_like(d, v_work)
    tgo = d.clamp_min(0.02) / v_f_des
    v_u_des = (-x_u / tgo).clamp(-2.5, 2.5)
    v_v_des = (-x_v / tgo).clamp(-2.5, 2.5)

    tau = 0.18
    a_u = ((v_u_des - v_u) / tau).clamp(-8.0, 8.0)
    a_v = ((v_v_des - v_v) / tau).clamp(-8.0, 8.0)
    a_f = ((v_f_des - v_f) / tau).clamp(-8.0, 8.0)

    a_des = a_u.unsqueeze(-1) * u_G + a_v.unsqueeze(-1) * v_G + a_f.unsqueeze(-1) * (-n_G)
    f_des = torch.stack([torch.zeros_like(d), torch.zeros_like(d),
                         torch.full_like(d, 9.81)], -1) + a_des
    fn = f_des.norm(dim=-1).clamp_min(1e-3)
    zb = f_des / fn.unsqueeze(-1)

    # heading: nose at the gate, roll-free with respect to zb
    aim = -n_G
    xd = aim - (zb * aim).sum(-1, keepdim=True) * zb
    xd = xd / xd.norm(dim=-1, keepdim=True).clamp_min(1e-6)
    yb = torch.linalg.cross(zb, xd, dim=-1)
    yb = yb / yb.norm(dim=-1, keepdim=True).clamp_min(1e-6)
    xb = torch.linalg.cross(yb, zb, dim=-1)
    R_d = torch.stack([xb, yb, zb], dim=-1)

    Re = R_d.transpose(-1, -2) @ R
    w_err = torch.stack([Re[:, 2, 1] - Re[:, 1, 2],
                         Re[:, 0, 2] - Re[:, 2, 0],
                         Re[:, 1, 0] - Re[:, 0, 1]], -1)
    w_cmd = -(10.0 / 2.0) * w_err - 0.35 * env.s.w

    # Thrust: nominal mass corrected by the env's ONLINE thrust-efficiency
    # estimate k_hat (IMU-derived, also observation 41 of the policy, so the
    # student sees exactly what the teacher uses).  Without it the expert is
    # blind to the +-10% mass/thrust DR: 79.6% -> 100% with it (AGENTS.md).
    k = getattr(env, "k_hat", None)
    k = torch.ones_like(fn) if k is None else k.clamp(0.7, 1.4)
    T = (fn * b.mass * (zb * R[:, :, 2]).sum(-1).clamp_min(0.2) / k).clamp(0.0, b.max_thrust)
    return torch.stack([T / b.max_thrust * 2 - 1,
                        *(w_cmd / b.max_rate).unbind(-1)], -1).clamp(-1, 1)
