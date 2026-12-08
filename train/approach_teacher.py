"""Alternative privileged labels that do not demand the hidden gate heading.

The teacher still reads true position/velocity and thrust efficiency for
translation. Only its reference frame changes: fly along the initial
horizontal centre ray instead of turning to the unobserved gate normal.
The environment's actual gate frame and collision test are never changed.
"""
import torch

from sim.expert import expert_action
from sim.quad import quat_to_R


class RayApproachTeacher:
    def __init__(self, env):
        normal = (env.s.p-env.p_G).clone()
        normal[:, 2] = 0
        normal = normal/normal.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        up = torch.zeros_like(normal)
        up[:, 2] = 1
        lateral = torch.linalg.cross(up, normal, dim=-1)
        self.frame = torch.stack((normal, lateral, up), -1)

    def __call__(self, env):
        actual = env.R_G
        try:
            env.R_G = self.frame
            return expert_action(env)
        finally:
            env.R_G = actual


class ContinuousImpactTeacher:
    """Privileged ray-aligned teacher for continuous piston-strike impacts.

    Cycles between APPROACH (pure pursuit into the armor centre) and RETREAT
    (bounded nose-up snap-back to standoff distance with a slight downward
    vertical offset so the 14 deg up-tilted camera retains visual lock).
    """
    def __init__(self, env):
        normal = (env.s.p - env.p_G).clone()
        normal[:, 2] = 0
        normal = normal / normal.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        up = torch.zeros_like(normal)
        up[:, 2] = 1
        lateral = torch.linalg.cross(up, normal, dim=-1)
        self.frame = torch.stack((normal, lateral, up), -1)
        n = env.s.p.shape[0]
        dev, dt = env.s.p.device, env.s.p.dtype
        self.phase = torch.zeros(n, dtype=torch.bool, device=dev)  # False=approach, True=retreat
        self.retreat_t = torch.zeros(n, dtype=dt, device=dev)

    def __call__(self, env):
        p = env.p
        b, t = p.body, p.task
        R = quat_to_R(env.s.q)
        n_G = self.frame[:, :, 0]
        u_G = self.frame[:, :, 1]
        v_G = self.frame[:, :, 2]

        rel = env.s.p - env.p_G
        d = (rel * n_G).sum(-1)
        x_u = (rel * u_G).sum(-1)
        x_v = (rel * v_G).sum(-1)
        v = env.s.v
        v_u = (v * u_G).sum(-1)
        v_v = (v * v_G).sum(-1)
        v_f = -(v * n_G).sum(-1)

        just_hit = getattr(env, 'just_impacted', torch.zeros_like(self.phase))
        enter_retreat = just_hit & (~self.phase)
        self.phase = self.phase | enter_retreat
        self.retreat_t = torch.where(enter_retreat, torch.zeros_like(self.retreat_t), self.retreat_t)
        self.retreat_t = torch.where(self.phase, self.retreat_t + b.dt_ctrl, torch.zeros_like(self.retreat_t))

        ready = (
            ((d >= t.retreat_dist - 0.08) & (x_u.abs() < 0.16) & (x_v.abs() < 0.20) & (self.retreat_t >= 0.25))
            | ((d >= t.retreat_dist + 0.12) & (self.retreat_t >= 0.20))
            | (self.retreat_t >= 2.0)
        )
        self.phase = self.phase & (~ready)

        # APPROACH / STRIKE acceleration matched to onboard FLIGHT_SAFETY_CONTINUOUS_STRIKE
        # (<= 18 deg total tilt, <= 2.2 rad/s roll/pitch, <= 1.4 rad/s yaw -> zero safety clipping)
        v_f_app = torch.full_like(d, min(t.v_work, 1.70))
        tgo = (d - b.half_span).clamp_min(0.05) / v_f_app
        v_u_app = (-x_u / tgo).clamp(-1.8, 1.8)
        v_v_app = (-x_v / tgo).clamp(-1.8, 1.8)
        a_u_app = ((v_u_app - v_u) / 0.22).clamp(-2.8, 2.8)
        a_v_app = ((v_v_app - v_v) / 0.22).clamp(-3.5, 3.5)
        a_f_app = ((v_f_app - v_f) / 0.24).clamp(-2.5, 3.0)
        # Bound total horizontal acceleration to <= 3.1 m/s^2 (~17.5 deg tilt) so the
        # 20 deg onboard safety cone never clips or distorts lateral corrections.
        a_h_app = torch.hypot(a_u_app, a_f_app).clamp_min(1e-6)
        h_scale = (3.1 / a_h_app).clamp_max(1.0)
        a_u_app = a_u_app * h_scale
        a_f_app = a_f_app * h_scale

        # RETREAT acceleration (bounded nose-up pitch + downward offset for continuous FoV lock)
        v_f_ret = ((d - t.retreat_dist) / 0.35).clamp(-t.retreat_speed, 0.30)
        v_u_ret = (-x_u / 0.35).clamp(-1.4, 1.4)
        v_v_ret = ((t.retreat_z_offset - x_v) / 0.35).clamp(-1.2, 1.2)
        a_u_ret = ((v_u_ret - v_u) / 0.24).clamp(-2.4, 2.4)
        a_v_ret = ((v_v_ret - v_v) / 0.24).clamp(-3.0, 3.0)
        a_f_ret = ((v_f_ret - v_f) / 0.24).clamp(-2.2, 3.0)

        a_u = torch.where(self.phase, a_u_ret, a_u_app)
        a_v = torch.where(self.phase, a_v_ret, a_v_app)
        a_f = torch.where(self.phase, a_f_ret, a_f_app)

        a_des = a_u.unsqueeze(-1) * u_G + a_v.unsqueeze(-1) * v_G + a_f.unsqueeze(-1) * (-n_G)
        f_des = torch.stack([torch.zeros_like(d), torch.zeros_like(d),
                             torch.full_like(d, 9.81)], -1) + a_des
        fn = f_des.norm(dim=-1).clamp_min(1e-3)
        zb = f_des / fn.unsqueeze(-1)

        # Actively point nose horizontally toward the target centre (prevents uv[0] drift)
        to_tgt = env.p_G - env.s.p
        to_tgt_h = torch.stack((to_tgt[:, 0], to_tgt[:, 1], torch.zeros_like(to_tgt[:, 2])), -1)
        to_tgt_n = to_tgt_h.norm(dim=-1, keepdim=True)
        aim = torch.where(to_tgt_n > 0.25, to_tgt_h / to_tgt_n.clamp_min(1e-6), -n_G)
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
        w_cmd = -(8.0 / 2.0) * w_err - 0.35 * env.s.w
        # Match onboard FLIGHT_SAFETY_CONTINUOUS_STRIKE rate envelope
        w_cmd = torch.stack((
            w_cmd[:, 0].clamp(-2.2, 2.2),
            w_cmd[:, 1].clamp(-2.2, 2.2),
            w_cmd[:, 2].clamp(-1.4, 1.4),
        ), -1)

        k = getattr(env, "k_hat", None)
        k = torch.ones_like(fn) if k is None else k.clamp(0.7, 1.4)
        T = (fn * b.mass * (zb * R[:, :, 2]).sum(-1).clamp_min(0.2) / k).clamp(0.0, b.max_thrust)
        return torch.stack([T / b.max_thrust * 2 - 1,
                            *(w_cmd / b.max_rate).unbind(-1)], -1).clamp(-1, 1)


@torch.no_grad()
def renormalize_policy(pol, x):
    """Improve feature scaling while preserving the represented function."""
    mean, std = x.mean(0), x.std(0).clamp_min(.05)
    weight = pol.net[0].weight
    pol.net[0].bias.add_(weight @ ((mean-pol.obs_mean)/pol.obs_std))
    weight.mul_(std/pol.obs_std)
    pol.obs_mean.copy_(mean)
    pol.obs_std.copy_(std)
