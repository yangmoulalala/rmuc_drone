"""Differentiable quadrotor dynamics (batched, torch).

State:
    p (N,3)  position in world
    v (N,3)  velocity in world
    q (N,4)  attitude quaternion body->world  (w,x,y,z)
    w (N,3)  body angular rate      [rad/s]
    T (N,)   actual collective thrust (after first order lag) [N]

Actuation is the same interface the real vehicle uses:
    u = [T_cmd, wx, wy, wz]     (collective thrust + body rate setpoints)
so whatever the policy learns transfers through Betaflight ACRO + MSP RC.
"""
from __future__ import annotations

import torch

G_WORLD = torch.tensor([0.0, 0.0, -9.81])


# --------------------------------------------------------------------------
# quaternion helpers.  q = (w, x, y, z), body -> world
# --------------------------------------------------------------------------
def quat_to_R(q: torch.Tensor) -> torch.Tensor:
    w, x, y, z = q.unbind(-1)
    n = (q * q).sum(-1).clamp_min(1e-9)
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    R = torch.stack(
        [
            1 - (yy + zz), xy - wz, xz + wy,
            xy + wz, 1 - (xx + zz), yz - wx,
            xz - wy, yz + wx, 1 - (xx + yy),
        ],
        dim=-1,
    )
    return R.reshape(q.shape[:-1] + (3, 3))


def quat_mul(a: torch.Tensor, b: torch.Tensor) -> torch.Tensor:
    aw, ax, ay, az = a.unbind(-1)
    bw, bx, by, bz = b.unbind(-1)
    return torch.stack(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ],
        dim=-1,
    )


def quat_exp(w: torch.Tensor, h: float) -> torch.Tensor:
    """exp(0.5 * w * h) as a unit quaternion, numerically safe at w->0."""
    angle = w.norm(dim=-1, keepdim=True)
    small = angle < 1e-6
    k = torch.where(small, torch.full_like(angle, h / 2), torch.sin(angle * h / 2) / angle.clamp_min(1e-9))
    qw = torch.cos(angle * h / 2)
    qv = w * k
    return torch.cat([qw, qv], dim=-1)


def quat_from_yaw(yaw: torch.Tensor) -> torch.Tensor:
    half = yaw * 0.5
    z = torch.zeros_like(half)
    return torch.stack([torch.cos(half), z, z, torch.sin(half)], dim=-1)


def quat_rotate(q: torch.Tensor, x: torch.Tensor) -> torch.Tensor:
    """rotate body-frame vector x into world frame"""
    return (quat_to_R(q) @ x.unsqueeze(-1)).squeeze(-1)


def quat_rotate_inv(q: torch.Tensor, x: torch.Tensor) -> torch.Tensor:
    return (quat_to_R(q).transpose(-1, -2) @ x.unsqueeze(-1)).squeeze(-1)


# --------------------------------------------------------------------------
# dynamics
# --------------------------------------------------------------------------
class State:
    __slots__ = ("p", "v", "q", "w", "T")

    def __init__(self, p, v, q, w, T):
        self.p, self.v, self.q, self.w, self.T = p, v, q, w, T

    def index(self, idx):
        return State(self.p[idx], self.v[idx], self.q[idx], self.w[idx], self.T[idx])

    def detach(self):
        return State(self.p.detach(), self.v.detach(), self.q.detach(), self.w.detach(), self.T.detach())

    def shape(self):
        return self.p.shape


def hover_thrust(params) -> float:
    return params.body.mass * 9.81


def initial_state(n: int, device, params, dtype=torch.float32) -> State:
    p = torch.zeros(n, 3, device=device, dtype=dtype)
    v = torch.zeros(n, 3, device=device, dtype=dtype)
    q = torch.tensor([1.0, 0.0, 0.0, 0.0], device=device, dtype=dtype).repeat(n, 1)
    w = torch.zeros(n, 3, device=device, dtype=dtype)
    T = torch.full((n,), hover_thrust(params), device=device, dtype=dtype)
    return State(p, v, q, w, T)


def step(s: State, u: torch.Tensor, params, dt: float, action_scale: float = 1.0,
         u_old: torch.Tensor | None = None, delay_extra: torch.Tensor | None = None,
         dr: dict | None = None) -> State:
    """u = [T_cmd (N), wx, wy, wz]  (already scaled to physical units)

    u_old / delay_extra: fractional actuation delay.  For substeps whose start
        time is < delay_extra (per env, seconds) the OLD command u_old is still
        being executed; afterwards u.  delay_extra=None -> u for the whole step.
    dr: optional per-env domain randomisation, tensors of shape (N,):
        mass, thrust_gain, drag_scale, tau_scale.
    """
    b = params.body
    n_sub = b.n_sub
    h = dt / n_sub
    g = G_WORLD.to(s.p.device).to(s.p.dtype)

    def clamp_cmd(uu):
        return (uu[:, 0].clamp(0.0, b.max_thrust * action_scale),
                uu[:, 1:4].clamp(-b.max_rate, b.max_rate))

    T_new, w_new = clamp_cmd(u)
    if u_old is not None and delay_extra is not None:
        T_old, w_old = clamp_cmd(u_old)
    else:
        T_old = w_old = None

    if params.thrust.enabled:
        from .thrust import executed_thrust
        voltage = (dr['voltage'] if dr is not None else
                   (params.thrust.voltage_min + params.thrust.voltage_max) / 2)
        T_new = executed_thrust(T_new, voltage, params)
        if T_old is not None:
            T_old = executed_thrust(T_old, voltage, params)

    if dr is not None:
        mass = dr["mass"]
        gain = dr["thrust_gain"]
        dscale = dr["drag_scale"]
        tscale = dr["tau_scale"]
        k_T = (h / (b.tau_thrust * tscale)).clamp(max=1.0)
        k_w = (h / (b.tau_rate * tscale)).clamp(max=1.0).unsqueeze(-1)
    else:
        mass, gain, dscale = b.mass, 1.0, 1.0
        k_T = min(1.0, h / b.tau_thrust)
        k_w = min(1.0, h / b.tau_rate)

    p, v, q, w, T = s.p, s.v, s.q, s.w, s.T
    for i in range(n_sub):
        if T_old is not None:
            use_old = (i * h) < delay_extra            # (N,) bool
            T_cmd = torch.where(use_old, T_old, T_new)
            w_cmd = torch.where(use_old.unsqueeze(-1), w_old, w_new)
        else:
            T_cmd, w_cmd = T_new, w_new
        # first order actuator lags (motor/prop + BF rate loop)
        T = T + (T_cmd - T) * k_T
        w = w + (w_cmd - w) * k_w
        # High-throttle mixer clipping (matching real 1S 550mAh flight & 3D sim)
        max_T_ref = b.max_thrust * action_scale
        if max_T_ref > 0.2:
            rp_dem = torch.hypot(w_cmd[:, 0], w_cmd[:, 1]).clamp(max=3.5)
            thr_frac = ((T / max_T_ref) - 0.62).clamp(min=0.0) / 0.38
            mixer_scale = (1.0 - 0.045 * rp_dem * thr_frac).clamp(min=0.80)
            T_mixed = T * mixer_scale
        else:
            T_mixed = T

        R = quat_to_R(q)
        v_rel_w = v - dr["wind"] if (dr is not None and "wind" in dr) else v
        v_b = (R.transpose(-1, -2) @ v_rel_w.unsqueeze(-1)).squeeze(-1)

        # drag, expressed as acceleration in the body frame
        a_drag_b = -(b.drag_c1 * v_b + b.drag_c2 * v_b.abs() * v_b)
        if dr is not None:
            a_drag_b = a_drag_b * dscale.unsqueeze(-1)
        T_eff = T_mixed * gain
        a_thrust = (R @ torch.stack([torch.zeros_like(T), torch.zeros_like(T), T_eff], -1)
                    .unsqueeze(-1)).squeeze(-1) / (mass.unsqueeze(-1) if dr is not None else mass)
        a = g + a_thrust + (R @ a_drag_b.unsqueeze(-1)).squeeze(-1)

        p = p + v * h + 0.5 * a * h * h
        v = v + a * h
        q = quat_mul(q, quat_exp(w, h))
        q = q / q.norm(dim=-1, keepdim=True).clamp_min(1e-9)

    return State(p, v, q, w, T)
