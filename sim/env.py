"""Vectorised gap-traversal environment (torch, fully differentiable).

One control step == one camera frame (configured by body.dt_ctrl). Camera features are approximated
from projected geometry, not produced by the deployed image detector. Both
perception and dynamics can therefore contribute substantial sim-to-real error.

Observation (42 dims, all yaw-invariant -- there is no magnetometer):
    0-2   g_b      gravity direction in body frame
    3-5   w        body rates
    6-7   uv       gate centre in normalised image coords (right+, up+)
    8     valid    1 if this frame has a detection
    9     log_r    log(range proxy from apparent size)
    10    aspect   apparent width/height of the aperture (minus 1)
    11-13 n_b      gate normal in body frame   (0 when mode==0)
    14    mode     1 = full rectangle, 0 = blob only
    15-16 uv_prev  previous frame centre (ZOH if this frame is invalid)
    17    dlogr    1 frame change of log_r
    18    age      frames since last valid detection (clipped at 5)
    19-34 a_hist   last 4 normalised actions
    35-37 o_b      camera->gate vector in the BODY frame, metres
    38-40 o_dot    filtered 1-frame change of o_b  (relative velocity)
    41    k_hat-1  online thrust-efficiency estimate (IMU vs executed thrust)

o_b uses the inverse projection (pixels -> unit ray -> body frame, scaled by
range), so it is immune to camera mount tilt. A naive uv*range feature is not:
tilt is a constant image offset, which invents a range-proportional vertical
position error. See tools/vis.py.
"""
from __future__ import annotations

import math

import torch

from .camera import Perception
from .params import Params
from .quad import (State, quat_from_yaw, quat_to_R, step as quad_step)

OBS_DIM = 42


def _angle_between(a: torch.Tensor, b: torch.Tensor) -> torch.Tensor:
    """Angle between vectors, via atan2 -- bounded derivative everywhere,
    unlike acos which blows up when the vectors are parallel."""
    cr = torch.linalg.cross(a, b, dim=-1).norm(dim=-1)
    dt = (a * b).sum(-1)
    return torch.atan2(cr, dt)


class GapEnv:
    def __init__(self, params: Params, device, dtype=torch.float32):
        self.p = params
        self.device = device
        self.dtype = dtype
        self.perc = Perception(params, device, dtype)
        self.n = 0
        self._d_max = params.task.d_max
        self._d_min = params.task.d_min
        # Episode length limit.  This MUST be the same number the rollout uses,
        # otherwise the timeout penalty is unreachable: with horizon=None it
        # silently fell back to task.horizon (150 steps) even when training
        # rollouts were only 60 steps, so "hover until the window ends" was the
        # cheapest behaviour in training and the policy learned exactly that.
        self.horizon = params.task.horizon

    # ------------------------------------------------------------------
    def reset(self, n: int, d_max: float | None = None, d_min: float | None = None,
              gen: torch.Generator | None = None, informed_p: float | None = None,
              horizon: int | None = None, ir_d_max: float | None = None):
        """Reset n environments.

        `informed_p` implements the informed-reset idea from ZJU's Algorithm S1:
        with probability p an environment is initialised NOT at a fresh start
        but at a state the policy actually visits mid-approach.  A fresh start
        is always "far away, pointing at the gate, wings level", which is a
        very narrow slice of the state distribution; after the first second the
        policy is somewhere else entirely (off-axis, drifting, tilted).  Training
        only on fresh starts therefore optimises a distribution it never sees.

        The mid-approach states here are generated analytically rather than
        sampled from a buffer: position anywhere along the funnel, and the
        lateral velocity set to the value that lands on the gate centre in the
        remaining time.  That is the manifold the closed loop lives on.
        """
        p, t = self.p, self.p.task
        dev, dt = self.device, self.dtype
        self.n = n
        dmax = self._d_max if d_max is None else d_max
        dmin = self._d_min if d_min is None else d_min
        if horizon is not None:
            self.horizon = horizon
        ip = 0.0 if informed_p is None else informed_p

        def rnd(*shape):
            return torch.rand(*shape, device=dev, dtype=dt, generator=gen)

        # --- gate pose: roughly facing +x, small random tilt --------------
        ang = math.radians(10.0)
        R_G = _euler_to_R((rnd(n) * 2 - 1) * ang * 1.5,
                          (rnd(n) * 2 - 1) * ang,
                          (rnd(n) * 2 - 1) * ang)
        p_G = torch.zeros(n, 3, device=dev, dtype=dt)

        # --- start position inside the funnel -----------------------------
        # Two populations, mixed per environment:
        #   fresh (1-p): as before, uniform over the funnel
        #   informed (p): mid-approach, distance biased towards the gate
        #                 (that is where accuracy is decided) and lateral
        #                 offset drawn from a Gaussian so most are near the
        #                 axis with a realistic tail, instead of uniform.
        # Both are then rotated into the gate frame.
        d0_fresh = dmin + (dmax - dmin) * rnd(n)
        rad_f = d0_fresh * math.tan(math.radians(t.cone_deg))
        r_f = rad_f * rnd(n).sqrt()
        phi_f = rnd(n) * 2 * math.pi
        dy_f = r_f * torch.cos(phi_f)
        dz_f = (r_f * torch.sin(phi_f)).clamp(-0.35 * d0_fresh, 0.35 * d0_fresh)

        # informed: distance within [d_lo, d_hi].
        # BIAS MATTERS.  u**0.5 pushes starts to the FAR end of the band, which
        # is what the first version did -- the far field then improved a lot
        # (11-15 m: 12% -> 30%) but the near field got WORSE (1.5-3 m: 12% ->
        # 7%), because the last metre, where the crossing is actually decided,
        # was almost never sampled.  u**ir_bias with ir_bias > 1 puts the mass
        # where the margin is thin.
        #
        # d_lo must stay at ir_d_min (0.45 m) at EVERY band.  An earlier version
        # capped it at 0.9 m "to keep the start flyable", which silently removed
        # the entire near-field population at every band wider than 3 m -- i.e.
        # exactly the states where the outcome is decided.
        d_lo = max(t.ir_d_min, 0.25)
        ir_hi = ir_d_max if ir_d_max is not None else t.ir_d_max
        d_hi = max(dmax if ir_hi is None else min(ir_hi, dmax), d_lo + 1e-3)
        d0_inf = d_lo + (d_hi - d_lo) * rnd(n) ** t.ir_bias
        sig = (d0_inf * math.tan(math.radians(t.cone_deg))) * t.ir_spread
        dy_i = torch.randn(n, device=dev, dtype=dt, generator=gen) * sig
        dz_i = torch.randn(n, device=dev, dtype=dt, generator=gen) * sig

        use_inf = (rnd(n) < ip).to(dt)
        self.informed = use_inf > 0.5        # for per-population reporting
        d0 = use_inf * d0_inf + (1 - use_inf) * d0_fresh
        dy = use_inf * dy_i + (1 - use_inf) * dy_f
        dz = use_inf * dz_i + (1 - use_inf) * dz_f
        # keep everything physically inside the cone
        lim = d0 * math.tan(math.radians(t.cone_deg)) * 1.5
        dy = dy.clamp(-lim, lim)
        dz = dz.clamp(-lim, lim)

        p_loc = torch.stack([d0, dy, dz], dim=-1)
        p_w = p_G + (R_G @ p_loc.unsqueeze(-1)).squeeze(-1)

        # --- initial attitude: nose roughly at the gate, wings level -------
        to_gate = p_G - p_w
        yaw = torch.atan2(to_gate[:, 1], to_gate[:, 0])
        yaw = yaw + (rnd(n) * 2 - 1) * math.radians(t.yaw_err_deg)
        q = quat_from_yaw(yaw)

        # --- initial velocity ---------------------------------------------
        # fresh: small random
        v0_fresh = (rnd(n, 3) * 2 - 1) * t.v0_max
        # informed: closing along the gate normal at the working speed, plus the
        # lateral component that corrects the current offset in the time
        # remaining.  This is the pure-pursuit manifold: exactly what a good
        # approach looks like halfway through.
        n_G = R_G[:, :, 0]
        u_G = R_G[:, :, 1]
        v_G = R_G[:, :, 2]
        v_close_des = (t.v_work * (0.6 + 0.8 * rnd(n))).clamp_min(0.3)
        tgo = d0.clamp_min(0.05) / v_close_des
        v_lat_u = (-dy / tgo).clamp(-2.5, 2.5)
        v_lat_v = (-dz / tgo).clamp(-2.5, 2.5)
        # sign: n_G points from the gate towards the aircraft, so "towards the
        # gate" is -n_G
        v0_inf = (-v_close_des.unsqueeze(-1) * n_G
                  + v_lat_u.unsqueeze(-1) * u_G
                  + v_lat_v.unsqueeze(-1) * v_G)
        v0 = use_inf.unsqueeze(-1) * v0_inf + (1 - use_inf).unsqueeze(-1) * v0_fresh

        # --- per-episode domain randomisation + latency ------------------
        # The policy never observes these; it must be robust to them.
        def sym(frac):
            return 1.0 + (rnd(n) * 2 - 1) * frac
        if getattr(t, "dr", False):
            wind_base = torch.zeros(n, 3, device=dev, dtype=dt)
            wind_base[:, 0] = (rnd(n) * 2 - 1) * 0.22
            wind_base[:, 1] = (rnd(n) * 2 - 1) * 0.22
            self._wind_base = wind_base
            self._wind_gust = torch.zeros(n, 3, device=dev, dtype=dt)
            self.dr = dict(mass=p.body.mass * sym(t.dr_mass),
                           thrust_gain=sym(t.dr_thrust),
                           drag_scale=sym(t.dr_drag),
                           tau_scale=sym(t.dr_tau),
                           wind=wind_base.clone())
        else:
            one = torch.ones(n, device=dev, dtype=dt)
            self._wind_base = torch.zeros(n, 3, device=dev, dtype=dt)
            self._wind_gust = torch.zeros(n, 3, device=dev, dtype=dt)
            self.dr = dict(mass=p.body.mass * one, thrust_gain=one,
                           drag_scale=one, tau_scale=one,
                           wind=torch.zeros(n, 3, device=dev, dtype=dt))
        # Total latency delay_s = one structural ZOH step (dt_ctrl) + a
        # fractional remainder executed inside the next step.
        jit = getattr(t, "delay_jitter_s", 0.0)
        delay = t.delay_s + (rnd(n) * 2 - 1) * jit
        self.delay_extra = (delay - p.body.dt_ctrl).clamp_min(0.0)

        if p.thrust.enabled:
            m = p.thrust
            self.dr['voltage'] = (m.voltage_min + rnd(n)*(m.voltage_max-m.voltage_min)
                                  if t.dr else torch.full((n,), (m.voltage_min+m.voltage_max)/2,
                                                          device=dev, dtype=dt))

        mg = p.body.mass * 9.81
        T_hover = self.dr["mass"] * 9.81 / self.dr["thrust_gain"]
        self.s = State(p_w, v0, q, torch.zeros(n, 3, device=dev, dtype=dt), T_hover)
        self.p_prev = p_w
        self.p_G, self.R_G = p_G, R_G

        # previous actions = hover (nominal: the controller does not know the
        # randomised mass)
        self.u_prev = torch.zeros(n, 4, device=dev, dtype=dt)
        self.u_prev[:, 0] = mg
        self.u_prev2 = self.u_prev.clone()
        self.command_queue = self.u_prev[:, None].repeat(
            1, max(2, math.ceil((t.delay_s + jit) / p.body.dt_ctrl)), 1)
        self.a_norm_prev = torch.tensor([2 * mg / p.body.max_thrust - 1, 0.0, 0.0, 0.0],
                                        device=dev, dtype=dt).repeat(n, 1)
        self.a_hist = self.a_norm_prev.new_zeros(n, 4, 4)
        self.age = torch.zeros(n, device=dev, dtype=dt)
        self.done = torch.zeros(n, dtype=torch.bool, device=dev)
        self.t = torch.zeros(n, device=dev, dtype=dt)
        self.k = 0
        # per-environment step counter: environments are reset individually
        # during truncated BPTT, so the timeout must be per episode
        self.kstep = torch.zeros(n, device=dev, dtype=torch.long)

        self.feat = self.perc.observe(self.s.p, self.s.q, p_G, R_G, noise=False)
        self.prev_uv = self.feat["uv"].detach()
        self.prev_logr = self.feat["z_est"].clamp_min(0.2).log().detach()
        if p.cam.observation_contract == 'lamp':
            # An invisible target cannot seed the observation hold with truth.
            seen = self.feat['blob_ok']
            self.prev_uv = torch.where(seen[:, None], self.prev_uv, torch.zeros_like(self.prev_uv))
            self.prev_logr = torch.where(seen, self.prev_logr, torch.zeros_like(self.prev_logr))
        self.x_est_prev = None            # first frame has no derivative
        self.o_prev = None
        self.o_dot_state = None
        # Physical-time observation history mirrors onboard/obs.c. Disabled
        # for historical configs so their numerical contract stays exact.
        period = t.observation_period_s
        self.obs_timeline = torch.zeros(n, max(2, math.ceil((period or p.body.dt_ctrl)
                                        / p.body.dt_ctrl) + 1), 9, device=dev, dtype=dt)
        self.action_timeline = torch.zeros(n, max(5, math.ceil(4*(period or p.body.dt_ctrl)
                                           / p.body.dt_ctrl)+1), 4, device=dev, dtype=dt)
        self.d_prev = self._signed_dist(self.s.p, p_G, R_G)
        # online thrust-efficiency estimate k_hat (obs dim 41), see _update_k_hat
        self.k_hat = torch.ones(n, device=dev, dtype=dt)
        self.v_prev_k = self.s.v.detach().clone()
        self.sensor_gain = torch.ones_like(self.k_hat)
        self.predicted_thrust = torch.full_like(self.k_hat, mg)
        self.accel_bias_z = torch.zeros_like(self.k_hat)
        if t.thrust_estimator == 'imu':
            self.accel_bias_z = (rnd(n)*2-1)*t.accel_bias

        self.impact_count = torch.zeros(n, device=dev, dtype=dt)
        self.miss_count = torch.zeros(n, device=dev, dtype=dt)
        self.last_impact_t = torch.full((n,), -10.0, device=dev, dtype=dt)
        self.just_impacted = torch.zeros(n, dtype=torch.bool, device=dev)
        self.just_hit_armor = torch.zeros(n, dtype=torch.bool, device=dev)

        self.stat = {k: torch.zeros(n, device=dev, dtype=dt) for k in
                     ("success", "collision", "miss", "timeout", "margin",
                      "margin_hit", "v_gate", "t_term", "thrust_commands",
                      "thrust_local", "thrust_saturated", "rc_sum",
                      "impacts", "miss_impacts", "v_impact", "oob")}
        return self._obs()

    # ------------------------------------------------------------------
    def step(self, a_norm: torch.Tensor):
        p, t = self.p, self.p.task
        b = p.body
        dev, dt = self.device, self.dtype
        n = a_norm.shape[0]

        u = torch.stack([
            (a_norm[:, 0] * 0.5 + 0.5) * b.max_thrust,
            a_norm[:, 1] * b.max_rate,
            a_norm[:, 2] * b.max_rate,
            a_norm[:, 3] * b.max_rate,
        ], dim=-1)

        if p.thrust.enabled:
            from .thrust import rc_command
            m, voltage = p.thrust, self.dr['voltage']
            rc = rc_command(u[:, 0], voltage, p)
            live = (~self.done).to(dt)
            self.stat['thrust_commands'] += live
            self.stat['thrust_local'] += live * ((rc >= m.local_u_min) & (rc <= m.local_u_max)).to(dt)
            self.stat['rc_sum'] += live * (1000 + 1000*rc.detach())
            if m.compensate:
                cap = m.tail_full_thrust * (voltage/m.reference_voltage)**2
                self.stat['thrust_saturated'] += live * (u[:, 0] > cap).to(dt)
                # Action history records the command after RC saturation, in
                # the original physical-Newton action convention.
                u = torch.cat([torch.minimum(u[:, :1], cap[:, None]), u[:, 1:]], -1)
                a_norm = torch.cat([(2*u[:, :1]/b.max_thrust-1), a_norm[:, 1:]], -1)

        # Keep the full physical delay even when it spans >2 camera frames.
        # The queue contains commands k-L through k-1, oldest first.
        a_norm_prev = self.a_norm_prev          # take BEFORE overwriting; the
                                                # act term needs the old command
        prior_v = self.s.v
        command, old_command, fractional_delay = self._delayed_commands()
        if getattr(t, "dr", False) and hasattr(self, "_wind_gust"):
            a_g = math.exp(-b.dt_ctrl / 1.5)
            sigma_g = 0.08 * math.sqrt(max(0.0, 1.0 - a_g * a_g))
            self._wind_gust[:, :2] = (
                a_g * self._wind_gust[:, :2]
                + sigma_g * torch.randn((n, 2), device=dev, dtype=dt)
            )
            self.dr["wind"] = self._wind_base + self._wind_gust
        self.s = quad_step(self.s, command, p, b.dt_ctrl,
                           u_old=old_command, delay_extra=fractional_delay,
                           dr=self.dr)
        if t.thrust_estimator == 'imu':
            from .adaptation import predict_force, update_gain
            # Sensor simulator: project inertial specific acceleration into
            # body z. Only this noisy accelerometer value reaches adaptation.
            with torch.no_grad():
                gravity = prior_v.new_tensor([0., 0., -9.81])
                specific = (self.s.v-prior_v)/b.dt_ctrl-gravity
                specific_z = (specific*quat_to_R(self.s.q)[:, :, 2]).sum(-1)
                specific_z += self.accel_bias_z + torch.randn_like(specific_z)*t.accel_noise
                self.predicted_thrust = predict_force(self.predicted_thrust,
                    self.u_prev[:, 0], self.u_prev2[:, 0], p)
                self.sensor_gain = update_gain(self.sensor_gain, specific_z,
                                                self.predicted_thrust, b.mass)
        self.u_prev2 = self.u_prev
        self.u_prev = u
        self.command_queue = torch.cat((self.command_queue[:, 1:], u[:, None]), 1)
        self.action_timeline = torch.cat((self.action_timeline[:, 1:], a_norm.detach()[:, None]), 1)
        self.a_norm_prev = a_norm
        self._update_k_hat()

        self.just_impacted = torch.zeros(n, dtype=torch.bool, device=dev)
        self.just_hit_armor = torch.zeros(n, dtype=torch.bool, device=dev)
        cont_valid_hit = torch.zeros(n, dtype=torch.bool, device=dev)
        cont_miss_hit = torch.zeros(n, dtype=torch.bool, device=dev)
        cont_vn = torch.zeros(n, device=dev, dtype=dt)
        cont_margin_c = torch.zeros(n, device=dev, dtype=dt)
        if t.objective == 'continuous_impact':
            n_G = self.R_G[:, :, 0]
            contact_d = b.half_span
            d_raw = self._signed_dist(self.s.p, self.p_G, self.R_G)
            rel_now = self.s.p - self.p_G
            eu_now = (rel_now * self.R_G[:, :, 1]).sum(-1)
            ev_now = (rel_now * self.R_G[:, :, 2]).sum(-1)
            at_wall = ((d_raw <= contact_d) & (self.d_prev > contact_d - 0.15)
                       & (eu_now.abs() <= t.continuous_wall_half_extent)
                       & (ev_now.abs() <= t.continuous_wall_half_extent)
                       & (~self.done))
            cont_vn = (self.s.v * n_G).sum(-1)
            is_impact = at_wall & (cont_vn < -t.impact_min_speed)
            alpha_c = ((self.d_prev - contact_d) / (self.d_prev - d_raw).clamp_min(1e-6)).clamp(0.0, 1.0)
            p_contact = self.p_prev + alpha_c.unsqueeze(-1) * (self.s.p - self.p_prev)
            rel_c = p_contact - self.p_G
            eu_c = (rel_c * self.R_G[:, :, 1]).sum(-1)
            ev_c = (rel_c * self.R_G[:, :, 2]).sum(-1)
            board_w = self.p.cam.target_width if self.p.cam.target_width is not None else self.p.gate.width
            board_h = self.p.cam.target_height if self.p.cam.target_height is not None else self.p.gate.height
            cont_margin_c = torch.minimum(board_w * 0.5 - eu_c.abs(), board_h * 0.5 - ev_c.abs())
            if bool(at_wall.any()):
                push_d = (contact_d + 0.002 - d_raw).clamp_min(0.0)
                p_bounced = self.s.p + (at_wall.to(dt) * push_d).unsqueeze(-1) * n_G
                v_bounced = self.s.v - (at_wall.to(dt) * (1.0 + t.impact_restitution)
                                        * cont_vn.clamp_max(0.0)).unsqueeze(-1) * n_G
                dw_x = (torch.randn(n, device=dev, dtype=dt) * 1.5).clamp(-4.5, 4.5)
                dw_y = (-1.8 + torch.randn(n, device=dev, dtype=dt) * 1.2).clamp(-5.5, 3.5)
                dw_z = (torch.randn(n, device=dev, dtype=dt) * 1.0).clamp(-3.5, 3.5)
                w_bounced = torch.where(is_impact.unsqueeze(-1),
                                        self.s.w + torch.stack((dw_x, dw_y, dw_z), -1), self.s.w)
                self.s = State(p_bounced, v_bounced, self.s.q, w_bounced, self.s.T)
            can_count = (self.t - self.last_impact_t) >= t.impact_cooldown_s
            cont_valid_hit = is_impact & can_count & (cont_margin_c >= 0.0)
            cont_miss_hit = is_impact & can_count & (cont_margin_c < 0.0)
            self.impact_count = self.impact_count + cont_valid_hit.to(dt)
            self.miss_count = self.miss_count + cont_miss_hit.to(dt)
            self.last_impact_t = torch.where(is_impact & can_count, self.t, self.last_impact_t)
            self.just_impacted = is_impact
            self.just_hit_armor = cont_valid_hit

        feat = self.perc.observe(self.s.p, self.s.q, self.p_G, self.R_G, noise=True)
        if t.objective == 'continuous_impact':
            # Real lamp detector clips/loses lock closer than ~0.28 m; mirror this
            # close-range blind zone during training so S55 aims dead-center early.
            dist_now = (self.s.p - self.p_G).norm(dim=-1)
            too_close = dist_now < 0.28
            if bool(too_close.any()):
                feat = dict(feat)
                feat["blob_ok"] = feat["blob_ok"] & (~too_close)
                feat["quad_ok"] = feat["quad_ok"] & (~too_close)
        self.feat = feat

        d = self._signed_dist(self.s.p, self.p_G, self.R_G)
        crossed = (self.d_prev > 0) & (d <= 0)

        # evaluate the aperture margin exactly on the gate plane
        alpha = (self.d_prev / (self.d_prev - d).clamp_min(1e-6)).clamp(0, 1)
        p_cross = self.p_prev + alpha.unsqueeze(-1) * (self.s.p - self.p_prev)
        e_u, e_v, margin = self._aperture(p_cross, self.R_G, quat_to_R(self.s.q))
        e_u_now, e_v_now, margin_now = self._aperture(self.s.p, self.R_G, quat_to_R(self.s.q))

        m_u, m_v, m_c = self._margins()
        uv = feat["uv"]
        valid = feat["blob_ok"].to(dt)
        quad = feat["quad_ok"].to(dt)

        s_center = torch.exp(-(d.clamp_min(0) / t.d_center) ** 2)
        s_align = torch.exp(-(d.clamp_min(0) / t.d_align) ** 2)
        s_coll = torch.exp(-(d / t.d_coll) ** 2) * (d.abs() < 4 * t.d_coll).to(dt)

        # ------------------------------------------------------------------
        # Cost.  Accumulated into a dict so the per-term share can be measured
        # without duplicating the formulas in a diagnostic script (a copy WILL
        # drift out of sync, and then the diagnosis is about the copy).
        # ------------------------------------------------------------------
        def huber(x):          # quadratic near 0, linear far away: no dead zone
            a = x.abs()
            return torch.where(a < 1.0, 0.5 * x * x, a - 0.5)

        c = {}

        c["time"] = torch.full((n,), t.w_time, device=dev, dtype=dt)
        c["bear"] = t.w_bear * (uv ** 2).sum(-1) * valid
        c["fov"] = t.w_fov * (1 - valid) * (d > 0.30).to(dt)

        # ---- dense "how long will this still take me" cost -------------
        # A constant per-step time cost is IDENTICAL at 3 m and at 1 m, and
        # success is a discrete event, so on its own it gives the policy no
        # gradient at all telling it to fly forward (we watched it learn to
        # hover).  d / closing_speed is the estimated time to reach the gate:
        # bounded, differentiable, and minimised by going straight at it fast.
        v_close = -(self.s.v * self.R_G[:, :, 0]).sum(-1)
        c["tgo"] = t.w_tgo * (d.clamp_min(0.0)
                              / v_close.clamp_min(0.40)).clamp(max=t.tgo_cost_max)

        # ---- predicted crossing margin ------------------------------
        # Where will the body be when it reaches the plane, at its CURRENT
        # attitude?  Extrapolating the position and re-evaluating the exact
        # footprint gives a single number that already contains the position
        # error AND the roll/yaw error, because tilting widens the footprint.
        # That is precisely what decides success, so it is the terminal cost.
        #
        # Three things here are essential and all three were wrong at first:
        #  * extrapolate by tgo = d/|v|, NOT by d/v_forward.  Using the forward
        #    component while multiplying by the FULL velocity vector lets a
        #    sideways-moving vehicle extrapolate metres past the gate, so
        #    "predicted margin" became -8 m of nonsense.
        #  * gate it HARD on distance.  Beyond ~0.5 m the extrapolation is not
        #    meaningful and the coarse `center` term does the work.  A soft
        #    exp() gate is not enough: it still passes 21% of an arbitrarily
        #    bad number at 1 m.
        #  * cap the shortfall.  An unbounded linear tail gives a constant,
        #    never-vanishing gradient that swamps every other term, and the
        #    policy then optimises this one number at the expense of flight.
        v_mag = self.s.v.norm(dim=-1).clamp_min(0.40)
        tgo = (d.clamp_min(0.0) / v_mag).clamp(0.0, t.tgo_max)
        p_pred = self.s.p + self.s.v * tgo.unsqueeze(-1)
        e_u_pred, e_v_pred, margin_pred = self._aperture(
            p_pred, self.R_G, quat_to_R(self.s.q))
        short = ((t.margin_target * m_u - margin_pred).clamp_min(0.0)
                 / m_u).clamp(max=t.short_cap)
        s_gate = torch.exp(-(d.clamp_min(0) / t.d_fine) ** 2) * (d < t.d_hard).to(dt)
        c["margin"] = t.w_margin * s_gate * huber(short)

        # coarse funnel shaping.  The error scale GROWS with distance, so this
        # is an angular error far away and a metric one near the gate.  With a
        # constant 0.2 m scale a 5 m lateral offset at 13 m cost ~25/step: a
        # slow but successful approach then cost MORE than crashing fast
        # (measured with tools/costbreak.py), and BPTT duly learned to crash.
        l_c = t.l_pred + getattr(t, "center_k", 0.25) * d.clamp_min(0.0).detach()
        c["center"] = t.w_center * (huber(e_u_pred / l_c) + huber(e_v_pred / l_c))

        # actual overlap with the frame (gradient for the last few mm)
        s_fine = torch.exp(-(d.clamp_min(0) / t.d_fine) ** 2)
        c["coll"] = t.w_coll * s_fine * ((-margin_now).clamp_min(0.0)
                                         / m_u).clamp(max=4.0) ** 2

        R = quat_to_R(self.s.q)
        a1 = _angle_between(R[:, :, 0], -self.R_G[:, :, 0])
        a2 = _angle_between(R[:, :, 1], self.R_G[:, :, 1])
        a2 = torch.minimum(a2, math.pi - a2)
        c["align"] = s_align * t.w_align * (a1 ** 2 + 0.5 * a2 ** 2)

        speed = self.s.v.norm(dim=-1)
        c["speed"] = t.w_speed * (speed - t.v_cap).clamp_min(0) ** 2
        c["act"] = t.w_act * ((a_norm - a_norm_prev) ** 2).sum(-1) / 4.0
        c["prox"] = s_coll * t.w_coll * huber((-margin_now).clamp_min(0) / m_u)

        # (rates above; summed into the loss below, together with the
        # one-shot terms, so that NO term can be computed and then forgotten.
        # `cross` used to be assigned after the sum and never entered the loss.)

        # ---- terminal cost on the TRUE crossing margin -------------------
        # This is the success criterion itself, evaluated exactly on the gate
        # plane (not extrapolated), and it is differentiable through margin.
        # The `hit` penalty below is a boolean and therefore contributes no
        # gradient at all, so this term is what actually teaches the policy
        # not to clip the frame.
        # Capped: crossing the plane metres outside the frame used to cost
        # w_cross*|margin|/m_u ~ 10^4, whose gradient swamped everything else.
        c["cross"] = crossed.to(dt) * t.w_cross * huber(
            ((t.margin_target * m_u - margin) / m_u).clamp(0.0, t.short_cap + 1.0))

        # A collision is a crossing with a NEGATIVE margin -- i.e. the body
        # actually overlaps the frame on the gate plane.  The old test was a
        # proximity test (|d| < 6 cm and margin < 0), which fired for an
        # aircraft that merely got close, and the policy exploited it: park
        # next to the plane, never cross, and never pay the (differentiable)
        # crossing cost.  Crossing outside the aperture IS the collision.
        if t.objective == 'continuous_impact':
            oob = ((d < -0.5) | ((self.s.p - self.p_G).norm(dim=-1) > t.continuous_max_dist)) & (~self.done)
            timeout = ((self.kstep + 1) >= self.horizon) & (~self.done)
            new_done = (timeout | oob) & (~self.done)
            success = cont_valid_hit
            hit = cont_miss_hit
            miss = cont_miss_hit
            c["term"] = new_done.to(dt) * oob.to(dt) * t.coll_penalty
            c["prog"] = t.w_prog * (d - self.d_prev)
            ONE_SHOT = ("cross", "term", "prog")
            cost = (sum(v for k_, v in c.items() if k_ not in ONE_SHOT) * b.dt_ctrl
                    + sum(c[k_] for k_ in ONE_SHOT))
            self.done = self.done | new_done

            self.stat["impacts"] += cont_valid_hit.to(dt)
            self.stat["miss_impacts"] += cont_miss_hit.to(dt)
            self.stat["v_impact"] += cont_valid_hit.to(dt) * (-cont_vn).detach()
            self.stat["margin"] += cont_valid_hit.to(dt) * cont_margin_c.detach()
            self.stat["oob"] += (oob & new_done).to(dt)
            self.stat["timeout"] += (timeout & ~oob & new_done).to(dt)
            self.stat["success"] += ((self.impact_count >= 2) & new_done).to(dt)
            self.stat["miss"] += ((self.impact_count == 0) & new_done).to(dt)
        else:
            success = crossed & (margin >= 0)
            hit = crossed & (margin < 0)
            miss = hit if t.objective == 'impact' else torch.zeros_like(success)
            timeout = ((self.kstep + 1) >= self.horizon) & (~self.done)
            new_done = (hit | success | timeout) & (~self.done)

            cross_new = (crossed & ~self.done).to(dt)
            soft = getattr(t, "coll_soft", 0.0)
            if soft > 0:
                p_hit = torch.sigmoid(-margin / soft)
            else:
                p_hit = (margin < 0).to(dt)
            c["term"] = (cross_new * p_hit * t.coll_penalty
                         + new_done.to(dt) * timeout.to(dt) * t.timeout_penalty)
            # dense progress term (potential based; w_prog=0 by default)
            c["prog"] = t.w_prog * (d - self.d_prev)
            # rate terms are per second -> * dt; one-shot terms are added as is
            ONE_SHOT = ("cross", "term", "prog")
            cost = (sum(v for k_, v in c.items() if k_ not in ONE_SHOT) * b.dt_ctrl
                    + sum(c[k_] for k_ in ONE_SHOT))
            self.done = self.done | new_done

            self.stat["success"] += (success & new_done).to(dt)
            if t.objective != 'impact':
                self.stat["collision"] += (hit & new_done).to(dt)
            self.stat["miss"] += (miss & new_done).to(dt)
            self.stat["timeout"] += (timeout & new_done).to(dt)
            self.stat["margin"] += (success & new_done).to(dt) * margin.detach()
            self.stat["margin_hit"] += (hit & new_done).to(dt) * margin.detach()
            self.stat["v_gate"] += (crossed & new_done).to(dt) * speed.detach()
            self.stat["t_term"] += (crossed & new_done).to(dt) * self.t.detach()

        self.p_prev = self.s.p
        self.d_prev = d
        self.t = self.t + b.dt_ctrl
        self.k += 1
        self.kstep = self.kstep + 1
        age_step = b.dt_ctrl / t.observation_period_s if t.observation_period_s else 1.0
        self.age = torch.where(valid > 0.5, torch.zeros_like(self.age), self.age + age_step).clamp(0, 5)
        cost = torch.where(self.done & ~new_done, torch.zeros_like(cost), cost)
        self.cost_terms = {k: v.detach() for k, v in c.items()}
        # live copy WITH the autograd graph, for gradient attribution
        # (tools/gradterms.py).  Kept separate so that nothing can accidentally
        # train on a detached tensor.
        self.cost_live = c
        info = dict(success=success & new_done, hit=hit & new_done,
                    timeout=timeout & new_done)
        return self._obs(), cost, new_done, info

    # ------------------------------------------------------------------
    # truncated BPTT support
    # ------------------------------------------------------------------
    _TENSOR_ATTRS = ("p_prev", "p_G", "R_G", "u_prev", "u_prev2", "a_norm_prev",
                     "a_hist", "age", "done", "t", "kstep", "prev_uv", "prev_logr",
                     "o_prev", "o_dot_state", "d_prev", "delay_extra", "informed",
                     "k_hat", "v_prev_k", "sensor_gain", "predicted_thrust", "accel_bias_z",
                     "command_queue", "obs_timeline", "action_timeline",
                     "impact_count", "miss_count", "last_impact_t", "just_impacted", "just_hit_armor")

    def _delayed_commands(self):
        b = self.p.body
        if self.p.task.delay_s + self.p.task.delay_jitter_s <= 2*b.dt_ctrl:
            return self.u_prev, self.u_prev2, self.delay_extra
        extra_steps = torch.floor(self.delay_extra / b.dt_ctrl).long()
        fraction = self.delay_extra - extra_steps*b.dt_ctrl
        index = self.command_queue.shape[1] - 1 - extra_steps
        batch = torch.arange(self.n, device=self.device)
        return (self.command_queue[batch, index], self.command_queue[batch, index-1], fraction)

    def _update_k_hat(self, alpha: float = 0.15):
        """Online estimate of the thrust efficiency
            k = thrust_gain * m_nominal / m_true      (1.0 when nominal)
        from what the vehicle itself can measure: the specific force along
        body z (accelerometer) versus the thrust it is executing (known from
        its own command history through the identified motor lag).

        Validated (privileged expert using it): success 79.6% -> 100% under
        the +-10% mass / thrust DR; |k_hat - k| < 0.01 after ~15 steps.
        On the vehicle this runs on the IMU at >= 30 Hz.  The policy receives
        it as observation 41.  It is computed without gradient: it is a
        sensor-side estimate, not something the policy can steer through.
        """
        b = self.p.body
        with torch.no_grad():
            v = self.s.v
            dv = (v - self.v_prev_k) / b.dt_ctrl              # world accel
            g = torch.tensor([0.0, 0.0, -9.81], device=v.device, dtype=v.dtype)
            R = quat_to_R(self.s.q)
            zb = R[:, :, 2]
            vb = (R.transpose(-1, -2) @ v.unsqueeze(-1)).squeeze(-1)
            drag_z = -(b.drag_c1 * vb[:, 2] + b.drag_c2 * vb[:, 2].abs() * vb[:, 2])
            f_meas = ((dv - g) * zb).sum(-1) - drag_z         # thrust accel along z
            f_nom = self.s.T / b.mass                         # executed thrust / nominal m
            ok = f_nom > 2.0
            k_obs = (f_meas / f_nom.clamp_min(1e-3)).clamp(0.7, 1.4)
            self.k_hat = torch.where(ok, (1 - alpha) * self.k_hat + alpha * k_obs, self.k_hat)
            self.v_prev_k = v.clone()

    def detach_state(self):
        """Cut the autograd graph at the current state (truncated BPTT).
        The episode itself continues unchanged."""
        self.s = self.s.detach()
        for a in self._TENSOR_ATTRS:
            v = getattr(self, a)
            if torch.is_tensor(v):
                setattr(self, a, v.detach())
        self.feat = {k: v.detach() for k, v in self.feat.items()}
        self.dr = {k: v.detach() for k, v in self.dr.items()}

    def reset_where(self, mask: torch.Tensor, obs: torch.Tensor, **reset_kw):
        """Re-initialise only the environments in `mask` (bool, (n,)), keeping
        the others mid-episode.  Returns the merged observation.  Statistics
        (self.stat) keep accumulating."""
        if not bool(mask.any()):
            return obs
        n = self.n
        keep = {a: getattr(self, a) for a in self._TENSOR_ATTRS}
        keep_s, keep_feat, keep_dr = self.s, self.feat, self.dr
        keep_stat, keep_k = self.stat, self.k
        new_obs = self.reset(n, **reset_kw)

        def mix(new, old):
            m = mask.view(-1, *([1] * (new.dim() - 1)))
            return torch.where(m, new, old)

        self.s = State(*(mix(getattr(self.s, f), getattr(keep_s, f))
                         for f in ("p", "v", "q", "w", "T")))
        for a, old in keep.items():
            setattr(self, a, mix(getattr(self, a), old))
        self.feat = {k: mix(v, keep_feat[k]) for k, v in self.feat.items()}
        self.dr = {k: mix(v, keep_dr[k]) for k, v in self.dr.items()}
        self.stat, self.k = keep_stat, keep_k
        return mix(new_obs, obs)

    def _k1(self) -> int:
        """step index of the step currently being evaluated (1-based)"""
        return self.k + 1

    # ------------------------------------------------------------------
    def _obs(self):
        dev, dt = self.device, self.dtype
        f = self.feat
        R = quat_to_R(self.s.q)
        g_w = torch.tensor([0.0, 0.0, -1.0], device=dev, dtype=dt).expand(self.n, 3)
        g_b = torch.einsum("nji,nj->ni", R, g_w)

        uv = f["uv"]
        valid = f["blob_ok"].to(dt)
        quad = f["quad_ok"].to(dt)
        if not self.p.cam.quad_features:
            quad = torch.zeros_like(quad)
        uv_h = torch.where(valid.unsqueeze(-1) > 0.5, uv, self.prev_uv)
        logr = f["z_est"].clamp_min(0.2).log()
        logr_h = torch.where(valid > 0.5, logr, self.prev_logr)
        dlogr = torch.where(valid > 0.5, logr - self.prev_logr, torch.zeros_like(logr))
        uv_prev = self.prev_uv          # BEFORE overwriting, else it duplicates uv
        period = self.p.task.observation_period_s
        previous_o, previous_filter = self.o_prev, self.o_dot_state
        if period and self.o_prev is not None:
            steps = period / self.p.body.dt_ctrl
            lo = max(1, math.floor(steps))
            weight = steps - lo
            earlier = self.obs_timeline[:, -lo]
            older = self.obs_timeline[:, -lo-1]
            previous = earlier + weight*(older-earlier)
            uv_prev = previous[:, :2]
            dlogr = logr_h - previous[:, 2]
            previous_o, previous_filter = previous[:, 3:6], previous[:, 6:9]
        self.prev_uv = uv_h.detach()
        self.prev_logr = logr_h.detach()

        # ---- gate bearing and range as a metric vector in the body frame --
        # Naive "uv * range" is WRONG for a tilted camera: the mount tilt is a
        # constant offset in uv, so multiplying by range manufactures a bogus
        # metric offset of tan(tilt)*range (0.21 m per metre at 12 deg).  We
        # invert the actual projection instead, which is what the real
        # front-end does: pixels -> unit ray in the camera frame -> body frame,
        # then scale by the size-based range.  The result is the camera->gate
        # vector in metres, whose y/z components ARE the lateral/vertical
        # offset and whose x component is the range.
        cam = self.p.cam
        kx = cam.width / (2.0 * cam.f)
        ky = cam.height / (2.0 * cam.f)
        if cam.observation_contract == 'lamp':
            kx = 0.8540813798
            ky = 0.4804207761
        z_h = logr_h.exp()
        u_c = uv_h[:, 0] * kx
        v_c = -uv_h[:, 1] * ky
        ray_c = torch.stack([u_c, v_c, torch.ones_like(u_c)], -1)
        ray_c = ray_c / ray_c.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        o_b = z_h.unsqueeze(-1) * torch.einsum("ij,nj->ni", self.perc.R_bc, ray_c)
        if self.o_prev is None:
            o_dot = torch.zeros_like(o_b)
            self.o_dot_state = torch.zeros_like(o_b)
        else:
            o_dot = (o_b - previous_o) / (period or self.p.body.dt_ctrl)
            # a 1-frame difference of a 14%-noise range estimate is dominated
            # by noise, so the front-end low-passes it (alpha=0.4).  The
            # deployed pipeline must run the same filter.
            o_dot = 0.6 * previous_filter + 0.4 * o_dot
            self.o_dot_state = o_dot.detach()
        self.o_prev = o_b.detach()
        if period:
            record = torch.cat((uv_h, logr_h[:, None], o_b, self.o_dot_state), -1).detach()
            if self.k == 0:
                self.obs_timeline = record[:, None].expand_as(self.obs_timeline).clone()
            else:
                self.obs_timeline = torch.cat((self.obs_timeline[:, 1:], record[:, None]), 1)
        o_dot = o_dot.clamp(-15.0, 15.0)

        # Add velocity estimation noise to simulate real sensor fusion errors.
        # The terminal error budget is dominated by σ_v·t_open (docs/policy-design.md),
        # so training with ideal velocity and deploying with real estimation
        # would cause a 3-5x success rate drop.  The noise magnitude tracks
        # what visual-inertial fusion achieves at 1-4 m/s (MonoRace: < 0.05).
        if self.p.task.sigma_v > 0:
            v_noise = torch.randn_like(o_dot) * self.p.task.sigma_v
            o_dot_obs = o_dot + v_noise
        else:
            o_dot_obs = o_dot

        self.a_hist = torch.cat([self.a_hist[:, 1:], self.a_norm_prev.detach().unsqueeze(1)], dim=1)
        if period:
            initial = torch.zeros_like(self.a_hist)
            initial[:, 3, 0] = 2*self.p.body.mass*9.81/self.p.body.max_thrust-1
            history = []
            for i in range(4):
                lag = math.ceil((4-i)*period/self.p.body.dt_ctrl - 1e-8)
                value = self.action_timeline[:, -lag]
                time = self.kstep*self.p.body.dt_ctrl - (4-i)*period
                startup = (4 + torch.floor(time/period + 1e-7)).long().clamp(0, 3)
                fallback = initial[torch.arange(self.n, device=dev), startup]
                history.append(torch.where((time < -1e-8)[:, None], fallback, value))
            self.a_hist = torch.stack(history, 1)

        parts = [
            g_b,
            (self.s.w / 10.0).clamp(-1.5, 1.5),
            uv_h,
            valid.unsqueeze(-1),
            logr_h.clamp(math.log(0.2), math.log(30.0)).unsqueeze(-1),
            ((f["aspect"] - 1.0).clamp(-1.5, 1.5) if cam.observation_contract != 'lamp'
             else torch.zeros_like(logr_h)).unsqueeze(-1),
            f["n_b"] * quad.unsqueeze(-1),
            quad.unsqueeze(-1),
            uv_prev,
            dlogr.unsqueeze(-1),
            (self.age / 5.0).unsqueeze(-1),
            self.a_hist.reshape(self.n, -1),
            o_b.clamp(-30.0, 30.0),
            o_dot_obs,
            (((self.sensor_gain if self.p.task.thrust_estimator == 'imu' else self.k_hat) - 1.0) if self.p.task.thrust_feature
             else torch.zeros_like(self.k_hat)).unsqueeze(-1),
        ]
        if parts[0].dim() != 2 or any(p_.dim() != 2 for p_ in parts):
            print("OBS SHAPES", [tuple(p_.shape) for p_ in parts])
        o = torch.cat(parts, dim=-1)
        assert o.shape[-1] == OBS_DIM, o.shape
        return o

    # ------------------------------------------------------------------
    def _signed_dist(self, p, p_G, R_G):
        return ((p - p_G) * R_G[:, :, 0]).sum(-1)

    def _margins(self):
        b = self.p.body
        if self.p.task.objective == 'continuous_impact':
            bw = self.p.cam.target_width if self.p.cam.target_width is not None else self.p.gate.width
            bh = self.p.cam.target_height if self.p.cam.target_height is not None else self.p.gate.height
            return (bw / 2, bh / 2, self.p.gate.bar / 2 + 0.05)
        if self.p.task.objective == 'impact':
            r = self.p.task.impact_tolerance
            return (min(r,self.p.gate.width/2),min(r,self.p.gate.height/2),self.p.gate.bar/2+.05)
        return (self.p.gate.width / 2 - b.half_span,
                self.p.gate.height / 2 - b.thickness / 2,
                self.p.gate.bar / 2 + 0.05)

    def _aperture(self, p, R_G, R_bw):
        """Support of the configured collision footprint.

        With collision_box_side set, use a conservative square prism enclosing
        the measured swept footprint. Its corners need not be occupied by the
        real vehicle. Otherwise retain the historical four-disc model below.

        The widest part of the vehicle is the four prop discs, whose centres
        sit at (+-a, +-a) in the body xy plane.  The support function of the
        convex hull of those discs along a unit world direction d is

            h(d) = a(|d.x_b| + |d.y_b|) + r*sqrt(1 - (d.z_b)^2) + (t/2)|d.z_b|

        The middle term is exact for a disc seen edge-on (it shrinks to r when
        the disc faces you) and the last term accounts for the body plate.

        With the default 70 mm wheelbase / 40 mm props the footprint is
        89.5 mm at 0 deg yaw (margin +-25.25 mm) and 110 mm at 45 deg
        (+-15 mm): every yaw fits, but each degree costs ~0.23 mm of margin.
        """
        b = self.p.body
        if self.p.task.objective == 'continuous_impact':
            rel = p - self.p_G
            eu = (rel * R_G[:, :, 1]).sum(-1)
            ev = (rel * R_G[:, :, 2]).sum(-1)
            bw = self.p.cam.target_width if self.p.cam.target_width is not None else self.p.gate.width
            bh = self.p.cam.target_height if self.p.cam.target_height is not None else self.p.gate.height
            return eu, ev, torch.minimum(bw / 2 - eu.abs(), bh / 2 - ev.abs())
        if self.p.task.objective == 'impact':
            # Intentional point targeting: no fictitious gate-frame penalty.
            # Reference is the body centre, not a rotor or first contact point.
            rel = p-self.p_G
            eu = (rel*R_G[:,:,1]).sum(-1)
            ev = (rel*R_G[:,:,2]).sum(-1)
            radial = torch.stack((eu,ev),-1).norm(dim=-1)
            board = torch.minimum(self.p.gate.width/2-eu.abs(),self.p.gate.height/2-ev.abs())
            return eu,ev,torch.minimum(self.p.task.impact_tolerance-radial,board)
        a, r, ht = b.arm, b.prop_r, b.thickness / 2
        rel = p - self.p_G
        res = []
        for axis in (1, 2):                      # gate u then v
            d = R_G[:, :, axis]
            dx = (R_bw[:, :, 0] * d).sum(-1)
            dy = (R_bw[:, :, 1] * d).sum(-1)
            dz = (R_bw[:, :, 2] * d).sum(-1)
            if b.collision_box_side is not None:
                ext = b.collision_box_side / 2 * (dx.abs() + dy.abs()) + ht * dz.abs()
            else:
                ext = (a * (dx.abs() + dy.abs())
                       + r * (1.0 - dz * dz).clamp_min(1e-6).sqrt()
                       + ht * dz.abs())
            res.append(((rel * d).sum(-1), ext))
        (e_u, ext_u), (e_v, ext_v) = res
        m_u = self.p.gate.width / 2 - e_u.abs() - ext_u
        m_v = self.p.gate.height / 2 - e_v.abs() - ext_v
        return e_u, e_v, torch.minimum(m_u, m_v)


def _euler_to_R(rx, ry, rz):
    one = torch.ones_like(rx)
    zero = torch.zeros_like(rx)
    cz, sz = torch.cos(rz), torch.sin(rz)
    cy, sy = torch.cos(ry), torch.sin(ry)
    cx, sx = torch.cos(rx), torch.sin(rx)
    Rz = torch.stack([torch.stack([cz, -sz, zero], -1),
                      torch.stack([sz, cz, zero], -1),
                      torch.stack([zero, zero, one], -1)], dim=-2)
    Ry = torch.stack([torch.stack([cy, zero, sy], -1),
                      torch.stack([zero, one, zero], -1),
                      torch.stack([-sy, zero, cy], -1)], dim=-2)
    Rx = torch.stack([torch.stack([one, zero, zero], -1),
                      torch.stack([zero, cx, -sx], -1),
                      torch.stack([zero, sx, cx], -1)], dim=-2)
    return Rz @ Ry @ Rx
