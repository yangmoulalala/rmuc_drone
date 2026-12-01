"""Causal visual-inertial gate estimation and adaptive geometric control.

The estimator/controller accepts a sensor packet, never a simulator object.
Four noisy lamp endpoints constrain a known 135mm x 56mm marker. An error-state
EKF fuses these pixels with gyro, gravity and specific-force IMU measurements.
The pose is expressed in an arbitrary initial-heading frame, not global yaw.
"""
from __future__ import annotations

import math
import torch

from sim.camera import rotation_matrices
from sim.quad import quat_exp, quat_to_R


def skew(v):
    x, y, z = v.unbind(-1)
    zero = torch.zeros_like(x)
    return torch.stack((zero, -z, y, z, zero, -x, -y, x, zero), -1).reshape(*v.shape[:-1], 3, 3)


def euler_matrix(roll, pitch, yaw):
    from sim.env import _euler_to_R
    return _euler_to_R(roll, pitch, yaw)


class VisualInertialController:
    def __init__(self, p, *, speed=.8, switch_range=3., min_seen=20, pixel_noise=None,
                 huber_delta=5.0, rice_adapt=False):
        self.p, self.speed, self.switch_range = p, speed, switch_range
        self.min_seen = min_seen
        self.pixel_noise = pixel_noise or p.cam.corner_px_noise
        self.huber_delta = huber_delta
        self.rice_adapt = rice_adapt
        self.initialized = False

    def reset(self, obs):
        n, device, dtype = len(obs), obs.device, obs.dtype
        self.Rbc = rotation_matrices(self.p.cam.tilt_deg, device, dtype)
        self.tbc = obs.new_tensor([self.p.cam.offset_x, 0., self.p.cam.offset_z])
        self.points = obs.new_tensor([[0, 1, -1], [0, 1, 1], [0, -1, 1], [0, -1, -1]])
        self.points[:, 1] *= self.p.cam.target_width/2
        self.points[:, 2] *= self.p.cam.lamp_length/2
        self.yaw = obs.new_zeros(n)
        self.last_yaw_rate = obs.new_zeros(n)
        self.R = torch.eye(3, device=device, dtype=dtype).expand(n, 3, 3).clone()
        self.r = obs.new_zeros(n, 3)
        self.v = obs.new_zeros(n, 3)
        self.gate = self.R.clone()
        self.bias = obs.new_zeros(n, 3)
        self.P = torch.diag(obs.new_tensor([2., 2., 2., 4., 4., 4., .2, .2, .2,
                                           .03, .03, .03])).expand(n, 12, 12).clone()
        self.eye = torch.eye(12, device=device, dtype=dtype).expand(n, 12, 12)
        self.seen = torch.zeros(n, dtype=torch.long, device=device)
        self.active = torch.zeros(n, dtype=torch.bool, device=device)
        self.commit = torch.zeros(n, dtype=torch.bool, device=device)
        self.settled = obs.new_zeros(n)
        self.gain = obs.new_ones(n)
        self.force = obs.new_full((n,), self.p.body.mass*9.81)
        length = max(2, math.ceil(self.p.task.delay_s/self.p.body.dt_ctrl)+1)
        self.commands = self.force[:, None].expand(n, length).clone()
        self.prev_res = obs.new_zeros(n, 8)
        self.prev2_res = obs.new_zeros(n, 8)
        self.res_streak = torch.zeros(n, dtype=torch.long, device=device)
        self.rice_sigma_px = obs.new_full((n,), float(self.pixel_noise))
        self.outliers_rejected = torch.zeros(n, dtype=torch.long, device=device)
        self.steps = 0
        self.initialized = True

    def rectify_pixels(self, pixels):
        """Invert the camera's Brown-Conrady RAW-pixel distortion."""
        cam = self.p.cam
        xd, yd = (pixels[..., 0]-cam.cx)/cam.fx, (pixels[..., 1]-cam.cy)/cam.fy
        x, y = xd.clone(), yd.clone()
        k1, k2, p1, p2, k3 = (pixels.new_tensor(v) for v in cam.distortion)
        for _ in range(8):
            r2 = x.square()+y.square()
            r4 = r2.square()
            radial = 1+k1*r2+k2*r4+k3*r4*r2
            grad = k1+2*k2*r2+3*k3*r4
            ex = x*radial+2*p1*x*y+p2*(r2+2*x.square())-xd
            ey = y*radial+p1*(r2+2*y.square())+2*p2*x*y-yd
            j11 = radial+2*x.square()*grad+2*p1*y+6*p2*x
            j12 = 2*x*y*grad+2*p1*x+2*p2*y
            j22 = radial+2*y.square()*grad+6*p1*y+2*p2*x
            det = (j11*j22-j12.square()).clamp_min(1e-7)
            x -= (j22*ex-j12*ey)/det
            y -= (j11*ey-j12*ex)/det
        return torch.stack((cam.fx*x+cam.cx, cam.fy*y+cam.cy), -1)

    @torch.no_grad()
    def estimate(self, obs, packet):
        if not self.initialized:
            self.reset(obs)
        dt = self.p.body.dt_ctrl
        g, w = obs[:, :3], obs[:, 3:6]*10
        roll = torch.atan2(-g[:, 1], -g[:, 2])
        # In FLU, Rz*Ry*Rx maps gravity into g_b.x=sin(pitch).
        pitch = torch.asin(g[:, 0].clamp(-.9999, .9999))
        yaw_rate = (w[:, 1]*roll.sin()+w[:, 2]*roll.cos())/pitch.cos().clamp_min(.2)
        self.yaw += .5*(self.last_yaw_rate+yaw_rate)*dt
        self.last_yaw_rate = yaw_rate
        self.R = euler_matrix(roll, pitch, self.yaw)
        a = (self.R @ (packet['specific_force']-self.bias).unsqueeze(-1)).squeeze(-1)
        a[:, 2] -= 9.81
        self.r -= self.v*dt + .5*a*dt*dt
        self.v += a*dt
        F = self.eye.clone()
        F[:, :3, 3:6] = -dt*torch.eye(3, device=obs.device)
        F[:, :3, 9:12] = .5*dt*dt*self.R
        F[:, 3:6, 9:12] = -dt*self.R
        Q = obs.new_tensor([1e-7]*3+[max(self.p.task.accel_noise**2*dt*dt, 1e-6)]*3+
                           [1e-5]*3+[1e-8]*3)
        self.P = F @ self.P @ F.transpose(-1, -2) + torch.diag(Q)
        if 'nav_velocity_body' in packet and packet['nav_new']:
            # Optional existing optical-flow/navigation velocity sensor. Its
            # accuracy/cadence are explicit assumptions in the experiment.
            measured_v = (self.R @ packet['nav_velocity_body'].unsqueeze(-1)).squeeze(-1)
            Hv = obs.new_zeros(len(obs), 3, 12)
            Hv[:, :, 3:6] = torch.eye(3, device=obs.device)
            Sv = Hv @ self.P @ Hv.transpose(-1, -2) + packet['nav_sigma']**2*torch.eye(3, device=obs.device)
            Kv = torch.linalg.solve(Sv, Hv @ self.P).transpose(-1, -2)
            dv = (Kv @ (measured_v-self.v).unsqueeze(-1)).squeeze(-1)
            self.r += dv[:, :3]
            self.v += dv[:, 3:6]
            self.bias += dv[:, 9:12]
            IKv = self.eye-Kv @ Hv
            self.P = IKv @ self.P @ IKv.transpose(-1, -2) + packet['nav_sigma']**2*(Kv @ Kv.transpose(-1, -2))
        pixels, valid = self.rectify_pixels(packet['lamp_px']), packet['lamp_valid']
        length = .5*((pixels[:, 0]-pixels[:, 1]).norm(dim=-1)+
                     (pixels[:, 2]-pixels[:, 3]).norm(dim=-1))
        valid = valid & (length >= 8.)
        first = valid & (self.seen == 0)
        r0 = (self.R @ (obs[:, 35:38]+self.tbc).unsqueeze(-1)).squeeze(-1)
        self.r[first] = r0[first]
        if 'nav_velocity_body' not in packet:
            self.v[first] = 0
        normal = -r0.clone()
        normal[:, 2] = 0
        normal /= normal.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        up = torch.zeros_like(normal); up[:, 2] = 1
        lateral = torch.linalg.cross(up, normal, dim=-1)
        self.gate[first] = torch.stack((normal, lateral, up), -1)[first]
        if hasattr(self, 'initial_yaw'):
            delta = (self.initial_yaw[:, None]*up+self.initial_pitch[:, None]*lateral+
                     self.initial_roll[:, None]*normal)
            self.gate[first] = (quat_to_R(quat_exp(delta, 1.)) @ self.gate)[first]
        self.seen += valid.long()

        offsets = torch.einsum('nij,kj->nki', self.gate, self.points)
        Rc = self.Rbc.T @ self.R.transpose(-1, -2)
        camera = torch.einsum('nij,nkj->nki', Rc, self.r[:, None]+offsets)
        camera -= self.Rbc.T @ self.tbc
        X, Y, Z = camera.unbind(-1)
        z = Z.clamp_min(.05)
        cam = self.p.cam
        prediction = torch.stack((cam.fx*X/z+cam.cx, cam.fy*Y/z+cam.cy), -1)
        J = obs.new_zeros(len(obs), 4, 2, 3)
        J[:, :, 0, 0] = cam.fx/z
        J[:, :, 0, 2] = -cam.fx*X/z.square()
        J[:, :, 1, 1] = cam.fy/z
        J[:, :, 1, 2] = -cam.fy*Y/z.square()
        Hr = J @ Rc[:, None]
        Hrot = -Hr @ skew(offsets)
        H = obs.new_zeros(len(obs), 4, 2, 12)
        H[:, :, :, :3] = Hr
        H[:, :, :, 6:9] = Hrot
        H = H.flatten(1, 2)
        residual = (pixels-prediction).flatten(1)
        valid &= (Z > .1).all(-1) & torch.isfinite(residual).all(-1)
        # Numerical conditioning is protected even for rows not yet visible.
        H[~valid] = 0
        residual[~valid] = 0
        r_var = (self.rice_sigma_px ** 2)[:, None]  # (n, 1)
        eye8 = torch.eye(8, device=obs.device, dtype=obs.dtype)
        innovation = H @ self.P @ H.transpose(-1, -2) + r_var.unsqueeze(-1) * eye8
        solved = torch.linalg.solve(innovation, residual.unsqueeze(-1)).squeeze(-1)
        nis = (residual * solved).sum(-1)
        self.innovation_loglikelihood = -.5 * (nis + torch.linalg.slogdet(innovation).logabsdet)
        self.innovation_loglikelihood[~valid] = 0

        if self.huber_delta is not None:
            s_diag = innovation.diagonal(dim1=-2, dim2=-1).clamp_min(1e-6).sqrt()
            std_res = residual.abs() / s_diag
            mature = self.seen >= 10
            # Redescending M-estimator variance inflation (1 inside delta,
            # quadratic (|z|/delta)^2 outside): suppresses single-frame
            # reflection spikes without hard-zero lockout during close approach.
            ratio = (std_res / float(self.huber_delta)).clamp_min(1.0)
            rob_scale = torch.where(mature[:, None], ratio.square(), torch.ones_like(ratio))
            self.outliers_rejected += (valid & mature & (std_res.max(dim=-1).values > 10.0)).long()
            r_diag = r_var * rob_scale
            R_mat = torch.diag_embed(r_diag)
            S_rob = H @ self.P @ H.transpose(-1, -2) + R_mat
            K = torch.linalg.solve(S_rob, H @ self.P).transpose(-1, -2)
            correction = (K @ residual.unsqueeze(-1)).squeeze(-1)
            self.r += correction[:, :3]
            self.v += correction[:, 3:6]
            rotation = correction[:, 6:9]
            rotation *= (.15/rotation.norm(dim=-1, keepdim=True).clamp_min(.15))
            self.gate = quat_to_R(quat_exp(rotation, 1.)) @ self.gate
            self.bias += correction[:, 9:12]
            self.bias.clamp_(-.5, .5)
            IKH = self.eye-K @ H
            self.P = IKH @ self.P @ IKH.transpose(-1, -2) + (K * r_diag[:, None, :]) @ K.transpose(-1, -2)
            self.P = .5*(self.P+self.P.transpose(-1, -2))
        else:
            K = torch.linalg.solve(innovation, H @ self.P).transpose(-1, -2)
            correction = (K @ residual.unsqueeze(-1)).squeeze(-1)
            self.r += correction[:, :3]
            self.v += correction[:, 3:6]
            rotation = correction[:, 6:9]
            rotation *= (.15/rotation.norm(dim=-1, keepdim=True).clamp_min(.15))
            self.gate = quat_to_R(quat_exp(rotation, 1.)) @ self.gate
            self.bias += correction[:, 9:12]
            self.bias.clamp_(-.5, .5)
            IKH = self.eye-K @ H
            self.P = IKH @ self.P @ IKH.transpose(-1, -2) + (K * r_var[:, None, :]) @ K.transpose(-1, -2)
            self.P = .5*(self.P+self.P.transpose(-1, -2))

        if self.rice_adapt:
            # Optional online Rice 2nd-difference noise estimator on innovation
            # residuals for uncalibrated/high-vibration deployments.
            inlier = valid & (nis < 200.0)
            d2 = (residual - 2.0 * self.prev_res + self.prev2_res) / math.sqrt(6.0)
            d2_rms = d2.square().mean(dim=-1).sqrt()
            clean = inlier & (self.seen >= 10) & (self.res_streak >= 2) & (d2_rms < 5.0 * self.rice_sigma_px)
            target_sig = d2_rms.clamp(float(self.pixel_noise), 3.5 * float(self.pixel_noise))
            self.rice_sigma_px = torch.where(
                clean, 0.85 * self.rice_sigma_px + 0.15 * target_sig, self.rice_sigma_px
            )
            self.prev2_res = torch.where(inlier[:, None], self.prev_res, self.prev2_res)
            self.prev_res = torch.where(inlier[:, None], residual, self.prev_res)
            self.res_streak = torch.where(inlier, self.res_streak + 1, torch.zeros_like(self.res_streak))

        # Causal motor predictor uses the full nominal 55ms queue at 70Hz.
        # The old two-command prototype truncated this delay at 2 frames.
        delay_steps = max(0., self.p.task.delay_s/dt-1)
        whole = int(math.floor(delay_steps))
        fraction = delay_steps-whole
        new = self.commands[:, -1-whole]
        old = self.commands[:, -2-whole]
        h = dt/self.p.body.n_sub
        for j in range(self.p.body.n_sub):
            command = old if j/self.p.body.n_sub < fraction else new
            self.force += min(1., h/self.p.body.tau_thrust)*(command-self.force)
        vb = (self.R.transpose(-1, -2) @ self.v.unsqueeze(-1)).squeeze(-1)
        drag_z = -self.p.body.drag_c1*vb[:, 2]-self.p.body.drag_c2*vb[:, 2].abs()*vb[:, 2]
        measured = packet['specific_force'][:, 2]-self.bias[:, 2]-drag_z
        sample = (measured/(self.force/self.p.body.mass).clamp_min(2.)).clamp(.7, 1.4)
        self.gain += .06*(sample-self.gain)
        self.active |= (self.seen >= self.min_seen) & (self.r.norm(dim=-1) < self.switch_range)
        self.steps += 1

    @torch.no_grad()
    def control(self, obs, packet, fallback):
        self.estimate(obs, packet)
        p, R, gate = self.p, self.R, self.gate
        normal, lateral, vertical = gate.unbind(-1)
        position = -self.r
        d = (position*normal).sum(-1)
        eu, ev = (position*lateral).sum(-1), (position*vertical).sum(-1)
        vu, vv = (self.v*lateral).sum(-1), (self.v*vertical).sum(-1)
        vf = -(self.v*normal).sum(-1)
        # Rendezvous on the normal before committing. Turning toward a hidden
        # normal while still off-axis otherwise throws the target out of FoV.
        horizontal = normal.clone()
        horizontal[:, 2] = 0
        horizontal /= horizontal.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        # A tilted gate normal can put a hovering vehicle above the target,
        # outside the up-tilted camera's lower FoV. Hold at target altitude.
        waypoint = .8*horizontal
        # Hover below the target so its bearing follows the 14-degree optical
        # axis. Level-height braking pitches the camera upward and loses both
        # lamps in this narrow-FoV hardware profile.
        waypoint[:, 2] -= .8*math.tan(math.radians(self.p.cam.tilt_deg))
        waypoint_error = waypoint-position
        ready = (waypoint_error.norm(dim=-1) < .035) & (self.v.norm(dim=-1) < .15)
        self.settled = torch.where(ready, self.settled+p.body.dt_ctrl, torch.zeros_like(d))
        self.commit |= self.settled > .25
        rendezvous = 1.5*waypoint_error
        rendezvous *= (1.5/rendezvous.norm(dim=-1, keepdim=True).clamp_min(1.5))
        speed = torch.full_like(d, self.speed)
        tgo = d.clamp_min(.02)/speed
        crossing = ((-eu/tgo).clamp(-1, 1)[:, None]*lateral +
                    (-ev/tgo).clamp(-1, 1)[:, None]*vertical-speed[:, None]*normal)
        velocity_target = torch.where(self.commit[:, None], crossing, rendezvous)
        desired = (velocity_target-self.v)/.22
        desired *= 3.5/desired.norm(dim=-1, keepdim=True).clamp_min(3.5)
        desired[:, 2] += 9.81
        force = desired.norm(dim=-1).clamp_min(1e-3)
        zb = desired/force[:, None]
        aim = self.r/self.r.norm(dim=-1, keepdim=True).clamp_min(1e-3)
        aim = torch.where(self.commit[:, None], -normal, aim)
        xb = aim-(zb*aim).sum(-1, keepdim=True)*zb
        xb /= xb.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        yb = torch.linalg.cross(zb, xb, dim=-1)
        yb /= yb.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        xb = torch.linalg.cross(yb, zb, dim=-1)
        Rd = torch.stack((xb, yb, zb), -1)
        Re = Rd.transpose(-1, -2) @ R
        error = torch.stack((Re[:, 2, 1]-Re[:, 1, 2], Re[:, 0, 2]-Re[:, 2, 0],
                             Re[:, 1, 0]-Re[:, 0, 1]), -1)
        rates = -5*error-.35*obs[:, 3:6]*10
        T = force*p.body.mass*(zb*R[:, :, 2]).sum(-1).clamp_min(.2)/self.gain.clamp(.7, 1.4)
        action = torch.cat(((2*T/p.body.max_thrust-1)[:, None], rates/p.body.max_rate), -1).clamp(-1, 1)
        action = torch.where(self.active[:, None], action, fallback)
        # Voltage is measurable telemetry, not randomized mass/thrust truth.
        cap = p.thrust.tail_full_thrust*(packet['voltage']/p.thrust.reference_voltage)**2
        executed = torch.minimum((action[:, 0]+1)*.5*p.body.max_thrust, cap)
        self.commands = torch.cat((self.commands[:, 1:], executed[:, None]), 1)
        return action


class MultiHypothesisController:
    """Twenty-seven causal pose beliefs avoid committing to one planar pose.

    All hypotheses receive exactly the same pixels/IMU and executed actions.
    Predictive pixel likelihood selects a belief, without simulator truth.
    """
    def __init__(self, p, **kwargs):
        self.p = p
        self.estimator = VisualInertialController(p, **kwargs)
        self.modes = 27
        self.n = None

    def __getattr__(self, name):
        if name in ('r', 'v', 'R', 'gate', 'gain', 'active', 'commit', 'seen', 'settled', 'bias'):
            value = getattr(self.estimator, name)
            shaped = value.reshape(self.n, self.modes, *value.shape[1:])
            return shaped[torch.arange(self.n, device=value.device), self.choice]
        raise AttributeError(name)

    @torch.no_grad()
    def control(self, obs, packet, fallback):
        if self.n is None:
            self.n = len(obs)
            self.choice = torch.full((self.n,), 13, dtype=torch.long, device=obs.device)
            self.scores = obs.new_zeros(self.n, self.modes)
            yaw = obs.new_tensor([-.35, 0., .35])
            pitch = obs.new_tensor([-.2, 0., .2])
            roll = obs.new_tensor([-.2, 0., .2])
            grid = torch.cartesian_prod(yaw, pitch, roll)
            self.estimator.initial_yaw = grid[:, 0].repeat(self.n)
            self.estimator.initial_pitch = grid[:, 1].repeat(self.n)
            self.estimator.initial_roll = grid[:, 2].repeat(self.n)
        expanded = {k: v.repeat_interleave(self.modes, 0) if torch.is_tensor(v) else v
                    for k, v in packet.items()}
        actions = self.estimator.control(obs.repeat_interleave(self.modes, 0), expanded,
                                         fallback.repeat_interleave(self.modes, 0))
        ll = self.estimator.innovation_loglikelihood.reshape(self.n, self.modes)
        self.scores = .98*self.scores + ll.clamp(-100, 100)
        best = self.scores.argmax(-1)
        index = torch.arange(self.n, device=obs.device)
        switch = self.scores[index, best] > self.scores[index, self.choice] + 1.
        self.choice = torch.where(switch, best, self.choice)
        action = actions.reshape(self.n, self.modes, 4)[index, self.choice]
        # Motor estimation must follow the single command actually executed,
        # not the hypothetical commands proposed by the unselected beliefs.
        cap = self.p.thrust.tail_full_thrust*(packet['voltage']/self.p.thrust.reference_voltage)**2
        executed = torch.minimum((action[:, 0]+1)*.5*self.p.body.max_thrust, cap)
        self.estimator.commands[:, -1] = executed.repeat_interleave(self.modes)
        committed = self.estimator.commit.reshape(self.n, self.modes)
        committed[:] = committed[index, self.choice][:, None]
        return action
