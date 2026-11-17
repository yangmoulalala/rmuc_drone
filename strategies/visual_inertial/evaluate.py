"""Validation-only visual-inertial controller; separates sensor simulation from control."""
import argparse
import dataclasses
import hashlib
import json
from pathlib import Path

import torch

from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.temporal_policy import TemporalPolicy
from strategies.visual_inertial.controller import VisualInertialController, MultiHypothesisController


class SensorSimulator:
    """Only this generator can read dynamics to synthesize an accelerometer.

    Pixel samples are exactly the noisy physical lamp projections already used
    by the camera's current range proxy. No true position, velocity, normal or
    randomized plant parameter is handed to the controller.
    """
    def __init__(self, env, seed, nav_velocity=False, nav_sigma=None):
        self.gen = torch.Generator(device=env.device).manual_seed(seed+500000)
        self.previous_v = env.s.v.clone()
        self.bias = (torch.rand(env.n, 3, device=env.device, generator=self.gen)*2-1)*env.p.task.accel_bias
        self.nav_velocity = nav_velocity
        self.nav_sigma = float(env.p.task.sigma_v if nav_sigma is None else nav_sigma)
        self.k = 0
        self.nav = torch.zeros_like(self.previous_v)
        self.nav_bias = (torch.rand(env.n, 3, device=env.device, generator=self.gen)*2-1)*.02

    def read(self, env):
        R = quat_to_R(env.s.q)
        acc = (env.s.v-self.previous_v)/env.p.body.dt_ctrl
        acc[:, 2] += 9.81
        self.previous_v = env.s.v.clone()
        specific = (R.transpose(-1, -2) @ acc.unsqueeze(-1)).squeeze(-1)
        specific += self.bias + torch.randn(specific.shape, device=env.device, generator=self.gen)*env.p.task.accel_noise
        packet = dict(specific_force=specific,
                    lamp_px=env.feat['lamp_endpoints_px'].clone(),
                    lamp_valid=env.feat['lamp_endpoints_valid'].clone(),
                    voltage=env.dr['voltage'].clone())
        if self.nav_velocity:
            new = self.k % 4 == 0
            if new:
                self.nav = (R.transpose(-1, -2) @ env.s.v.unsqueeze(-1)).squeeze(-1)
                self.nav += self.nav_bias + torch.randn(self.nav.shape, device=env.device, generator=self.gen)*self.nav_sigma
            packet.update(nav_velocity_body=self.nav.clone(), nav_new=new, nav_sigma=self.nav_sigma)
        self.k += 1
        return packet


@torch.no_grad()
def run(p, ck, n, seed, speed, switch_range, nav_velocity=False, multiple=False,
        nav_sigma=None, min_seen=20):
    env = GapEnv(p, 'cuda')
    torch.manual_seed(seed)
    gen = torch.Generator(device='cuda').manual_seed(seed)
    obs = env.reset(n, gen=gen, informed_p=0., horizon=p.task.horizon)
    actor = TemporalPolicy(hidden=ck['hidden'], history_indices=ck['history_indices'],
                           history_delays=ck['history_delays']).cuda()
    actor.load_state_dict(ck['state_dict'])
    cls = MultiHypothesisController if multiple else VisualInertialController
    controller = cls(p, speed=speed, switch_range=switch_range, min_seen=min_seen)
    sensor = SensorSimulator(env, seed, nav_velocity=nav_velocity, nav_sigma=nav_sigma)
    diagnostics = []
    terminal = []
    for k in range(p.task.horizon):
        packet = sensor.read(env)
        fallback = actor.act(env, obs)
        action = controller.control(obs, packet, fallback)
        if k % 70 == 0:
            live = ~env.done & controller.active
            if live.any():
                # Diagnostics read truth only after the action was computed.
                real_r = controller.R @ (quat_to_R(env.s.q).transpose(-1, -2) @
                           (env.p_G-env.s.p).unsqueeze(-1))
                error = controller.r-real_r.squeeze(-1)
                normal_b = (quat_to_R(env.s.q).transpose(-1, -2) @ env.R_G[:, :, 0:1])
                normal = (controller.R @ normal_b).squeeze(-1)
                normal_error = torch.acos((normal*controller.gate[:, :, 0]).sum(-1).clamp(-1, 1))*180/torch.pi
                diagnostics.append(dict(step=k, active=int(live.sum()),
                    visible=int((live & packet['lamp_valid']).sum()),
                    position_rmse_mm=float(error[live].square().mean().sqrt()*1000),
                    position_median_mm=float(error[live].norm(dim=-1).median()*1000),
                    normal_median_deg=float(normal_error[live].median())))
        previous_p, previous_d = env.s.p, env.d_prev
        obs, _, done, info = env.step(action)
        if done.any():
            alpha = (previous_d/(previous_d-env.d_prev).clamp_min(1e-6)).clamp(0, 1)
            cross = previous_p+alpha[:, None]*(env.s.p-previous_p)
            eu, ev, margin = env._aperture(cross, env.R_G, quat_to_R(env.s.q))
            for j in done.nonzero().flatten().tolist():
                terminal.append(dict(episode=j, success=bool(info['success'][j]),
                    collision=bool(info['hit'][j]), timeout=bool(info['timeout'][j]),
                    committed=bool(controller.commit[j]), step=k,
                    eu_mm=float(eu[j]*1000), ev_mm=float(ev[j]*1000), margin_mm=float(margin[j]*1000)))
        if env.done.all():
            break
    s = env.stat
    return dict(seed=seed, n=n, speed=speed, switch_range=switch_range, nav_velocity=nav_velocity,
                nav_sigma=sensor.nav_sigma if nav_velocity else None, multiple=multiple,
                min_seen=min_seen,
                success=float(s['success'].sum()/n), collision=float(s['collision'].sum()/n),
                timeout=float(s['timeout'].sum()/n), switched=int(controller.active.sum()),
                diagnostics=diagnostics, terminal=terminal)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--n', type=int, default=512)
    ap.add_argument('--speed', type=float, nargs='+', default=[1.25])
    ap.add_argument('--switch-range', type=float, nargs='+', default=[2.])
    ap.add_argument('--nav-velocity', action=argparse.BooleanOptionalAction, default=True, help='Assumed existing MTF02/nav sensor, sigma=.05m/s, bias=.02m/s, 17.5Hz')
    ap.add_argument('--multiple', action=argparse.BooleanOptionalAction, default=True, help='27 competing visual pose beliefs')
    ap.add_argument('--nav-sigma', type=float, help='Assumed navigation-velocity standard deviation; defaults to cfg.sigma_v')
    ap.add_argument('--seeds', type=int, nargs='+', default=[1234])
    ap.add_argument('--min-seen', type=int, nargs='+', default=[20])
    ap.add_argument('--out', type=Path, default=Path('work/visual-inertial/evaluation.json'))
    args = ap.parse_args()
    torch.set_num_threads(4)
    p = load('cfg/hardware-current.json')
    ck = torch.load('strategies/visual_inertial/best/policy.pt', weights_only=False, map_location='cuda')
    rows = []
    for seed in args.seeds:
        for switch_range in args.switch_range:
            for min_seen in args.min_seen:
                for speed in args.speed:
                    row = run(p, ck, args.n, seed, speed, switch_range,
                              args.nav_velocity, args.multiple, args.nav_sigma, min_seen)
                    rows.append(row)
                    print(json.dumps({k: v for k, v in row.items() if k not in ('diagnostics', 'terminal')}), flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(dict(selection_seed=1234, cfg='cfg/hardware-current.json',
        effective_cfg=dataclasses.asdict(p), sensor_contract='noisy lamp endpoints + gyro/gravity/specific-force/voltage',
        results=rows), indent=2)+'\n')


if __name__ == '__main__':
    main()
