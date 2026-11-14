"""Audit gap-task simulation assumptions; never trains or controls hardware.

Exit 1 with --strict if a checked contract is incompatible or unconfirmed.
Passing checks are not a certification of sim-to-real performance.
"""
import argparse
import dataclasses
import hashlib
import json
from pathlib import Path

import torch

from sim.env import GapEnv
from sim.params import load


def audit(p, n=4096, seed=20261113, measured_gate_mm=None):
    findings = []

    def add(level, code, detail):
        findings.append(dict(level=level, code=code, detail=detail))

    if p.task.objective != 'gap':
        add('error', 'objective', 'Not a gap-traversal task; excluded from gap audit.')
        return dict(findings=findings, sampled={}, ready_for_hardware_claim=False)
    if measured_gate_mm is None:
        add('error', 'gate_unconfirmed', 'Actual clear opening has not been supplied; configured gate is an assumption.')
    elif any(abs(v * 1000 - measured) > 1e-6 for v, measured in
             zip((p.gate.width, p.gate.height), measured_gate_mm)):
        add('error', 'gate_mismatch', 'Configured gate differs from the supplied clear opening.')
    if (p.cam.width, p.cam.height, p.cam.proc_width) != (640, 480, 640):
        add('error', 'camera_mode', 'Configured image/processing resolution differs from the current 640x480 RAW mode.')
    if abs(p.body.dt_ctrl - 1/70) > 1e-9:
        add('error', 'camera_cadence', 'Current hardware requests 70 Hz capture, inference and RC.')
    if abs(p.cam.tilt_deg-14) > 1e-9:
        add('error', 'camera_mount', 'Current camera mount is 14 degrees up; historical 12 degree experiments are not current hardware.')
    if p.task.observation_period_s is None or abs(p.task.observation_period_s - 1/30) > 1e-9:
        add('error', 'history_cadence', 'Deployed observation histories retain the trained 30 Hz physical intervals.')
    if p.cam.quad_features or p.task.thrust_feature:
        add('error', 'unavailable_features', 'Policy receives features unavailable in the current deployed frontend.')
    if p.cam.observation_contract != 'lamp':
        add('error', 'frontend_contract', 'Legacy aspect and invisible-target initialization differ from the lamp frontend.')
    if not p.task.dr:
        add('error', 'dynamics_disabled', 'Episode dynamics randomization is disabled.')
    if min(p.cam.px_noise, p.cam.corner_px_noise, p.cam.dropout_prob, p.task.sigma_v) <= 0:
        add('error', 'observation_noise', 'At least one existing observation-noise/dropout channel is disabled.')
    if not 0 <= p.cam.dropout_prob < 1:
        add('error', 'dropout_probability', 'Dropout probability must lie in [0, 1).')
    scales = dict(mass=(p.body.mass, p.task.dr_mass),
                  thrust_gain=(1., p.task.dr_thrust),
                  drag_scale=(1., p.task.dr_drag),
                  tau_scale=(1., p.task.dr_tau))
    if any(not 0 < frac < 1 for _, frac in scales.values()):
        add('error', 'dynamics_ranges', 'Each checked fractional dynamics range must be in (0, 1).')
        return dict(findings=findings, sampled={}, ready_for_hardware_claim=False)

    # Audit actual reset tensors, not merely the JSON dr flag. Preserve RNG state
    # so callers can use the audit without perturbing a subsequent experiment.
    with torch.random.fork_rng(devices=[]):
        torch.manual_seed(seed)
        env = GapEnv(p, 'cpu')
        obs = env.reset(n, informed_p=0., horizon=p.task.horizon)
        sampled = {}
        for name, (nominal, frac) in scales.items():
            x = env.dr[name]
            lo, hi = nominal * (1-frac), nominal * (1+frac)
            sampled[name] = dict(min=float(x.min()), max=float(x.max()),
                                 mean=float(x.mean()), std=float(x.std()),
                                 expected_bounds=[lo, hi])
            if not torch.isfinite(x).all() or (x < lo-1e-7).any() or (x > hi+1e-7).any():
                add('error', 'sample_bounds_'+name, 'Sampled dynamics are nonfinite or outside configured support.')
            if float(x.std()) < nominal * frac * .1:
                add('error', 'sample_spread_'+name, 'Actual reset has insufficient parameter variation.')
        total_delay = env.delay_extra + p.body.dt_ctrl
        sampled['represented_delay_s'] = dict(min=float(total_delay.min()), max=float(total_delay.max()))
        lo, hi = p.task.delay_s-p.task.delay_jitter_s, p.task.delay_s+p.task.delay_jitter_s
        if lo < p.body.dt_ctrl:
            add('error', 'delay_clipping', 'Configured delay is below the structural one-step minimum.')
        if p.task.delay_jitter_s <= 0:
            add('error', 'delay_constant', 'No episode latency variation is configured.')
        speed = env.s.v.norm(dim=-1)
        sampled['fresh_initial_speed_mps'] = dict(min=float(speed.min()), max=float(speed.max()),
            p50=float(speed.quantile(.5)), p95=float(speed.quantile(.95)),
            per_axis_limit=p.task.v0_max)
        invisible = obs[:, 8] < .5
        leaked = invisible & ((obs[:, 6:8].abs().sum(-1) > 0) | (obs[:, 9].abs() > 0))
        sampled['cold_invisible'] = int(invisible.sum())
        sampled['cold_invisible_non_neutral'] = int(leaked.sum())
        if leaked.any():
            add('error', 'cold_start_truth', 'Invisible targets initialize held bearing/range with geometry truth.')
        ideal = env.perc.observe(env.s.p, env.s.q, env.p_G, env.R_G, noise=False)
        if torch.equal(env.feat['uv'], ideal['uv']) and torch.equal(env.feat['z_est'], ideal['z_est']):
            add('warning', 'reset_noiseless', 'Reset seeds the first frame without detector noise/dropout.')
        mid = GapEnv(p, 'cpu')
        mid.reset(n, informed_p=1., horizon=p.task.horizon)
        speed_mid = mid.s.v.norm(dim=-1)
        sampled['analytic_informed_initial_speed_mps'] = dict(
            min=float(speed_mid.min()), max=float(speed_mid.max()),
            p50=float(speed_mid.quantile(.5)), p95=float(speed_mid.quantile(.95)))
        sampled['speed_contract'] = dict(working_speed_mps=p.task.v_work,
            soft_cost_speed_mps=p.task.v_cap, hard_velocity_limiter=False,
            mid_approach_reset_probability=p.task.ir_p,
            note='Reset samples only, not measured approach speeds or policy rollout coverage.')

    # These omissions are established by inspection of sim/camera.py,
    # sim/env.py and sim/quad.py. They are not simulated by pixel white noise.
    add('warning', 'image_model', 'No rendered/recorded-image detector evaluation: illumination, blur, glare, occlusion and false detections are unvalidated.')
    add('warning', 'temporal_channels', 'Dropout is independent per frame; latency varies per episode. Burst loss and timestamp jitter are not represented.')
    add('warning', 'fixed_calibration', 'Intrinsics, camera extrinsics and IMU attitude/rate bias are not randomized. Current RAW intrinsics are bench-calibrated, not approved for policy takeover.')
    add('warning', 'unmodeled_forces', 'Wind/gusts and battery voltage evolution within an episode are not represented.')
    add('warning', 'uncalibrated_ranges', 'Parameter spread is assumed; it has not been validated as coverage of measured hardware variation.')
    add('warning', 'collision_scope', 'Gap collision uses a footprint at the centre-plane crossing; it is not a continuous swept-volume frame-contact test.')
    add('warning', 'speed_coverage', 'Low-speed fresh starts and analytic informed starts do not establish coverage of actual approach speeds. v_cap is a cost threshold, not a hard limit; speed-stratified rollout outcomes are unvalidated.')
    add('warning', 'initial_attitude', 'Fresh and analytic informed starts are level with zero angular rates; disturbed roll/pitch/rate initial conditions are not covered.')
    return dict(findings=findings, sampled=sampled, ready_for_hardware_claim=False)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cfg', required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--n', type=int, default=4096)
    ap.add_argument('--seed', type=int, default=20261113)
    ap.add_argument('--measured-gate-mm', nargs=2, type=float, metavar=('WIDTH', 'HEIGHT'))
    ap.add_argument('--strict', action='store_true')
    args = ap.parse_args()
    if args.n < 128:
        ap.error('--n must be at least 128')
    if args.measured_gate_mm is not None and min(args.measured_gate_mm) <= 0:
        ap.error('measured clear opening must be positive')
    p = load(args.cfg)
    result = audit(p, args.n, args.seed, args.measured_gate_mm)
    sources = ['tools/audit_gap_domains.py', 'sim/params.py', 'sim/env.py', 'sim/camera.py', 'sim/quad.py']
    result.update(cfg=args.cfg, effective_cfg=dataclasses.asdict(p), seed=args.seed, n=args.n,
                  measured_gate_mm=args.measured_gate_mm,
                  source_sha256={s: hashlib.sha256(Path(s).read_bytes()).hexdigest() for s in sources})
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    for f in result['findings']:
        print(f"{f['level'].upper()}: {f['code']}: {f['detail']}")
    if args.strict and any(f['level'] == 'error' for f in result['findings']):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
