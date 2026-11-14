"""Record full closed-loop rollouts for 3D replay.

This runs the REAL policy in the REAL GapEnv (fresh start, full horizon, the
same protocol as the held-out evaluation) and dumps every frame the replay
needs.  Nothing here is a re-implementation of the simulator: positions come
from env.s.p, the gate from env.p_G / env.R_G, the perceived quad from
env.perc, and the margin from env._aperture.  tools/check_replay.py asserts
that the outcome counts match train/bptt.py evaluate() bit for bit.

    python tools/replay.py --ckpt runs/h192near_r22.pt --n 24 --out runs/replay.json
    python tools/build_replay.py                      # -> runs/replay.html

Frames are stored in the GATE frame: x = along the gate normal (distance to
the plane, positive before crossing), y = gate u (right), z = gate v (up).
That is the frame the task is defined in, so "x=0" is the gate plane and the
aperture is |y|,|z| < 0.07.
"""
import argparse
import json
import math
import os
import sys
import dataclasses
import hashlib
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

from sim.env import GapEnv
from sim.camera import sensor_pixels
from sim.expert import expert_action
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy
from train.temporal_policy import TemporalPolicy


def rnd(x, k=4):
    return round(float(x), k)


def hull(points):
    """Convex hull of projected support points, returned in mm."""
    points = sorted(set(tuple(p) for p in points))
    def turn(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    lower, upper = [], []
    for point in points:
        while len(lower) > 1 and turn(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    for point in reversed(points):
        while len(upper) > 1 and turn(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return [[rnd(y, 3), rnd(z, 3)] for y, z in lower[:-1]+upper[:-1]]


def silhouette(Rgb, body, nang=64):
    """Exact box projection, or sampled support-point hull for legacy discs.

    h(d)*d is NOT a silhouette boundary. Project all eight hardware-box
    vertices instead. Historical disc outlines use actual support points.
    """
    if body.collision_box_side is not None:
        side, ht = body.collision_box_side/2, body.thickness/2
        return hull([[1000*sum(Rgb[j][k]*v for k, v in enumerate((sx*side, sy*side, sz*ht)))
                      for j in (1, 2)] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    a, r, ht = body.arm, body.prop_r, body.thickness / 2
    # Rgb[j][k] = component of body axis k along gate axis j, so body axis k
    # expressed in the gate frame is column k:
    xb = [Rgb[j][0] for j in range(3)]
    yb = [Rgb[j][1] for j in range(3)]
    zb = [Rgb[j][2] for j in range(3)]
    pts = []
    for i in range(nang):
        th = 2 * math.pi * i / nang
        dy, dz = math.cos(th), math.sin(th)          # direction in the gate plane
        dxb = dy * xb[1] + dz * xb[2]
        dyb = dy * yb[1] + dz * yb[2]
        dzb = dy * zb[1] + dz * zb[2]
        norm = max(math.hypot(dxb, dyb), 1e-9)
        support = [math.copysign(a, dxb)+r*dxb/norm,
                   math.copysign(a, dyb)+r*dyb/norm, math.copysign(ht, dzb)]
        pts.append([1000*sum(Rgb[j][k]*support[k] for k in range(3)) for j in (1, 2)])
    return hull(pts)


def load_policy(path, dev):
    ck = torch.load(path, map_location=dev, weights_only=False)
    if ck.get('architecture') == 'temporal':
        pol = TemporalPolicy(hidden=ck['hidden'], history_indices=ck['history_indices'],
                             history_delays=ck['history_delays']).to(dev)
    else:
        pol = Policy(hidden=ck.get('hidden', 96)).to(dev)
    pol.load_state_dict(ck['state_dict'])
    pol.eval()
    return pol, ck


@torch.no_grad()
def record(p, pol, dev, n, seed, dmin=1.5, dmax=15.0, max_frames=0):
    """Closed-loop episodes -> list of dicts (frames, outcome, cross)."""
    b = p.body
    env = GapEnv(p, dev)
    env._d_min, env._d_max = dmin, dmax
    gen = torch.Generator(device=dev).manual_seed(seed)
    torch.manual_seed(seed)                      # perception noise uses the global RNG
    obs = env.reset(n, gen=gen, informed_p=0.0, horizon=p.task.horizon)

    eps = [dict(id=i, frames=[], outcome="truncated", cross=None) for i in range(n)]
    H = max_frames or p.task.horizon

    for k in range(H):
        a = expert_action(env) if pol is None else (pol.act(env, obs) if isinstance(pol, TemporalPolicy) else pol(obs))
        # --- record the state BEFORE the step that consumes this observation
        s = env.s
        R_b = quat_to_R(s.q)
        # Use the same elementwise dot products as _aperture. CUDA einsum
        # matmul may use TF32, which can visibly disagree at millimetre scale.
        xyz = torch.stack([((s.p-env.p_G)*env.R_G[:, :, j]).sum(-1) for j in range(3)], -1)
        vb = torch.einsum("nji,nj->ni", R_b, s.v)                  # body frame
        Rgb = torch.stack([torch.stack([(env.R_G[:, :, j]*R_b[:, :, kk]).sum(-1)
                            for kk in range(3)], -1) for j in range(3)], 1)
        f = env.feat
        # Features contain rectified geometry; show RAW sensor coordinates.
        px, py = sensor_pixels(f['corners_px'][...,0], f['corners_px'][...,1], p.cam)
        eu, ev, mg = env._aperture(s.p, env.R_G, R_b)
        live = (~env.done).cpu().tolist()
        for i in range(n):
            if not live[i]:
                continue
            eps[i]["frames"].append(dict(
                t=rnd(env.t[i], 6),
                # gate frame, metres
                x=rnd(xyz[i, 0]), y=rnd(xyz[i, 1]), z=rnd(xyz[i, 2]),
                # Scene positions and orientations MUST share the gate frame.
                pw=[rnd(xyz[i, j], 6) for j in range(3)],
                world=[rnd(s.p[i, j], 6) for j in range(3)],
                # body axes in the gate frame (rows = gate axes), for rendering
                Rb=[[rnd(Rgb[i, j, kk], 5) for kk in range(3)] for j in range(3)],
                v=rnd(s.v[i].norm(), 3),
                vb=[rnd(vb[i, j], 3) for j in range(3)],
                w=[rnd(s.w[i, j], 3) for j in range(3)],
                T=rnd(s.T[i], 3),
                # perceived quantities (what the policy actually got)
                uv=[rnd(obs[i, 6], 6), rnd(obs[i, 7], 6)],
                logr=rnd(obs[i, 9], 6),
                blob=bool(obs[i, 8] > .5), quad=bool(obs[i, 14] > .5),
                nb=[rnd(obs[i, 11+j], 4) for j in range(3)],
                aspect=rnd(obs[i, 10]+1, 4),
                # exact geometry
                eu=rnd(eu[i] * 1e3, 2), ev=rnd(ev[i] * 1e3, 2), mg=rnd(mg[i] * 1e3, 2),
                # exact projected outline on the gate plane (mm), gate frame
                sil=silhouette([[float(Rgb[i, j, kk]) for kk in range(3)]
                                for j in range(3)], b),
                # Privileged projected corners, NOT a measured policy quad.
                px=[[rnd(px[i, j], 1), rnd(py[i, j], 1)]
                    for j in range(4)],
                act=[rnd(a[i, j], 6) for j in range(4)],
                khat=rnd(obs[i, 41]+1, 4),
            ))

        pp, dprev = s.p.clone(), env.d_prev.clone()
        obs, cost, done, info = env.step(a)
        cr = info["success"] | info["hit"]
        if cr.any():
            dn = env._signed_dist(env.s.p, env.p_G, env.R_G)
            al = (dprev / (dprev - dn).clamp_min(1e-6)).clamp(0, 1)
            pc = pp + al.unsqueeze(-1) * (env.s.p - pp)
            cu, cv, cm = env._aperture(pc, env.R_G, quat_to_R(env.s.q))
            crossed_R = quat_to_R(env.s.q)
            Rgb_c = torch.stack([torch.stack([(env.R_G[:, :, j]*crossed_R[:, :, kk]).sum(-1)
                                  for kk in range(3)], -1) for j in range(3)], 1)
            for i in torch.nonzero(cr).flatten().tolist():
                eps[i]["outcome"] = "success" if bool(info["success"][i]) else "collision"
                eps[i]["cross"] = dict(
                    eu=rnd(cu[i] * 1e3, 2), ev=rnd(cv[i] * 1e3, 2), mg=rnd(cm[i] * 1e3, 2),
                    v=rnd(env.s.v[i].norm(), 3), t=rnd(env.t[i], 3),
                    Rb=[[rnd(Rgb_c[i, j, kk], 7) for kk in range(3)] for j in range(3)],
                    sil=silhouette(Rgb_c[i].cpu().tolist(), b))
                # Include the terminal crossing-plane pose, otherwise the last
                # displayed aircraft still sits before the event being claimed.
                terminal = dict(eps[i]['frames'][-1])
                terminal.update(t=rnd(env.t[i], 6), x=0., y=rnd(cu[i], 6), z=rnd(cv[i], 6),
                    pw=[0., rnd(cu[i], 6), rnd(cv[i], 6)], Rb=eps[i]['cross']['Rb'],
                    eu=rnd(cu[i]*1000, 2), ev=rnd(cv[i]*1000, 2), mg=rnd(cm[i]*1000, 2),
                    sil=eps[i]['cross']['sil'], v=rnd(env.s.v[i].norm(), 3), terminal=True)
                terminal.update(T=rnd(env.s.T[i], 3), w=[rnd(v, 3) for v in env.s.w[i]])
                # Terminal pose is interpolated geometry; stale perception is
                # deliberately not presented as a new detector measurement.
                terminal['terminal_geometry_only'] = True
                eps[i]['frames'].append(terminal)
        for i in torch.nonzero(info["timeout"] & ~cr).flatten().tolist():
            eps[i]["outcome"] = "timeout"
        if done.all():
            break

    for e in eps:
        e["n"] = len(e["frames"])
    return eps


def main():
    ap = argparse.ArgumentParser()
    active = json.loads(Path('cfg/current-policy.json').read_text())
    ap.add_argument("--ckpt", default=active['checkpoint'])
    ap.add_argument("--cfg", default="cfg/hardware-current.json")
    ap.add_argument("--out", default="runs/replay.json")
    ap.add_argument("--n", type=int, default=24, help="episodes to record")
    ap.add_argument("--seed", type=int, default=98765)
    ap.add_argument("--dmin", type=float, default=1.5)
    ap.add_argument("--dmax", type=float, default=15.0)
    ap.add_argument("--expert", action="store_true", help="record the privileged expert instead")
    ap.add_argument("--max-frames", type=int, default=0, help="0 = full horizon")
    args = ap.parse_args()
    if args.n < 1 or args.max_frames < 0:
        ap.error('n must be positive and max-frames nonnegative')

    torch.set_num_threads(4)
    torch.backends.cuda.matmul.allow_tf32 = True
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    p = load(args.cfg)
    b = p.body

    pol = None
    if not args.expert:
        pol, ck = load_policy(args.ckpt, dev)

    eps = record(p, pol, dev, args.n, args.seed, args.dmin, args.dmax, args.max_frames)

    gate = dict(w=p.gate.width, h=p.gate.height, bar=p.gate.bar)
    body = dict(mass=b.mass, collision_box_side=b.collision_box_side,
                wheelbase=b.wheelbase, prop_dia=b.prop_dia, thickness=b.thickness,
                arm=b.arm, prop_r=b.prop_r, half_span=b.half_span,
                half_span_diag=b.half_span_diag, max_thrust=b.max_thrust,
                max_rate=b.max_rate)
    cam = dict(width=p.cam.width, height=p.cam.height, f=p.cam.f,
               hfov=p.cam.hfov_deg, tilt=p.cam.tilt_deg, proc_width=p.cam.proc_width,
               fx=p.cam.fx, fy=p.cam.fy, cx=p.cam.cx, cy=p.cam.cy, distortion=p.cam.distortion,
               target_width=p.cam.target_width, target_height=p.cam.target_height,
               lamp_length=p.cam.lamp_length,
               offset_x=p.cam.offset_x, offset_z=p.cam.offset_z,
               min_quad_px=p.cam.min_quad_px, observation_contract=p.cam.observation_contract,
               quad_features=p.cam.quad_features)
    task = dict(dt=b.dt_ctrl, horizon=p.task.horizon, delay=p.task.delay_s,
                v_cap=p.task.v_cap, observation_period=p.task.observation_period_s,
                compensate=p.thrust.enabled and p.thrust.compensate,
                delay_jitter=p.task.delay_jitter_s)

    sha = lambda path: hashlib.sha256(Path(path).read_bytes()).hexdigest()
    summary = None
    current_results = Path(active['evaluation'])
    if not args.expert and current_results.exists():
        saved = json.loads(current_results.read_text())
        compatible_cfg = any(c['effective'] == dataclasses.asdict(p) for c in saved['configs'])
        matches = [c['path'] for c in saved['checkpoints'] if c['sha256'] == sha(args.ckpt)]
        if compatible_cfg and matches:
            aggregate = next(a for a in saved['aggregates']
                             if a['checkpoint'] == matches[0] and a['cfg'] == args.cfg)
            summary = dict(source=str(current_results), sha256=sha(current_results),
                           aggregate=aggregate, protocol=saved['protocol'])
    saved_path = Path('artifacts/camera640-70fps-sim-20261113/results.json')
    if not args.expert and saved_path.exists():
        saved = json.loads(saved_path.read_text())
        for model, candidate in saved['checkpoints'].items():
            if candidate['sha256'] == sha(args.ckpt) and saved['configs']['raw640_70hz'] == dataclasses.asdict(p):
                summary = dict(source=str(saved_path), sha256=sha(saved_path),
                    aggregate=next(a for a in saved['aggregates'] if a['model'] == model),
                    protocol=saved['protocol'])

    out = dict(
        meta=dict(ckpt=("expert (privileged)" if args.expert else args.ckpt),
                  cfg=args.cfg, n=args.n, seed=args.seed, dmin=args.dmin,
                  dmax=args.dmax, device=dev, hidden=(0 if args.expert else ck.get("hidden", 96)),
                  architecture='expert' if args.expert else ck.get('architecture', 'MLP'),
                  checkpoint_sha256=None if args.expert else sha(args.ckpt), cfg_sha256=sha(args.cfg),
                  source_sha256={s: sha(s) for s in ('tools/replay.py', 'sim/env.py', 'sim/params.py',
                      'sim/camera.py', 'sim/quad.py', 'sim/thrust.py', 'train/temporal_policy.py')},
                  full_horizon=not args.max_frames or args.max_frames >= p.task.horizon,
                  selection='all fresh-start batch episodes in original order; no outcome filtering',
                  coordinate_frame='gate', frames_total=sum(e["n"] for e in eps)),
        gate=gate, body=body, cam=cam, task=task, summary=summary, episodes=eps)

    with open(args.out, "w") as fh:
        json.dump(out, fh, separators=(",", ":"))

    occ = {}
    for e in eps:
        occ[e["outcome"]] = occ.get(e["outcome"], 0) + 1
    print(f"wrote {args.out}  ({os.path.getsize(args.out)/1e6:.1f} MB)")
    print(f"  episodes {len(eps)}  {occ}  frames {sum(e['n'] for e in eps)}")
    d0 = [round(math.hypot(e["frames"][0]["x"], e["frames"][0]["y"], e["frames"][0]["z"]), 2)
          for e in eps if e["n"]]
    print(f"  start distances: {sorted(d0)}")


if __name__ == "__main__":
    main()
