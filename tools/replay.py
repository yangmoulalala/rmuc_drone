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

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

from sim.env import GapEnv
from sim.expert import expert_action
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy


def rnd(x, k=4):
    return round(float(x), k)


def silhouette(Rgb, body, nang=24):
    """Exact projected outline of the drone on the gate plane, in mm.

    Uses the SAME support function as GapEnv._aperture (convex hull of the four
    prop discs plus the body plate), evaluated along directions in the gate
    plane.  The footprint is centrally symmetric, so h(d)*d traces the boundary
    exactly -- this is not a second, approximate footprint model.
    """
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
        h = (a * (abs(dxb) + abs(dyb))
             + r * math.sqrt(max(1.0 - dzb * dzb, 1e-6))
             + ht * abs(dzb))
        pts.append([rnd(h * dy * 1e3, 2), rnd(h * dz * 1e3, 2)])
    return pts


@torch.no_grad()
def record(p, pol, dev, n, seed, dmin=1.5, dmax=15.0, max_frames=0):
    """Closed-loop episodes -> list of dicts (frames, outcome, cross)."""
    b = p.body
    env = GapEnv(p, dev)
    env._d_min, env._d_max = dmin, dmax
    gen = torch.Generator(device=dev).manual_seed(seed)
    torch.manual_seed(seed)                      # perception noise uses the global RNG
    obs = env.reset(n, gen=gen, informed_p=0.0, horizon=p.task.horizon)

    eps = [dict(frames=[], outcome="timeout", cross=None) for _ in range(n)]
    H = max_frames or p.task.horizon

    for k in range(H):
        # --- record the state BEFORE the step that consumes this observation
        s = env.s
        R_b = quat_to_R(s.q)
        xyz = torch.einsum("nji,nj->ni", env.R_G, s.p - env.p_G)   # gate frame
        vb = torch.einsum("nji,nj->ni", R_b, s.v)                  # body frame
        Rgb = torch.einsum("nji,njk->nik", env.R_G, R_b)           # body axes in gate frame
        f = env.feat
        eu, ev, mg = env._aperture(s.p, env.R_G, R_b)
        live = (~env.done).cpu().tolist()
        for i in range(n):
            if not live[i]:
                continue
            eps[i]["frames"].append(dict(
                t=rnd(env.t[i], 3),
                # gate frame, metres
                x=rnd(xyz[i, 0]), y=rnd(xyz[i, 1]), z=rnd(xyz[i, 2]),
                # world-frame position, for the 3D scene (gate sits at the origin)
                pw=[rnd(s.p[i, j]) for j in range(3)],
                # body axes in the gate frame (rows = gate axes), for rendering
                Rb=[[rnd(Rgb[i, j, kk], 5) for kk in range(3)] for j in range(3)],
                v=rnd(s.v[i].norm(), 3),
                vb=[rnd(vb[i, j], 3) for j in range(3)],
                w=[rnd(s.w[i, j], 3) for j in range(3)],
                T=rnd(s.T[i], 3),
                # perceived quantities (what the policy actually got)
                uv=[rnd(f["uv"][i, 0], 4), rnd(f["uv"][i, 1], 4)],
                logr=rnd(math.log(max(float(f["z_est"][i]), 0.2)), 4),
                blob=bool(f["blob_ok"][i]), quad=bool(f["quad_ok"][i]),
                nb=[rnd(f["n_b"][i, j], 4) for j in range(3)],
                aspect=rnd(f["aspect"][i], 4),
                # exact geometry
                eu=rnd(eu[i] * 1e3, 2), ev=rnd(ev[i] * 1e3, 2), mg=rnd(mg[i] * 1e3, 2),
                # exact projected outline on the gate plane (mm), gate frame
                sil=silhouette([[float(Rgb[i, j, kk]) for kk in range(3)]
                                for j in range(3)], b),
                # gate quad as seen on the sensor (sensor pixels, 2560x1440)
                px=[[rnd(f["corners_px"][i, j, 0], 1), rnd(f["corners_px"][i, j, 1], 1)]
                    for j in range(4)],
                act=[rnd(obs[i, j], 4) for j in range(4)],
                khat=rnd(env.k_hat[i], 4),
            ))

        a = expert_action(env) if pol is None else pol(obs)
        pp, dprev = s.p.clone(), env.d_prev.clone()
        obs, cost, done, info = env.step(a)
        cr = info["success"] | info["hit"]
        if cr.any():
            dn = env._signed_dist(env.s.p, env.p_G, env.R_G)
            al = (dprev / (dprev - dn).clamp_min(1e-6)).clamp(0, 1)
            pc = pp + al.unsqueeze(-1) * (env.s.p - pp)
            cu, cv, cm = env._aperture(pc, env.R_G, quat_to_R(env.s.q))
            Rgb_c = torch.einsum("nji,njk->nik", env.R_G, quat_to_R(env.s.q))
            for i in torch.nonzero(cr).flatten().tolist():
                eps[i]["outcome"] = "success" if bool(info["success"][i]) else "collision"
                eps[i]["cross"] = dict(
                    eu=rnd(cu[i] * 1e3, 2), ev=rnd(cv[i] * 1e3, 2), mg=rnd(cm[i] * 1e3, 2),
                    v=rnd(env.s.v[i].norm(), 3), t=rnd(env.t[i], 3),
                    Rb=[[rnd(Rgb_c[i, j, kk], 5) for kk in range(3)] for j in range(3)])
        for i in torch.nonzero(info["timeout"]).flatten().tolist():
            eps[i]["outcome"] = "timeout"
        if done.all():
            break

    for e in eps:
        e["n"] = len(e["frames"])
    return eps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", default="runs/h192near_r22.pt")
    ap.add_argument("--cfg", default="cfg/tuned.json")
    ap.add_argument("--out", default="runs/replay.json")
    ap.add_argument("--n", type=int, default=24, help="episodes to record")
    ap.add_argument("--seed", type=int, default=98765)
    ap.add_argument("--dmin", type=float, default=1.5)
    ap.add_argument("--dmax", type=float, default=15.0)
    ap.add_argument("--expert", action="store_true", help="record the privileged expert instead")
    ap.add_argument("--max-frames", type=int, default=0, help="0 = full horizon")
    args = ap.parse_args()

    dev = "cuda" if torch.cuda.is_available() else "cpu"
    p = load(args.cfg)
    b = p.body

    pol = None
    if not args.expert:
        ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
        pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
        pol.load_state_dict(ck["state_dict"])
        pol.eval()

    eps = record(p, pol, dev, args.n, args.seed, args.dmin, args.dmax, args.max_frames)

    gate = dict(w=p.gate.width, h=p.gate.height, bar=p.gate.bar)
    body = dict(wheelbase=b.wheelbase, prop_dia=b.prop_dia, thickness=b.thickness,
                arm=b.arm, prop_r=b.prop_r, half_span=b.half_span,
                half_span_diag=b.half_span_diag, max_thrust=b.max_thrust,
                max_rate=b.max_rate)
    cam = dict(width=p.cam.width, height=p.cam.height, f=p.cam.f,
               hfov=p.cam.hfov_deg, tilt=p.cam.tilt_deg, proc_width=p.cam.proc_width,
               min_quad_px=p.cam.min_quad_px)
    task = dict(dt=b.dt_ctrl, horizon=p.task.horizon, delay=p.task.delay_s,
                v_cap=p.task.v_cap)

    out = dict(
        meta=dict(ckpt=("expert (privileged)" if args.expert else args.ckpt),
                  cfg=args.cfg, n=args.n, seed=args.seed, dmin=args.dmin,
                  dmax=args.dmax, device=dev, hidden=(0 if args.expert else ck.get("hidden", 96)),
                  frames_total=sum(e["n"] for e in eps)),
        gate=gate, body=body, cam=cam, task=task, episodes=eps)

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
