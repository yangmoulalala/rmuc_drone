"""Visual inspection of every joint in the pipeline, for human checking.

Produces four PNGs in figs/:
  01_camera.png   what the front-end sees: the gate quad in pixels vs range
  02_obs.png      observed quantities against ground truth (one episode)
  03_crossing.png gate aperture vs the drone footprint at the crossing instant
  04_traj.png     top-down and side trajectories, baseline vs policy

Every panel plots a quantity that has an independent ground-truth expression,
so agreement is a real check rather than a re-plot of the same formula.
"""
import math
import os
import sys

sys.path.insert(0, "/home/yang/drone")

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt          # noqa: E402
import numpy as np                       # noqa: E402
import torch                             # noqa: E402

import tools.costcheck as cc                                   # noqa: E402
from sim.camera import Perception, project                      # noqa: E402
from sim.env import GapEnv                                     # noqa: E402
from sim.params import Params                                  # noqa: E402
from sim.quad import quat_from_yaw, quat_to_R                  # noqa: E402

FIG = "/home/yang/drone/figs"
os.makedirs(FIG, exist_ok=True)


# ---------------------------------------------------------------------------
def fig_camera():
    """The gate as projected onto the sensor, at a range of distances."""
    p = Params()
    perc = Perception(p, "cpu")
    R_G = torch.eye(3)[None]
    p_G = torch.zeros(1, 3)
    cw = perc.corners_world(p_G, R_G)
    cam = perc.cam

    rs = [15.0, 8.0, 4.0, 2.0, 1.0, 0.5, 0.25, 0.0]
    fig, axs = plt.subplots(2, 4, figsize=(21, 11))
    for ax, d in zip(axs.ravel(), rs):
        p_b = torch.tensor([[max(d, 0.05), 0.0, 0.0]])
        q = quat_from_yaw(torch.tensor([math.pi]))
        u, v, z = project(p_b, q, cw, cam, perc.R_bc)
        uc, vc, zc = project(p_b, q, p_G.unsqueeze(1), cam, perc.R_bc)
        u, v = u[0].numpy(), v[0].numpy()
        uc, vc = uc[0, 0].item(), vc[0, 0].item()

        ax.add_patch(plt.Rectangle((0, 0), cam.width, cam.height,
                                   fill=False, ec="0.7", lw=1))
        ax.axvline(cam.width / 2, color="0.85", lw=0.8)
        ax.axhline(cam.height / 2, color="0.85", lw=0.8)
        poly = np.array([[u[i], v[i]] for i in range(4)] + [[u[0], v[0]]])
        ax.plot(poly[:, 0], poly[:, 1], "-o", lw=2, color="C3")
        ax.plot([uc], [vc], "+", ms=16, mew=2.5, color="C0")

        width_px = float(np.ptp(np.abs(poly[:-1, 0])))
        uv = (2 * uc / cam.width - 1, 1 - 2 * vc / cam.height)
        ax.set_title(f"range {d:5.2f} m   width {width_px:7.1f} px\n"
                     f"uv=({uv[0]:+.4f},{uv[1]:+.4f})", fontsize=10)
        ax.invert_yaxis()
        if d >= 2.0:
            ax.set_xlim(0, cam.width)
            ax.set_ylim(cam.height, 0)
        else:
            pad = 1.4 * width_px + 200
            ax.set_xlim(uc - pad, uc + pad)
            ax.set_ylim(vc + pad, vc - pad)
        ax.set_aspect("equal")
        ax.set_xlabel("u [px]")
        ax.set_ylabel("v [px]")
    fig.suptitle("camera: red = gate aperture corners, blue + = gate centre "
                 "(measurement the front-end hands to the policy)", fontsize=13)
    fig.tight_layout()
    fig.savefig(f"{FIG}/01_camera.png", dpi=85)
    plt.close(fig)


# ---------------------------------------------------------------------------
def record(pol, n=16, dmax=4.0, dmin=1.5, steps=200, seed=0, params=None):
    """Roll out policy `pol` and record every intermediate quantity."""
    torch.manual_seed(seed)
    p = params or Params()
    e = GapEnv(p, "cpu")
    e._d_max, e._d_min = dmax, dmin
    obs = e.reset(n)
    rec = {k: [] for k in
           ("p", "v", "q", "uv", "z_est", "d", "eu", "ev", "marg", "a",
            "valid", "quad", "obs", "t_b")}
    for k in range(steps):
        a = pol(e, obs, k)
        rec["a"].append(a.detach())
        obs, c, done, _ = e.step(a)
        R = quat_to_R(e.s.q)
        eu, ev, mg = e._aperture(e.s.p, e.R_G, R)
        rec["p"].append(e.s.p.detach())
        rec["v"].append(e.s.v.detach())
        rec["q"].append(e.s.q.detach())
        rec["uv"].append(e.feat["uv"].detach())
        rec["z_est"].append(e.feat["z_est"].detach())
        rec["valid"].append(e.feat["blob_ok"].detach())
        rec["quad"].append(e.feat["quad_ok"].detach())
        rec["d"].append(e._signed_dist(e.s.p, e.p_G, e.R_G).detach())
        rec["eu"].append(eu.detach())
        rec["ev"].append(ev.detach())
        rec["marg"].append(mg.detach())
        rec["obs"].append(obs.detach())
        # exact ground truth for the body-frame camera->gate vector
        rec["t_b"].append((torch.einsum("nji,nj->ni", R, e.p_G - e.s.p)).detach())
        if done.all():
            break
    out = {k: torch.stack(vv, 0).numpy() for k, vv in rec.items()}
    out["R_G"] = e.R_G.numpy()
    out["n"] = n
    return out, e


def _bearings(uv, z, cam, R_bc):
    """pixels + range -> camera->gate vector in the body frame, metres."""
    kx = cam.width / (2 * cam.f)
    ky = cam.height / (2 * cam.f)
    ray_c = np.stack([uv[:, 0] * kx, -uv[:, 1] * ky, np.ones(len(uv))], -1)
    Xb = ray_c @ R_bc.numpy().T
    return Xb[:, 1] * z, Xb[:, 2] * z    # body y (left+) and body z (up)


def fig_obs(rec):
    """Naive 'uv * range' metric offset vs the tilt-correct inverse projection."""
    from sim.camera import rotation_matrices

    p = Params()
    cam = p.cam
    R_bc = rotation_matrices(cam.tilt_deg, "cpu", torch.float32)
    kx = cam.width / (2 * cam.f)
    ky = cam.height / (2 * cam.f)

    # ---- controlled sweep: a gate on the body x axis, varying range ------
    perc = Perception(p, "cpu")
    R_G = torch.eye(3)[None]
    p_G = torch.zeros(1, 3)
    rs = np.linspace(0.5, 15.0, 40)
    naive_b, corr_b = [], []
    for d in rs:
        p_b = torch.tensor([[float(d), 0.0, 0.0]])
        q = quat_from_yaw(torch.tensor([math.pi]))
        uc, vc, zc = project(p_b, q, p_G.unsqueeze(1), cam, perc.R_bc)
        uv = np.array([[2 * uc[0, 0].item() / cam.width - 1,
                        1 - 2 * vc[0, 0].item() / cam.height]])
        zz = np.array([zc[0, 0].item()])
        naive_b.append(float(uv[0, 1] * ky * zz[0]))
        corr_b.append(float(_bearings(uv, zz, cam, R_bc)[1][0]))
    naive_b, corr_b = np.array(naive_b), np.array(corr_b)

    # ---- real episode ----------------------------------------------------
    i = 0
    uv = rec["uv"][:, i, :]
    z = rec["z_est"][:, i]
    d = rec["d"][:, i]
    ev = rec["ev"][:, i]
    eu = rec["eu"][:, i]
    m = (rec["valid"][:, i] > 0.5) & (rec["quad"][:, i] > 0.5) \
        & (z < 20) & (np.abs(d) < 16) & (np.abs(d) > 0.3)
    naive_v = uv[:, 1] * ky * z
    cu, cv = _bearings(uv, z, cam, R_bc)
    tb = rec["t_b"][:, i, :]
    m = (rec["valid"][:, i] > 0.5) & (rec["quad"][:, i] > 0.5) \
        & (z < 20) & (tb[:, 0] > 0.3) & (tb[:, 0] < 16)
    cu, cv, naive_no = cu[m], cv[m], naive_v[m]
    tu, tv = tb[m, 1], tb[m, 2]
    d_m = tb[m, 0]

    fig, axs = plt.subplots(2, 2, figsize=(13.5, 9.5))

    ax = axs[0, 0]
    ax.plot(rs, naive_b * 1e3, lw=2, label="naive  uv_y * f/W * range")
    ax.plot(rs, corr_b * 1e3, lw=2, label="inverse projection (body frame)")
    ax.axhline(0, color="k", ls="--", lw=1)
    ax.set_xlabel("range [m]")
    ax.set_ylabel("reported vertical offset [mm]")
    ax.set_title("controlled: gate exactly on the body x axis\n"
                 f"true offset is 0 at every range; tilt = {cam.tilt_deg:.0f} deg",
                 fontsize=10)
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)

    ax = axs[0, 1]
    ax.plot(rs, naive_b * 1e3, lw=2)
    ax.plot(rs, np.tan(np.radians(cam.tilt_deg)) * rs * 1e3, "k:", lw=1.4,
            label=r"$\tan(\mathrm{tilt})\cdot d$")
    ax.set_xlabel("range [m]")
    ax.set_ylabel("bogus offset [mm]")
    ax.set_title("the naive feature's error is exactly the mount tilt", fontsize=10)
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)

    ax = axs[1, 0]
    sc = ax.scatter(tv * 1e3, naive_no * 1e3, c=d_m, s=10, cmap="viridis")
    lim = 400
    ax.plot([-lim, lim], [-lim, lim], "k--", lw=1)
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_xlabel("true vertical offset [mm]")
    ax.set_ylabel("naive feature [mm]")
    ax.set_title("episode: naive  -> smeared fan, no usable signal", fontsize=10)
    fig.colorbar(sc, ax=ax, fraction=0.045).set_label("range [m]")

    ax = axs[1, 1]
    ax.scatter(tv * 1e3, cv * 1e3, c=d_m, s=10, cmap="viridis")
    ax.scatter(tu * 1e3, cu * 1e3, c="C3", s=10, marker="x", alpha=0.6)
    lim = 400
    ax.plot([-lim, lim], [-lim, lim], "k--", lw=1)
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_xlabel("true offset, body frame [mm]")
    ax.set_ylabel("body-frame feature [mm]")
    ax.set_title("episode: inverse projection  (dots=vertical, x=lateral)",
                 fontsize=10)

    fig.suptitle("does the observation measure the metric offset?  "
                 "a tilted camera corrupts any uv*range feature", fontsize=13)
    fig.tight_layout()
    fig.savefig(f"{FIG}/02_obs.png", dpi=95)
    plt.close(fig)

    print("  controlled: naive feature at 15 m = %+.0f mm, corrected = %+.0f mm"
          % (naive_b[-1] * 1e3, corr_b[-1] * 1e3))
    print("  episode: naive     vertical rmse %6.0f mm"
          % (1e3 * np.sqrt(np.mean((naive_no - tv) ** 2))))
    print("  episode: corrected vertical rmse %6.0f mm"
          % (1e3 * np.sqrt(np.mean((cv - tv) ** 2))))
    print("  episode: corrected lateral  rmse %6.0f mm"
          % (1e3 * np.sqrt(np.mean((cu - tu) ** 2))))

    # ---- the channels the env actually emits vs ground truth -------------
    o_i = rec["obs"][:, i, 35:38]          # (T, 3)   this episode only
    tb_i = rec["t_b"][:, i, :]
    for j, nm in enumerate(("x (range)", "y (left) ", "z (up)   ")):
        e = (o_i[m, j] - tb_i[m, j])
        print(f"  obs[{35+j}] {nm} vs truth: rmse "
              f"{1e3*float(np.sqrt(np.mean(e**2))):7.1f} mm"
              f"   mean {1e3*float(np.mean(e)):+7.1f} mm"
              f"   corr {float(np.corrcoef(o_i[m,j], tb_i[m,j])[0,1]):+.4f}")
    od_i = rec["obs"][:, i, 38:41]
    dt = 1.0 / 30.0
    v_true = np.gradient(tb_i, dt, axis=0)
    mt = m & np.r_[False, m[:-1]]
    for j, nm in enumerate(("vx", "vy", "vz")):
        x, y_ = od_i[mt, j], v_true[mt, j]
        print(f"  obs[{38+j}] {nm} vs d/dt truth: corr "
              f"{float(np.corrcoef(x, y_)[0,1]):+.3f}"
              f"   (std {float(np.std(x)):.2f} vs "
              f"{float(np.std(y_)):.2f} m/s)")


# ---------------------------------------------------------------------------
def footprint_points(p, q, R_G, p_G, b):
    """Sample the 4 prop discs + body and project them onto the gate plane.

    This is an INDEPENDENT check of env._aperture: that function uses the
    analytic support function, this samples the actual geometry.
    """
    R = quat_to_R(q)
    th = torch.linspace(0, 2 * math.pi, 32)
    ring = torch.stack([torch.zeros_like(th), torch.cos(th), torch.sin(th)], -1)
    pts = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            c = torch.tensor([0.0, sx * b.arm, sy * b.arm])
            pts.append(c + b.prop_r * ring)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                pts.append(torch.tensor([sx * b.arm, sy * b.arm,
                                         sz * b.thickness / 2]).unsqueeze(0))
    P = torch.cat(pts, 0)
    Pw = p + P @ R.transpose(0, 1)
    rel = Pw - p_G
    u = (rel * R_G[:, 1]).sum(-1)
    v = (rel * R_G[:, 2]).sum(-1)
    return u.numpy(), v.numpy()


def fig_crossing():
    p = Params()
    from tools.eval import load_policy
    poles = [("baseline (true state)", cc.baseline)]
    try:
        pol = load_policy("runs/dagger/last.pt", "cpu")
        poles.append(("learned policy (DAgger)",
                      lambda e, o, k: pol(o)))
    except Exception as ex:                     # noqa: BLE001
        print("  policy not loaded:", ex)

    fig, axs = plt.subplots(1, len(poles), figsize=(7.2 * len(poles), 6.4),
                            squeeze=False)
    for ax, (name, fn) in zip(axs[0], poles):
        rec, e = record(fn, n=16, dmax=4.0, dmin=1.5, steps=200, seed=0, params=p)
        # crossing frame = sign change of d, else closest approach
        d = rec["d"][:, 0]
        k = int(np.argmax(d < 0)) if (d < 0).any() else int(np.argmin(np.abs(d)))
        p3 = torch.tensor(rec["p"][k, 0])
        q = torch.tensor(rec["q"][k, 0])
        R_G = torch.tensor(rec["R_G"][0])
        p_G = torch.zeros(3)
        b = p.body
        u, v = footprint_points(p3, q, R_G, p_G, b)
        eu, ev, mg = e._aperture(p3[None].repeat(rec["n"], 1), e.R_G,
                                 quat_to_R(q[None]))
        eu, ev, mg = eu[0], ev[0], mg[0]

        hw, hh = p.gate.width / 2, p.gate.height / 2
        ax.add_patch(plt.Rectangle((-hw * 1e3, -hh * 1e3), 2 * hw * 1e3,
                                   2 * hh * 1e3, fill=False, ec="k", lw=2))
        ax.scatter(u * 1e3, v * 1e3, s=3, c="C0", alpha=0.55)
        ax.plot([eu * 1e3], [ev * 1e3], "+", ms=14, color="C3")
        # sampled-geometry margin, as an independent check
        geo = min(hw - np.abs(u).max(), hh - np.abs(v).max())
        ax.set_xlim(-95, 95)
        ax.set_ylim(-95, 95)
        ax.set_aspect("equal")
        ax.set_xlabel("gate u [mm]")
        ax.set_ylabel("gate v [mm]")
        ax.set_title(f"{name}\nfine margin  env={mg.item()*1e3:+.1f} mm   "
                     f"sampled geo={geo*1e3:+.1f} mm\n"
                     f"centre error ({eu.item()*1e3:+.0f},{ev.item()*1e3:+.0f}) mm",
                     fontsize=9)
    fig.suptitle("gate aperture (black) vs drone footprint shadow (blue) at the "
                 "instant the gate plane is crossed", fontsize=12)
    fig.tight_layout()
    fig.savefig(f"{FIG}/03_crossing.png", dpi=95)
    plt.close(fig)


# ---------------------------------------------------------------------------
def fig_traj():
    """Convergence in the GATE frame: lateral/vertical centre error vs range.

    Plotted in the gate's own axes so every episode overlays, and against the
    actual clearance bands (the numbers that decide success).
    """
    p = Params()
    from tools.eval import load_policy
    poles = [("baseline", cc.baseline, "C0")]
    try:
        pol = load_policy("runs/dagger/last.pt", "cpu")
        poles.append(("policy", lambda e, o, k: pol(o), "C3"))
    except Exception:                                            # noqa: BLE001
        pass

    fig, axs = plt.subplots(1, 2, figsize=(15, 6))
    for name, fn, col in poles:
        rec, _ = record(fn, n=16, dmax=6.0, dmin=1.5, steps=300, seed=3, params=p)
        for i in range(min(8, rec["n"])):
            axs[0].plot(rec["d"][:, i], rec["eu"][:, i] * 1e3, color=col, lw=1.1,
                        alpha=0.75, label=name if i == 0 else None)
            axs[1].plot(rec["d"][:, i], rec["ev"][:, i] * 1e3, color=col, lw=1.1,
                        alpha=0.75)

    hw = p.gate.width / 2 - p.body.half_span
    hv = p.gate.height / 2 - p.body.thickness / 2
    for ax, band, nm in ((axs[0], hw, "lateral"), (axs[1], hv, "vertical")):
        ax.axhspan(-band * 1e3, band * 1e3, color="0.75", alpha=0.45,
                   label=f"fits (|{nm}| < {band*1e3:.1f} mm)")
        ax.axhline(0, color="k", ls="--", lw=1)
        ax.set_xlim(0, 6)
        ax.set_xlabel("range to gate [m]")
        ax.set_ylabel(f"{nm} centre error [mm]")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="upper left")
    axs[0].set_ylim(-300, 300)
    axs[1].set_ylim(-300, 300)
    axs[0].set_title("lateral: the binding budget", fontsize=11)
    axs[1].set_title("vertical: plenty of room", fontsize=11)
    fig.suptitle("centre error vs range, in the gate frame (start 1.5-6 m).  "
                 "Success needs the curve inside the grey band AT range 0.",
                 fontsize=12)
    fig.tight_layout()
    fig.savefig(f"{FIG}/04_traj.png", dpi=95)
    plt.close(fig)


if __name__ == "__main__":
    print("1/4 camera ...")
    fig_camera()
    print("2/4 observation ...")
    rec, _ = record(cc.baseline, n=16, dmax=4.0, dmin=1.5, steps=200, seed=0)
    fig_obs(rec)
    print("3/4 crossing ...")
    fig_crossing()
    print("4/4 trajectories ...")
    fig_traj()
    print("wrote", FIG)
