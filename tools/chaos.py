"""Is the closed loop CHAOTIC?  This decides whether long-horizon BPTT is
usable at all.

Two identical policies, two initial positions that differ by 1e-4 m.  If the
trajectories separate exponentially then the system has a positive Lyapunov
exponent, the gradient of a 100-step cost is dominated by the fastest-growing
mode, and a horizon that long cannot be used no matter the optimiser.

METHODOLOGY.  The perception adds Gaussian noise and randomly drops frames, so
the two trajectories must see THE SAME noise, otherwise we measure the noise
difference instead of the perturbation.  The noise is drawn from the global
torch RNG inside `observe()`, so seeding the RNG identically before every step
of both runs makes the noise identical BY CONSTRUCTION.  This also avoids the
mistake of calling env internals an extra time on one branch only (which
advances `a_hist` and `o_prev` and manufactures a spurious initial difference).

    python tools/chaos.py
"""
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402


def make_env(p, dev):
    env = GapEnv(p, dev)
    env._d_max, env._d_min = 3.0, p.task.d_min
    return env


def run(env, pol, horizon, eps_vec, noise_seed=11):
    """Roll out from a seeded reset, then displace the position by eps_vec."""
    torch.manual_seed(3)
    obs = env.reset(1)                          # n = 1
    with torch.no_grad():
        env.s.p = env.s.p + eps_vec
        env.p_prev = env.s.p
        env.d_prev = env._signed_dist(env.s.p, env.p_G, env.R_G)

    P, V, A = [], [], []
    for t in range(horizon):
        torch.manual_seed(noise_seed + t)       # identical sensor noise, both runs
        a = pol(obs)
        obs, c, done, _ = env.step(a)
        P.append(env.s.p.detach().clone())
        V.append(env.s.v.detach().clone())
        A.append(a.detach().clone())
        if bool(done.any()):
            break
    return torch.stack(P), torch.stack(V), torch.stack(A)


def main():
    dev = "cpu"
    p = Params()
    p.task.horizon = 400
    pol = Policy(hidden=96).to(dev)
    pol.load_state_dict(torch.load("runs/dagger/last.pt", map_location=dev,
                                   weights_only=False)["state_dict"])

    horizon = 100
    eps = torch.tensor([[1e-4, 0.0, 0.0]])
    P0, V0, A0 = run(make_env(p, dev), pol, horizon, torch.zeros(1, 3))
    P1, V1, A1 = run(make_env(p, dev), pol, horizon, eps)

    H = min(len(P0), len(P1))
    print(f"perturbation 1.0e-04 m, {H} steps completed\n")
    print(f"{'t':>4s} {'|dp| (m)':>11s} {'|dv| m/s':>11s} {'|da|':>10s}"
          f" {'x growth/step':>14s}")
    prev, last = 1e-4, 0
    for t in range(H):
        dp = float((P1[t] - P0[t]).norm())
        dv = float((V1[t] - V0[t]).norm())
        da = float((A1[t] - A0[t]).norm())
        if t in (0, 1, 2, 3, 5, 8, 10, 15, 20, 30, 40, 60, 80, H - 1):
            g = (dp / prev) ** (1.0 / max(t - last, 1)) if t > last else float("nan")
            gs = f"{g:14.3f}" if g == g else " " * 14
            print(f"{t:4d} {dp:11.3e} {dv:11.3e} {da:10.3e} {gs}")
            prev, last = dp, t

    # Lyapunov estimate over the linear-ish regime
    t_lo, t_hi = 1, min(20, H - 1)
    d0 = float((P1[t_lo] - P0[t_lo]).norm())
    d1 = float((P1[t_hi] - P0[t_hi]).norm())
    lam = torch.log(torch.tensor(d1 / d0)).item() / (t_hi - t_lo)
    print(f"\nLyapunov exponent ~ {lam:+.4f} per step"
          f"  -> {'CHAOTIC' if lam > 0 else 'stable'}"
          f"  (e-folding time {1/max(lam,1e-9):.1f} steps = "
          f"{33.3/max(lam,1e-9)/1e3:.2f} s)")
    print(f"separation doubles every {torch.log(torch.tensor(2.0)).item()/max(lam,1e-9):.1f} steps")


if __name__ == "__main__":
    main()
