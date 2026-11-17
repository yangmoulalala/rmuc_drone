"""Shared DAgger collection and weighted supervised fitting."""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch
import torch.nn.functional as F

from sim.env import GapEnv
from sim.expert import expert_action


def baseline(env, obs, k):
    return expert_action(env)

BANDS = ((1.5, 3.0), (3.0, 6.0), (6.0, 11.0), (11.0, 15.0))


@torch.no_grad()
def baseline_dataset(params, device, n_envs, steps, seed=0):
    """(obs, action) pairs from the geometric teacher, over all bands."""
    Xs, Ys = [], []
    for dmin, dmax in BANDS:
        torch.manual_seed(seed)
        env = GapEnv(params, device)
        env._d_max, env._d_min = dmax, dmin
        obs = env.reset(n_envs, horizon=steps)
        alive = torch.ones(n_envs, dtype=torch.bool, device=device)
        for k in range(steps):
            a = baseline(env, obs, k)
            # Finished episodes continue integrating inside the vectorised env.
            # Those post-terminal states are not part of a flight to imitate.
            Xs.append(obs[alive])
            Ys.append(a[alive])
            obs, _, done, _ = env.step(a)
            alive &= ~done
            if not alive.any():
                break
    return torch.cat(Xs), torch.cat(Ys)


@torch.no_grad()
def dagger_round(params, pol, device, n_envs, steps, seed=0, band_mult=(1, 1, 1, 1)):
    """Roll out the student, label the states it actually visits.

    band_mult: episodes per band = n_envs * mult.  The 1.5-3 m band has the
    shortest episodes (fewest samples) and the lowest success, so it can be
    oversampled without touching the other bands."""
    Xs, Ys = [], []
    for (dmin, dmax), mult in zip(BANDS, band_mult):
        n_b = max(1, int(round(n_envs * mult)))
        torch.manual_seed(seed)
        env = GapEnv(params, device)
        env._d_max, env._d_min = dmax, dmin
        obs = env.reset(n_b, horizon=steps)
        alive = torch.ones(n_b, dtype=torch.bool, device=device)
        for k in range(steps):
            with torch.no_grad():
                a = pol(obs)
            obs, _, done, _ = env.step(a)
            alive = alive & ~done
            if alive.any():
                lab = baseline(env, obs, k)     # teacher action at the NEW state
                Xs.append(obs[alive])
                Ys.append(lab[alive])
            if not alive.any():
                break
    return torch.cat(Xs), torch.cat(Ys)


def train(pol, X, Y, iters, lr, batch, device, tag="", W=None):
    """MSE imitation.  W (optional, (n,)): per-sample weights, used as
    sampling probabilities (unbiased w.r.t. the weighted loss, cheaper than
    weighting a uniform minibatch)."""
    n = X.shape[0]
    opt = torch.optim.Adam(pol.parameters(), lr=lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, iters, eta_min=lr * 0.03)
    bs = min(batch, n)
    probs = None if W is None else (W / W.sum())
    for it in range(iters):
        if probs is None:
            sel = torch.randint(n, (bs,), device=device)
        else:
            sel = torch.multinomial(probs, bs, replacement=True)
        loss = F.mse_loss(pol(X[sel]), Y[sel])
        opt.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(pol.parameters(), 5.0)
        opt.step()
        sched.step()
        if it % 500 == 0 or it == iters - 1:
            print(f"  {tag} it={it:5d} mse={loss.item():.5f}", flush=True)
    return pol
