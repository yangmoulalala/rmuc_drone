"""Tiny MLP policy.  ~13k parameters: 96-wide x 2 layers.

This size is deliberate: it must run on an SG2002 (RV C906, 1 TOPS NPU,
256 MB).  In INT8 it is ~26 kB and costs well under 0.3 ms per frame.

Observations are normalised with fixed buffers baked into the checkpoint, so
the deployed model is still just two matrix multiplies plus a shift/scale.
"""
from __future__ import annotations

import math

import torch
import torch.nn as nn

from sim.env import OBS_DIM


def hover_action(params=None) -> float:
    """normalised throttle that exactly balances weight"""
    from sim.params import Params
    p = params or Params()
    return 2.0 * p.body.mass * 9.81 / p.body.max_thrust - 1.0


class Policy(nn.Module):
    def __init__(self, obs_dim: int = OBS_DIM, hidden: int = 96, out_dim: int = 4,
                 hover_a: float | None = None):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, hidden), nn.Tanh(),
            nn.Linear(hidden, hidden), nn.Tanh(),
            nn.Linear(hidden, out_dim),
        )
        # observation normalisation (filled in from data, identity by default)
        self.register_buffer("obs_mean", torch.zeros(obs_dim))
        self.register_buffer("obs_std", torch.ones(obs_dim))
        # start at hover so the very first rollouts are physical
        ha = hover_action() if hover_a is None else hover_a
        with torch.no_grad():
            self.net[-1].weight.mul_(0.1)
            self.net[-1].bias.zero_()
            self.net[-1].bias[0] = math.atanh(max(-0.99, min(0.99, ha)))

    def set_obs_stats(self, x: torch.Tensor) -> None:
        with torch.no_grad():
            self.obs_mean.copy_(x.mean(0))
            self.obs_std.copy_(x.std(0).clamp_min(1e-3))

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        z = (obs - self.obs_mean) / self.obs_std
        return torch.tanh(self.net(z))

    def n_params(self) -> int:
        return sum(p.numel() for p in self.parameters() if p.requires_grad)
