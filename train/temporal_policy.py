"""Compact causal multiscale observation history, inspired by RMA adaptation.

No additional sensor or privileged feature. Samples at 2/4/8/16/32 control
steps retain one second of dynamics at the original 30 Hz observation cadence.
"""
import torch
import math
from train.policy import Policy

HISTORY_INDICES = tuple(range(0, 8)) + (9, 17) + tuple(range(35, 41)) + (10, 31, 32, 33)
HISTORY_DELAYS = (2, 4, 8, 16, 32)
TEMPORAL_DIM = 42 + len(HISTORY_INDICES)*len(HISTORY_DELAYS)


class TemporalPolicy(Policy):
    def __init__(self, hidden=192, history_indices=HISTORY_INDICES, history_delays=HISTORY_DELAYS):
        self.history_indices = tuple(history_indices)
        self.history_delays = tuple(history_delays)
        if (not self.history_indices or len(set(self.history_indices)) != len(self.history_indices)
                or any(i < 0 or i >= 42 for i in self.history_indices)):
            raise ValueError('history indices must be unique raw observation indices')
        if (not self.history_delays or tuple(sorted(set(self.history_delays))) != self.history_delays
                or self.history_delays[0] < 1):
            raise ValueError('history delays must be sorted positive unique steps')
        super().__init__(obs_dim=42+len(self.history_indices)*len(self.history_delays), hidden=hidden)
        self.history = None
        self.history_period_s = None

    def reset_history(self):
        self.history = None

    def encode(self, obs):
        delays = (tuple(max(1, math.ceil(d/30.0/self.history_period_s-1e-8)) for d in self.history_delays)
                  if self.history_period_s else self.history_delays)
        if self.history is None:
            self.history = obs.detach().unsqueeze(1).repeat(1, max(delays)+1, 1)
        parts = [obs]
        for delay in delays:
            parts.append(self.history[:, -delay, self.history_indices])
        encoded = torch.cat(parts, -1)
        self.history = torch.cat((self.history[:, 1:], obs.detach().unsqueeze(1)), 1)
        return encoded

    def forward(self, obs):
        return super().forward(self.encode(obs) if obs.shape[-1] == 42 else obs)

    def initialize(self, state):
        if state['obs_mean'].numel() != 42:
            raise ValueError('initialize requires a 42-feature policy; use --resume for temporal datasets')
        own = self.state_dict()
        for name, value in state.items():
            if name == 'net.0.weight':
                own[name].zero_(); own[name][:, :42] = value
            elif name in ('obs_mean', 'obs_std'):
                own[name].copy_(torch.cat([value] + [value[list(self.history_indices)]]*len(self.history_delays)))
            else:
                own[name].copy_(value)
        self.load_state_dict(own)

    def act(self, env, obs):
        if env.k == 0:
            self.reset_history()
            self.history_period_s = (None if abs(env.p.body.dt_ctrl-1/30) < 1e-8
                                     else env.p.body.dt_ctrl)
        return self(obs)
