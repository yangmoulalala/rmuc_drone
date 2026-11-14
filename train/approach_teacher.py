"""Alternative privileged labels that do not demand the hidden gate heading.

The teacher still reads true position/velocity and thrust efficiency for
translation. Only its reference frame changes: fly along the initial
horizontal centre ray instead of turning to the unobserved gate normal.
The environment's actual gate frame and collision test are never changed.
"""
import torch

from sim.expert import expert_action


class RayApproachTeacher:
    def __init__(self, env):
        normal = (env.s.p-env.p_G).clone()
        normal[:, 2] = 0
        normal = normal/normal.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        up = torch.zeros_like(normal)
        up[:, 2] = 1
        lateral = torch.linalg.cross(up, normal, dim=-1)
        self.frame = torch.stack((normal, lateral, up), -1)

    def __call__(self, env):
        actual = env.R_G
        try:
            env.R_G = self.frame
            return expert_action(env)
        finally:
            env.R_G = actual


@torch.no_grad()
def renormalize_policy(pol, x):
    """Improve feature scaling while preserving the represented function."""
    mean, std = x.mean(0), x.std(0).clamp_min(.05)
    weight = pol.net[0].weight
    pol.net[0].bias.add_(weight @ ((mean-pol.obs_mean)/pol.obs_std))
    weight.mul_(std/pol.obs_std)
    pol.obs_mean.copy_(mean)
    pol.obs_std.copy_(std)
