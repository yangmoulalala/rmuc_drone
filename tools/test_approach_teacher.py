"""Teacher-frame isolation and exact function preservation for input rescaling."""
import torch

from sim.env import GapEnv, _euler_to_R
from sim.params import load
from train.approach_teacher import RayApproachTeacher, renormalize_policy
from train.temporal_policy import TemporalPolicy


def main():
    torch.set_num_threads(4)
    torch.manual_seed(56)
    env = GapEnv(load('cfg/hardware-current.json'), 'cpu')
    env.reset(32, informed_p=0.)
    teacher = RayApproachTeacher(env)
    actual = env.R_G
    a = teacher(env)
    assert env.R_G is actual
    torch.testing.assert_close(teacher.frame.transpose(-1, -2) @ teacher.frame,
                               torch.eye(3).expand(32, 3, 3))
    # Heading labels cannot depend on a hidden change to the physical plane.
    env.R_G = _euler_to_R(*(torch.randn(32)*.3 for _ in range(3)))
    torch.testing.assert_close(teacher(env), a, rtol=0, atol=0)
    assert env.R_G is not teacher.frame
    env.R_G = actual
    obs, _, _, _ = env.step(a)
    assert torch.isfinite(obs).all() and env.R_G is actual
    pol = TemporalPolicy()
    with torch.no_grad():
        pol.obs_mean.normal_(); pol.obs_std.uniform_(.2, 5.)
        x = torch.randn(512, 142)*2+3
        before = pol(x)
        renormalize_policy(pol, x)
        torch.testing.assert_close(pol(x), before, atol=2e-7, rtol=2e-6)
    print('PASS: ray labels ignore hidden plane orientation; physical collision frame preserved; exact rescaling')


if __name__ == '__main__':
    main()
