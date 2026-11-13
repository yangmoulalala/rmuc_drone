"""Verify unavailable onboard features cannot leak into policy observations."""
import copy

import torch

from sim.env import GapEnv
from sim.params import Params


def main():
    native = Params()
    native.task.d_min, native.task.d_max = 1.5, 3.0
    masked = copy.deepcopy(native)
    masked.cam.quad_features = False
    masked.task.thrust_feature = False
    envs, observations = [], []
    for p in (native, masked):
        torch.manual_seed(77)
        env = GapEnv(p, 'cpu')
        obs = env.reset(64, gen=torch.Generator().manual_seed(88), horizon=360)
        envs.append(env)
        observations.append(obs)
    assert observations[0][:, 14].sum() > 0, 'test must include measured-quad frames'
    for k in range(12):
        expected = observations[0].clone()
        expected[:, 11:15] = 0
        expected[:, 41] = 0
        torch.testing.assert_close(observations[1], expected, atol=0, rtol=0)
        torch.testing.assert_close(envs[0].s.p, envs[1].s.p, atol=0, rtol=0)
        torch.testing.assert_close(envs[0].s.v, envs[1].s.v, atol=0, rtol=0)
        # Deliberately make the hidden efficiency estimate non-neutral.
        for i, env in enumerate(envs):
            env.k_hat.fill_(1.2)
            torch.manual_seed(100 + k)
            action = torch.zeros(64, 4)
            action[:, 0] = -0.5
            observations[i], _, _, _ = env.step(action)
        assert observations[0][:, 41].abs().sum() > 0
    print('PASS: unavailable normal/mode/efficiency remain masked; dynamics and other inputs unchanged')


if __name__ == '__main__':
    main()
