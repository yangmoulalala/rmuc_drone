"""Ensure mixed-length episodes never contribute post-terminal teacher data."""
from unittest.mock import patch

import torch

import train.dagger as dagger


class UnequalEpisodes:
    """Three flights end after 1, 2 and 4 steps, respectively."""
    def __init__(self, params, device):
        pass

    def reset(self, n, horizon=None, **kwargs):
        assert n == 3
        self.k = 0
        self.limit = torch.tensor([1, 2, 4])
        return self.observation()

    def observation(self):
        return torch.stack([torch.arange(3), torch.full((3,), self.k)], -1).float()

    def step(self, action):
        self.k += 1
        return self.observation(), None, self.k >= self.limit, None


def main():
    def teacher(env, obs, k):
        return obs.clone()

    with patch.object(dagger, 'GapEnv', UnequalEpisodes), patch.object(dagger, 'baseline', teacher):
        x, y = dagger.baseline_dataset(None, 'cpu', 3, 4)
        assert len(x) == 4 * (1 + 2 + 4)
        torch.testing.assert_close(x, y)
        for flight, length in enumerate((1, 2, 4)):
            times = x[x[:, 0] == flight, 1]
            assert torch.all(times < length)
            assert sorted(times.tolist()) == sorted(list(range(length)) * 4)
        student_x, student_y = dagger.dagger_round(
            None, lambda obs: torch.zeros_like(obs), 'cpu', 3, 4)
        assert len(student_x) == 4 * (0 + 1 + 3)
        torch.testing.assert_close(student_x, student_y)
        assert torch.all(student_x[:, 1] > 0)
        for flight, length in enumerate((1, 2, 4)):
            times = student_x[student_x[:, 0] == flight, 1]
            assert torch.all(times < length)
    print('PASS: teacher and student datasets exclude terminated episodes in mixed-length batches')
    import train.temporal_dagger as temporal
    class Encoder:
        def reset_history(self): pass
        def encode(self, obs): return obs.clone()
        def __call__(self, x): return x.clone()
    with patch.object(temporal, 'GapEnv', UnequalEpisodes), \
         patch.object(temporal, 'expert_action', lambda env:env.observation()), \
         patch.object(temporal, 'BANDS', ((1.,2.),)):
        # collect() gives the first band 3x episodes: one base env -> three.
        class P:
            class task: horizon=4
            class body: dt_ctrl=1/30
        x,y=temporal.collect(P(),Encoder(),1,77)
        assert len(x)==7
        for flight,length in enumerate((1,2,4)):
            assert torch.all(x[x[:,0]==flight,1]<length)
    print('PASS: temporal collection also excludes every post-terminal state')


if __name__ == '__main__':
    main()
