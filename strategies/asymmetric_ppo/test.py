"""PPO episode boundaries, likelihoods, sensor isolation and continuation."""
import copy
import io
import torch

from sim.params import load
from strategies.asymmetric_ppo.train import Collector, Critic, critic_input, gae, pre_tanh, outcome_reward
from train.temporal_policy import TemporalPolicy


def main():
    torch.set_num_threads(4)
    torch.manual_seed(61)
    # Exact returns: a done must discard the value and advantage of the next
    # episode, including a timeout at the full configured horizon.
    r = torch.tensor([[1.], [2.], [3.]])
    v = torch.tensor([[.5], [.7], [.9]])
    done = torch.tensor([[False], [True], [False]])
    a, ret = gae(r, v, done, torch.tensor([4.]), 1., 1.)
    torch.testing.assert_close(ret, torch.tensor([[3.], [2.], [7.]]))
    torch.testing.assert_close(a, ret-v)
    actor = TemporalPolicy()
    p = load('cfg/hardware-current.json')
    collector = Collector(p, actor, 4, 'cpu')
    x = collector.x.clone()
    torch.testing.assert_close(torch.tanh(pre_tanh(actor, x)), actor(x))
    before = actor(x).detach()
    privileged_before = critic_input(collector.env, actor, x)
    collector.env.R_G *= -1
    collector.env.dr['mass'] *= 1.1
    collector.env.s.v += 2
    torch.testing.assert_close(actor(x), before, rtol=0, atol=0)
    assert not torch.equal(critic_input(collector.env, actor, x), privileged_before)
    # A live collector and its encoded observation must survive serialization.
    collector = Collector(p, actor, 4, 'cpu')
    critic = Critic(critic_input(collector.env, actor, collector.x).shape[-1])
    std = torch.tensor([.04, .03, .03, .03])
    collector.rollout(actor, critic, std, 3, .997, .95)
    stream = io.BytesIO()
    torch.save((collector, actor.history), stream)
    stream.seek(0)
    restored, hist = torch.load(stream, weights_only=False)
    second = copy.deepcopy(actor)
    second.history = hist
    rng = torch.get_rng_state()
    first_buf, _ = collector.rollout(actor, critic, std, 3, .997, .95)
    torch.set_rng_state(rng)
    second_buf, _ = restored.rollout(second, critic, std, 3, .997, .95)
    for k in first_buf:
        torch.testing.assert_close(first_buf[k], second_buf[k], rtol=0, atol=0)
    # A real timeout resets only that row and its causal history. Other live
    # rows must shift their existing history, rather than restarting it.
    keep = actor.history[1:, 1:].clone()
    collector.env.kstep[0] = p.task.horizon-1
    buf, counts = collector.rollout(actor, critic, std, 1, .997, .95)
    assert counts['timeout'] == 1 and buf['done'].tolist() == [True, False, False, False]
    torch.testing.assert_close(actor.history[0], collector.obs[0].expand_as(actor.history[0]))
    torch.testing.assert_close(actor.history[1:, :-1], keep, rtol=0, atol=0)
    # Boolean RL terminal reward distinguishes an actual pass from a clip,
    # even if the smoothed BPTT cost lies at the same sigmoid midpoint.
    collector.env.cost_terms['term'] = torch.tensor([20., 20., 60.])
    info = dict(success=torch.tensor([True, False, False]),
                hit=torch.tensor([False, True, False]),
                timeout=torch.tensor([False, False, True]))
    reward = outcome_reward(collector.env, torch.tensor([20., 20., 60.]), info)
    torch.testing.assert_close(reward, torch.tensor([1., -1., -1.5]))
    print('PASS: terminal GAE, pre-tanh mean, critic isolation, exact continuation, partial reset, boolean reward')


if __name__ == '__main__':
    main()
