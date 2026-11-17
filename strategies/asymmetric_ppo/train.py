"""Outcome-based PPO fine tuning with a privileged, training-only critic.

Actor: the unchanged 142-feature causal TemporalPolicy; no simulator state.
Critic: actor history plus body-relative geometry, dynamics and actuator queue.
PPO scores sampled pre-tanh actions, so saturation never changes likelihoods.
The simulator is stepped under no_grad: boolean outcomes supply policy gradients.
"""
from __future__ import annotations

import argparse
import copy
import dataclasses
import hashlib
import json
from pathlib import Path
import time

import torch
from torch import nn
from torch.distributions import Normal

from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.evaluation import evaluate
from train.temporal_policy import TemporalPolicy


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def pre_tanh(actor, x):
    """Distribution location, before the policy's output tanh."""
    return actor.net((x-actor.obs_mean)/actor.obs_std)


@torch.no_grad()
def critic_input(env, actor, x):
    """Privileged values cannot enter actor inputs or its history encoder."""
    R = quat_to_R(env.s.q)
    Rt = R.transpose(-1, -2)
    rel = (Rt @ (env.p_G-env.s.p).unsqueeze(-1)).squeeze(-1)
    vel = (Rt @ env.s.v.unsqueeze(-1)).squeeze(-1)
    gate = (Rt @ env.R_G).flatten(1)
    dr = torch.stack((env.dr['mass']/env.p.body.mass-1,
                      env.dr['thrust_gain']-1, env.dr['drag_scale']-1,
                      env.dr['tau_scale']-1, env.delay_extra/.06), -1)
    queue_scale = x.new_tensor([env.p.body.max_thrust] + [env.p.body.max_rate]*3)
    return torch.cat((((x-actor.obs_mean)/actor.obs_std).clamp(-10, 10),
        rel/5, vel/3, gate, env.s.w/10, env.s.T[:, None]/env.p.body.max_thrust,
        dr, env.command_queue.flatten(1)/queue_scale.repeat(env.command_queue.shape[1]),
        env.kstep[:, None]/env.horizon), -1)


def outcome_reward(env, cost, info):
    """Existing dense cost, but an exact boolean terminal cost for score RL.

    The original sigmoid terminal cost exists for pathwise BPTT gradients.
    Score-function PPO can instead use the exact collision outcome. A positive
    success bonus further distinguishes passing from narrowly clipping a bar.
    """
    t = env.p.task
    exact = (info['hit'].float()*t.coll_penalty +
             info['timeout'].float()*t.timeout_penalty)
    return -(cost-env.cost_terms['term']+exact)/t.coll_penalty + info['success'].float()


def gae(rewards, values, dones, last_value, gamma, lam):
    """Done masks stop BOTH value bootstrap and cross-episode credit."""
    advantages = torch.zeros_like(rewards)
    acc = torch.zeros_like(last_value)
    next_value = last_value
    for t in reversed(range(len(rewards))):
        live = (~dones[t]).to(rewards.dtype)
        delta = rewards[t] + gamma*next_value*live-values[t]
        acc = delta + gamma*lam*live*acc
        advantages[t] = acc
        next_value = values[t]
    return advantages, advantages+values


class Critic(nn.Module):
    def __init__(self, dim):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(dim, 256), nn.Tanh(),
                                 nn.Linear(256, 256), nn.Tanh(), nn.Linear(256, 1))
        nn.init.zeros_(self.net[-1].weight)
        nn.init.zeros_(self.net[-1].bias)

    def forward(self, features):
        return self.net(features).squeeze(-1)


class Collector:
    def __init__(self, p, actor, n, device):
        self.env = GapEnv(p, device)
        self.obs = self.env.reset(n, informed_p=0., horizon=p.task.horizon)
        actor.reset_history()
        actor.history_period_s = p.body.dt_ctrl
        self.x = actor.encode(self.obs)

    @torch.no_grad()
    def rollout(self, actor, critic, std, steps, gamma, lam):
        fields = {k: [] for k in ('x', 'c', 'z', 'logp', 'reward', 'value', 'done')}
        counts = dict(success=0, collision=0, timeout=0)
        for _ in range(steps):
            c = critic_input(self.env, actor, self.x)
            value = critic(c)
            dist = Normal(pre_tanh(actor, self.x), std)
            z = dist.sample()
            logp = dist.log_prob(z).sum(-1)
            obs, cost, done, info = self.env.step(torch.tanh(z))
            reward = outcome_reward(self.env, cost, info)
            for key, val in zip(fields, (self.x, c, z, logp, reward, value, done)):
                fields[key].append(val)
            for name, key in (('success', 'success'), ('collision', 'hit'), ('timeout', 'timeout')):
                counts[name] += int(info[key].sum())
            self.obs = self.env.reset_where(done, obs, informed_p=0., horizon=self.env.horizon)
            # New episodes start with repeated initial observations, just as
            # TemporalPolicy.encode and the deployed causal adapter do.
            actor.history[done] = self.obs[done, None]
            self.x = actor.encode(self.obs)
        buf = {k: torch.stack(v) for k, v in fields.items()}
        last = critic(critic_input(self.env, actor, self.x))
        advantage, returns = gae(buf['reward'], buf['value'], buf['done'], last, gamma, lam)
        buf['advantage'], buf['returns'] = advantage, returns
        return {k: v.flatten(0, 1) for k, v in buf.items()}, counts


@torch.no_grad()
def selection_eval(p, actor, n=512):
    history, period = actor.history, actor.history_period_s
    try:
        # Selection evaluation must not perturb the training noise stream.
        with torch.random.fork_rng(devices=[torch.cuda.current_device()]):
            return evaluate(p, actor.act, 'cuda', n=n, seed=1234)
    finally:
        actor.history, actor.history_period_s = history, period


def update(actor, critic, anchor, std, buf, aopt, copt, args, actor_enabled=True):
    n = len(buf['x'])
    adv = buf['advantage']
    adv = (adv-adv.mean())/adv.std().clamp_min(1e-6)
    with torch.no_grad():
        ref = pre_tanh(anchor, buf['x'])
    report = dict(actor_loss=0., critic_loss=0., kl=0., anchor_kl=0., updates=0)
    stop_actor = False
    for _ in range(args.epochs):
        for ids in torch.randperm(n, device=std.device).split(args.batch):
            value = critic(buf['c'][ids])
            vloss = (value-buf['returns'][ids]).square().mean()
            copt.zero_grad(set_to_none=True)
            vloss.backward()
            nn.utils.clip_grad_norm_(critic.parameters(), 1.)
            copt.step()
            report['critic_loss'] += float(vloss.detach())
            report['updates'] += 1
            if not actor_enabled or stop_actor:
                continue
            mu = pre_tanh(actor, buf['x'][ids])
            dist = Normal(mu, std)
            logp = dist.log_prob(buf['z'][ids]).sum(-1)
            logratio = logp-buf['logp'][ids]
            ratio = logratio.exp()
            kl = ((ratio-1)-logratio).mean()
            if kl.detach() > args.target_kl:
                stop_actor = True
                continue
            surrogate = torch.minimum(ratio*adv[ids],
                                       ratio.clamp(1-args.clip, 1+args.clip)*adv[ids])
            anchor_kl = .5*((mu-ref[ids])/std).square().sum(-1).mean()
            loss = -surrogate.mean() + args.anchor_weight*anchor_kl
            aopt.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(actor.parameters(), 1.)
            aopt.step()
            report['actor_loss'] += float(loss.detach())
            report['kl'] = max(report['kl'], float(kl.detach()))
            report['anchor_kl'] = float(anchor_kl.detach())
    for key in ('critic_loss', 'actor_loss'):
        report[key] /= report['updates']
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cfg', default='cfg/hardware-current.json')
    ap.add_argument('--init', default='strategies/visual_inertial/best/policy.pt')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--seed', type=int, default=61)
    ap.add_argument('--iterations', type=int, default=160)
    ap.add_argument('--envs', type=int, default=256)
    ap.add_argument('--steps', type=int, default=128)
    ap.add_argument('--epochs', type=int, default=4)
    ap.add_argument('--batch', type=int, default=8192)
    ap.add_argument('--actor-lr', type=float, default=1e-5)
    ap.add_argument('--critic-lr', type=float, default=3e-4)
    ap.add_argument('--std', type=float, nargs=4, default=[.04, .03, .03, .03])
    ap.add_argument('--gamma', type=float, default=.997)
    ap.add_argument('--lam', type=float, default=.95)
    ap.add_argument('--clip', type=float, default=.15)
    ap.add_argument('--target-kl', type=float, default=.015)
    ap.add_argument('--anchor-weight', type=float, default=.02)
    ap.add_argument('--critic-warmup', type=int, default=5)
    ap.add_argument('--eval-every', type=int, default=10)
    ap.add_argument('--resume', action='store_true')
    args = ap.parse_args()
    if min(args.envs, args.steps, args.epochs, args.batch, args.eval_every, *args.std) <= 0:
        ap.error('positive batch sizes, periods and exploration scales required')
    if not 0 < args.gamma <= 1 or not 0 <= args.lam <= 1:
        ap.error('invalid discount or GAE lambda')
    if args.out.exists() and not args.resume:
        ap.error('use a new output or --resume')
    torch.set_num_threads(4)
    torch.manual_seed(args.seed)
    torch.backends.cuda.matmul.allow_tf32 = True
    p = load(args.cfg)
    effective = dataclasses.asdict(p)
    recipe = {k: v for k, v in vars(args).items() if k not in ('out', 'resume', 'iterations')}
    paths = [__file__, 'train/temporal_policy.py', 'train/policy.py', 'sim/env.py',
             'sim/params.py', 'sim/quad.py', 'sim/camera.py', 'sim/thrust.py']
    sources = {str(s): sha(s) for s in paths}
    ck = torch.load(args.init, weights_only=False, map_location='cuda')
    if ck.get('architecture') != 'temporal' or ck.get('effective_cfg') != effective:
        raise ValueError('requires a temporal checkpoint trained on the same effective configuration')
    actor = TemporalPolicy(hidden=ck['hidden'], history_indices=ck['history_indices'],
                           history_delays=ck['history_delays']).cuda()
    actor.load_state_dict(ck['state_dict'])
    anchor = copy.deepcopy(actor).eval().requires_grad_(False)
    collector = Collector(p, actor, args.envs, 'cuda')
    critic = Critic(critic_input(collector.env, actor, collector.x).shape[-1]).cuda()
    aopt = torch.optim.Adam(actor.parameters(), lr=args.actor_lr)
    copt = torch.optim.Adam(critic.parameters(), lr=args.critic_lr)
    std = torch.tensor(args.std, device='cuda')
    args.out.mkdir(parents=True, exist_ok=True)
    start, begin, best = time.monotonic(), 1, -1.

    def checkpoint(iteration, metrics):
        return dict(state_dict=actor.state_dict(), hidden=ck['hidden'], architecture='temporal',
                    history_indices=actor.history_indices, history_delays=actor.history_delays,
                    effective_cfg=effective, cfg=args.cfg, seed=args.seed, round=iteration,
                    eval_sel=metrics, algorithm='asymmetric_ppo', training_recipe=recipe,
                    init_sha256=sha(args.init))

    if args.resume:
        saved = torch.load(args.out/'last.pt', weights_only=False, map_location='cuda')
        if (saved['training_recipe'] != recipe or saved['effective_cfg'] != effective
                or saved['source_sha256'] != sources or saved['init_sha256'] != sha(args.init)):
            raise ValueError('resume requires the exact recipe, configuration, sources and initialization')
        actor.load_state_dict(saved['state_dict'])
        critic.load_state_dict(saved['critic'])
        aopt.load_state_dict(saved['actor_optimizer'])
        copt.load_state_dict(saved['critic_optimizer'])
        collector = saved['collector']
        actor.history = saved['history']
        actor.history_period_s = p.body.dt_ctrl
        torch.set_rng_state(saved['cpu_rng'].cpu())
        torch.cuda.set_rng_state(saved['cuda_rng'].cpu())
        begin, best = saved['round']+1, saved['best']
    else:
        manifest = dict(args={k: str(v) if isinstance(v, Path) else v for k,v in vars(args).items()},
                        effective_cfg=effective, training_recipe=recipe, source_sha256=sources,
                        init_sha256=sha(args.init), torch=torch.__version__,
                        gpu=torch.cuda.get_device_name(), critic_dim=critic.net[0].in_features,
                        reward='(-existing_dense_cost-exact_terminal_cost)/40 + success',
                        selection='SEL1234/n512 including the unchanged initialization')
        (args.out/'training-manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        p.to_json(args.out/'config.json')
        metrics = selection_eval(p, actor)
        best = metrics['success']
        torch.save(checkpoint(0, metrics), args.out/'best.pt')
        print(json.dumps(dict(iteration=0, **metrics)), flush=True)

    for iteration in range(begin, args.iterations+1):
        buf, counts = collector.rollout(actor, critic, std, args.steps, args.gamma, args.lam)
        report = update(actor, critic, anchor, std, buf, aopt, copt, args,
                        actor_enabled=iteration > args.critic_warmup)
        metrics = None
        if iteration % args.eval_every == 0 or iteration == args.iterations:
            metrics = selection_eval(p, actor)
            torch.save(checkpoint(iteration, metrics), args.out/f'round-{iteration:03d}.pt')
            if metrics['success'] > best:
                best = metrics['success']
                torch.save(checkpoint(iteration, metrics), args.out/'best.pt')
        row = dict(iteration=iteration, seconds=time.monotonic()-start,
                   steps=iteration*args.envs*args.steps, terminal_counts=counts,
                   rollout_reward=float(buf['reward'].mean()), best_sel=best,
                   **report, eval_sel=metrics)
        print(json.dumps(row), flush=True)
        with (args.out/'metrics.jsonl').open('a') as f:
            f.write(json.dumps(row)+'\n')
        # Exact continuation includes live episodes, causal histories, RNG,
        # both optimizers and critic; initialization alone is not a resume.
        state = checkpoint(iteration, metrics)
        state.update(critic=critic.state_dict(), actor_optimizer=aopt.state_dict(),
                     critic_optimizer=copt.state_dict(), collector=collector,
                     history=actor.history, cpu_rng=torch.get_rng_state(),
                     cuda_rng=torch.cuda.get_rng_state(), source_sha256=sources, best=best)
        tmp = args.out/'last.pt.tmp'
        torch.save(state, tmp)
        tmp.replace(args.out/'last.pt')


if __name__ == '__main__':
    main()
