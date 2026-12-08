"""Shared fresh-start/full-horizon evaluation, independent of training entry points."""
import torch
from sim.env import GapEnv
from sim.expert import expert_action

torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True
BANDS = ((1.5, 3.0), (3.0, 6.0), (6.0, 11.0), (11.0, 15.0))
SEL_SEED, TEST_SEED = 1234, 98765

@torch.no_grad()
def run_episodes(params, act_fn, device, n, seed, dmin, dmax, horizon):
    """Closed-loop fresh-start episodes.  act_fn(env, obs) -> action."""
    env = GapEnv(params, device)
    gen = torch.Generator(device=device).manual_seed(seed)
    torch.manual_seed(seed)            # perception noise uses the global RNG
    env._d_max, env._d_min = dmax, dmin
    obs = env.reset(n, gen=gen, informed_p=0.0, horizon=horizon)
    for _ in range(horizon):
        obs, _, done, _ = env.step(act_fn(env, obs))
        if done.all():
            break
    s = env.stat
    nf = float(n)
    if params.task.objective == 'continuous_impact':
        imp = env.impact_count
        total_hits = imp.sum().clamp_min(1)
        out = dict(
            success=(imp >= 2).to(torch.float32).mean().item(),
            hit1=(imp >= 1).to(torch.float32).mean().item(),
            hit2=(imp >= 2).to(torch.float32).mean().item(),
            hit3=(imp >= 3).to(torch.float32).mean().item(),
            mean_impacts=imp.mean().item(),
            mean_miss_impacts=env.miss_count.mean().item(),
            margin_mm=(s["margin"].sum() / total_hits).item() * 1e3,
            v_impact=(s["v_impact"].sum() / total_hits).item(),
            oob=s["oob"].sum().item() / nf,
            timeout=s["timeout"].sum().item() / nf,
        )
    else:
        crossed = (s["success"] + s["collision"] + s["miss"]).sum().clamp_min(1)
        out = dict(
            success=s["success"].sum().item() / nf,
            collision=s["collision"].sum().item() / nf,
            miss=s["miss"].sum().item() / nf,
            timeout=s["timeout"].sum().item() / nf,
            margin_mm=(s["margin"].sum() / s["success"].sum().clamp_min(1)).item() * 1e3,
            v_gate=(s["v_gate"].sum() / crossed).item(),
            t_cross=(s["t_term"].sum() / crossed).item(),
        )
    if params.thrust.enabled:
        commands = s['thrust_commands'].sum().clamp_min(1)
        out.update(thrust_local_fraction=(s['thrust_local'].sum()/commands).item(),
                   thrust_saturation_fraction=(s['thrust_saturated'].sum()/commands).item(),
                   mean_rc_us=(s['rc_sum'].sum()/commands).item())
    return out


def evaluate(params, act_fn, device, n=512, seed=SEL_SEED, horizon=None, bands=False):
    """Fresh starts over the full task range (and optionally per band)."""
    H = horizon or params.task.horizon
    out = run_episodes(params, act_fn, device, n, seed,
                       params.task.d_min, params.task.d_max, H)
    if bands:
        out["bands"] = {f"{a:g}-{b:g}": run_episodes(params, act_fn, device, n // 2,
                                                    seed + 7, a, b, H)["success"]
                        for a, b in BANDS}
    return out


def policy_fn(policy):
    return lambda env, obs: policy(obs)


def expert_fn(env, obs):
    return expert_action(env)
