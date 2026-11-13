"""BPTT training of the funnel-approach policy (truncated BPTT).

    python train/bptt.py --envs 256 --iters 600 --cfg cfg/tuned.json --out runs/x

How one iteration works
-----------------------
A batch of `--envs` episodes runs CONTINUOUSLY across iterations.  Each
iteration advances every episode by `--seg` steps, back-propagates the cost of
those steps, takes one optimiser step, and then cuts the graph
(`env.detach_state()`).  Episodes that end (success / collision / timeout) are
re-initialised individually and keep going.

So every state of a full 15 m -> 0 m approach is trained on, while each
gradient only spans `--seg` steps (well-conditioned, see tools/gradtimeline.py).

The previous "--segmented" mode re-RESET the batch every iteration and only
simulated the first `seg` steps (0.67 s).  Combined with horizon=seg, every
far start timed out without ever reaching the gate, the policy never saw the
states between ~1 s and the gate, and it learned to accelerate blindly
(evaluation: 9 m/s into the frame, 1% success).

Evaluation always uses fresh starts (informed_p=0) and the FULL horizon.
Model selection uses one seed, the reported test number another.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import torch

torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sim.env import OBS_DIM, GapEnv          # noqa: E402
from sim.expert import expert_action         # noqa: E402
from sim.params import Params, load          # noqa: E402
from train.policy import Policy              # noqa: E402

# --------------------------------------------------------------------------
# curriculum: (fraction_start, d_min, d_max, episode_horizon_steps)
# The horizon must allow a ~1.8 m/s approach from d_max with slack.
# --------------------------------------------------------------------------
CURRICULUM = [
    (0.00, 1.5, 3.0, 150),
    (0.25, 1.5, 6.0, 220),
    (0.50, 1.5, 11.0, 300),
    (0.70, 1.5, 15.0, 360),
]
BANDS = ((1.5, 3.0), (3.0, 6.0), (6.0, 11.0), (11.0, 15.0))
SEL_SEED, TEST_SEED = 1234, 98765


def phase_for(frac: float):
    cur = CURRICULUM[0]
    for c in CURRICULUM:
        if frac >= c[0]:
            cur = c
    return cur


# --------------------------------------------------------------------------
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


@torch.no_grad()
def obs_stats_from_expert(params, device, n=256):
    """Observation mean/std over states a competent controller visits, across
    all distances.  Without this the first layer sees o_b up to 30 m and
    log_r ~3.4 raw, and tanh saturates."""
    X = []
    for dmin, dmax in BANDS:
        env = GapEnv(params, device)
        env._d_max, env._d_min = dmax, dmin
        obs = env.reset(n, informed_p=0.0, horizon=params.task.horizon)
        for k in range(params.task.horizon):
            X.append(obs)
            obs, _, done, _ = env.step(expert_action(env))
            if done.all():
                break
    X = torch.cat(X, 0)
    mean = X.mean(0)
    # floor: near-constant features (valid, mode, ...) must not be amplified
    # 1000x when the policy visits states the expert never does
    std = X.std(0).clamp_min(0.05)
    return mean, std


# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    # Step time is flat in the batch size up to >=16k envs on a 4060 Ti
    # (launch-bound: 256 and 16384 envs both ~35 ms/step fwd+bwd), so a large
    # batch is nearly free.  NOTE: results are not comparable with the old
    # 256-env runs (different gradient noise).
    ap.add_argument("--envs", type=int, default=4096)
    ap.add_argument("--iters", type=int, default=600)
    ap.add_argument("--hidden", type=int, default=96)
    ap.add_argument("--lr", type=float, default=5e-4)
    ap.add_argument("--clip", type=float, default=1.0)
    ap.add_argument("--seg", type=int, default=32,
                    help="truncated-BPTT window (steps per gradient)")
    ap.add_argument("--out", type=str, default="runs/funnel")
    ap.add_argument("--eval-every", type=int, default=50)
    ap.add_argument("--eval-n", type=int, default=512)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--cfg", type=str, default=None)
    ap.add_argument("--init", type=str, default=None, help="checkpoint to fine-tune from")
    ap.add_argument("--d-max", type=float, default=None, help="override: disable curriculum")
    ap.add_argument("--bc-weight", type=float, default=0.0,
                    help="weight of the expert-imitation anchor added to the "
                         "BPTT loss (0 = pure BPTT)")
    ap.add_argument("--horizon", type=int, default=None, help="episode horizon override")
    ap.add_argument("--device", type=str, default=None)
    ap.add_argument("--ir-p", type=float, default=None,
                    help="informed-reset probability for TRAINING episodes "
                         "(default: task.ir_p; evaluation always uses 0)")
    ap.add_argument("--no-baseline", action="store_true",
                    help="skip evaluating the privileged expert at start")
    ap.add_argument("--no-compile", action="store_true",
                    help="disable torch.compile of the dynamics (1.7x faster, "
                         "gradients identical to 1e-4)")
    ap.add_argument("--segmented", action="store_true",
                    help="deprecated, ignored: training is always truncated BPTT now")
    args = ap.parse_args()
    if args.segmented:
        print("note: --segmented is obsolete (always truncated BPTT); ignored")

    torch.manual_seed(args.seed)
    device = args.device or ("cuda" if torch.cuda.is_available() else "cpu")
    if device.startswith("cuda") and not args.no_compile:
        # Only the dynamics are compiled: the integrator is ~70% of the kernel
        # launches.  Compiling the whole env.step recompiles on Python state
        # (self.k, o_prev is None) and is slower; perception compiled alone
        # was also slower.  Measured: 41 -> 25 ms/step at 4096 envs.
        import sim.env as _env_mod
        _env_mod.quad_step = torch.compile(_env_mod.quad_step, dynamic=False)
    params = load(args.cfg) if args.cfg else Params()
    ir_p = params.task.ir_p if args.ir_p is None else args.ir_p
    os.makedirs(args.out, exist_ok=True)

    policy = Policy(hidden=args.hidden).to(device)
    print(f"device={device}  params={policy.n_params()}  obs={OBS_DIM}  "
          f"seg={args.seg}  ir_p={ir_p}  delay={params.task.delay_s*1e3:.0f}ms  "
          f"dr={params.task.dr}  sigma_v={params.task.sigma_v}")
    if args.init:
        ck = torch.load(args.init, map_location=device, weights_only=False)
        policy.load_state_dict(ck["state_dict"])
        print(f"initialised from {args.init}")
    else:
        m, s = obs_stats_from_expert(params, device)
        with torch.no_grad():
            policy.obs_mean.copy_(m)
            policy.obs_std.copy_(s)
        print("observation normalisation fitted on expert rollouts")

    if not args.no_baseline:
        b = evaluate(params, expert_fn, device, n=args.eval_n, seed=TEST_SEED, bands=True)
        print("  BASELINE (privileged expert, test seed) "
              + " ".join(f"{k}={v:.3f}" for k, v in b.items() if k != "bands")
              + f" bands={b['bands']}", flush=True)

    opt = torch.optim.Adam(policy.parameters(), lr=args.lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=max(1, args.iters),
                                                       eta_min=args.lr * 0.05)

    env = GapEnv(params, device)
    env.n = args.envs
    cur_phase = None
    obs = None
    reset_kw = {}

    win = dict(n=0, succ=0, coll=0, tmo=0, fresh_n=0, fresh_succ=0)
    t0 = time.time()
    best = -1.0
    hist = []
    if args.init:
        # Fine-tuning: the initial policy is a candidate too.  Without this,
        # best.pt is just the best FINE-TUNED checkpoint, which can be worse
        # than what we started from.
        policy.eval()
        m0 = evaluate(params, policy_fn(policy), device, n=args.eval_n, seed=SEL_SEED)
        policy.train()
        print("  EVAL(sel, init) " + " ".join(f"{k}={v:.3f}" for k, v in m0.items()), flush=True)
        hist.append(dict(it=-1, eval_sel=m0))
        best = m0["success"]
        torch.save({"state_dict": policy.state_dict(), "hidden": args.hidden,
                    "eval_sel": m0, "it": -1}, os.path.join(args.out, "best.pt"))
    for it in range(args.iters):
        frac = it / max(1, args.iters - 1)
        ph = phase_for(frac)
        _, dmin, dmax, horizon = ph
        if args.d_max is not None:
            dmin, dmax = params.task.d_min, args.d_max
            horizon = args.horizon or params.task.horizon
        elif args.horizon is not None:
            horizon = args.horizon
        if (dmin, dmax, horizon) != cur_phase:
            # new curriculum phase: restart all episodes in the new band
            cur_phase = (dmin, dmax, horizon)
            env._d_max, env._d_min = dmax, dmin
            reset_kw = dict(d_max=dmax, d_min=dmin, informed_p=ir_p, horizon=horizon)
            obs = env.reset(args.envs, **reset_kw)
            print(f"-- phase d0=[{dmin},{dmax}] horizon={horizon}", flush=True)

        total = torch.zeros(args.envs, device=device)
        bc_acc = torch.zeros((), device=device)
        for _ in range(args.seg):
            a = policy(obs)
            if args.bc_weight > 0:
                # Expert anchor (DAgger-style labels on the states the policy
                # visits).  Truncated BPTT is myopic: the time/tgo saving of a
                # faster approach shows up inside the window, the collision it
                # causes often only after the graph was cut.  Unanchored
                # fine-tuning of the DAgger policy therefore drifted to speed
                # and collapsed 79.7% -> 7% (see AGENTS.md Sec.7).
                with torch.no_grad():
                    a_exp = expert_action(env)
                # obs.detach(): the anchor constrains THIS step's output only.
                # Through the live graph its gradient would also flow back
                # through the dynamics of the whole window (measured: gnorm
                # 776 -> 7331 with bc_weight=30).
                bc = ((policy(obs.detach()) - a_exp) ** 2).sum(-1)
                total = total + args.bc_weight * bc
                bc_acc = bc_acc + bc.mean().detach()
            obs, cost, done, info = env.step(a)
            total = total + cost
            if done.any():
                fresh = ~env.informed
                win["n"] += int(done.sum())
                win["succ"] += int(info["success"].sum())
                win["coll"] += int(info["hit"].sum())
                win["tmo"] += int(info["timeout"].sum())
                win["fresh_n"] += int((done & fresh).sum())
                win["fresh_succ"] += int((info["success"] & fresh).sum())
                obs = env.reset_where(done, obs, **reset_kw)

        loss = total.mean()
        opt.zero_grad(set_to_none=True)
        loss.backward()
        gn = torch.nn.utils.clip_grad_norm_(policy.parameters(), args.clip)
        opt.step()
        sched.step()
        env.detach_state()
        obs = obs.detach()

        if not torch.isfinite(loss):
            print(f"non-finite loss at it={it}; stopping", flush=True)
            break

        if it % 10 == 0 or it == args.iters - 1:
            nd = max(1, win["n"])
            line = dict(it=it, d_max=dmax, loss=loss.item(), gnorm=float(gn),
                        bc=float(bc_acc) / args.seg,
                        episodes=win["n"],
                        succ=win["succ"] / nd, coll=win["coll"] / nd, tmo=win["tmo"] / nd,
                        succ_fresh=win["fresh_succ"] / max(1, win["fresh_n"]),
                        sec=time.time() - t0)
            hist.append(line)
            print(" ".join(f"{k}={v:.3f}" if isinstance(v, float) else f"{k}={v}"
                           for k, v in line.items()), flush=True)
            win = {k: 0 for k in win}

        if (it + 1) % args.eval_every == 0 or it == args.iters - 1:
            policy.eval()
            m = evaluate(params, policy_fn(policy), device, n=args.eval_n, seed=SEL_SEED)
            policy.train()
            print("  EVAL(sel) " + " ".join(f"{k}={v:.3f}" for k, v in m.items()), flush=True)
            hist.append(dict(it=it, eval_sel=m))
            ck = {"state_dict": policy.state_dict(), "hidden": args.hidden,
                  "eval_sel": m, "it": it}
            if m["success"] > best:
                best = m["success"]
                torch.save(ck, os.path.join(args.out, "best.pt"))
            torch.save(ck, os.path.join(args.out, "last.pt"))
            with open(os.path.join(args.out, "log.json"), "w") as f:
                json.dump(hist, f, indent=1)

    # held-out test of the selected checkpoint
    ck = torch.load(os.path.join(args.out, "best.pt"), map_location=device, weights_only=False)
    policy.load_state_dict(ck["state_dict"])
    policy.eval()
    test = evaluate(params, policy_fn(policy), device, n=args.eval_n, seed=TEST_SEED, bands=True)
    ck["eval_test"] = test
    torch.save(ck, os.path.join(args.out, "best.pt"))
    hist.append(dict(test=test))
    with open(os.path.join(args.out, "log.json"), "w") as f:
        json.dump(hist, f, indent=1)
    print("  TEST(best, held-out seed) " + " ".join(
        f"{k}={v:.3f}" for k, v in test.items() if k != "bands") + f" bands={test['bands']}")
    print(f"done in {time.time()-t0:.1f}s, best sel success {best:.3f}")


if __name__ == "__main__":
    main()
