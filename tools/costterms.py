"""Per-term cost decomposition, read straight out of the environment.

The env accumulates every additive term into ``e.cost_terms`` (detached) so
this script never re-implements a formula.  That matters: an earlier version
copied the formulas here and silently drifted out of sync with ``env.step``,
so the "diagnosis" was of the copy, not of the training cost.

What this answers: which term does the policy's gradient actually spend its
capacity on?  A term that is huge but un-improvable is a bug -- it drowns the
terms that can change, and the policy optimises the wrong number.

    python tools/costterms.py                        # hover
    python tools/costterms.py --ckpt runs/dagger/last.pt
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                    # noqa: E402

from sim.env import GapEnv                      # noqa: E402
from sim.params import Params                   # noqa: E402


def run(pol, tag, n=256, dmax=3.0, dmin=1.5, horizon=150, seed=0):
    torch.manual_seed(seed)
    p = Params()
    p.task.horizon = horizon
    e = GapEnv(p, "cpu")
    e._d_max, e._d_min = dmax, dmin
    obs = e.reset(n)

    acc = {}
    steps = 0
    prev_done = torch.zeros(n, dtype=torch.bool)
    for _ in range(horizon):
        a = pol(e, obs)
        obs, cost, done, _ = e.step(a)
        steps += 1
        # cost_terms are PER STEP (before the *dt).  The env zeroes the TOTAL
        # on episodes that were already finished, so apply the same mask here:
        # an episode contributes only on steps where it was still alive when
        # the step began.
        alive = (~prev_done).to(cost.dtype)
        for k, v in e.cost_terms.items():
            acc[k] = acc.get(k, 0.0) + float((v * alive).mean())
        prev_done = prev_done | done
        if prev_done.all():
            break

    s = e.stat
    nsucc = max(1.0, float(s["success"].sum()))
    ncoll = max(1.0, float(s["collision"].sum()))
    print(f"== {tag}  n={n}  d0=[{dmin},{dmax}]  steps={steps}")
    print(f"   succ {s['success'].sum().item()/n:.3f}  "
          f"coll {s['collision'].sum().item()/n:.3f}  "
          f"tmo {s['timeout'].sum().item()/n:.3f}")
    print(f"   margin on SUCCESS {s['margin'].sum().item()/nsucc*1e3:+8.1f} mm"
          f"   on IMPACT {s['margin_hit'].sum().item()/ncoll*1e3:+8.1f} mm")

    tot = sum(acc.values())
    print(f"   {'term':8s} {'mean/step':>10s} {'share':>7s}")
    for k, v in sorted(acc.items(), key=lambda kv: -kv[1]):
        print(f"   {k:8s} {v/steps:10.3f} {100*v/max(1e-9, tot):6.1f}%")
    print(f"   {'SUM':8s} {tot/steps:10.3f}    episode total "
          f"{tot*p.body.dt_ctrl:.1f}")
    if s["success"].sum() > 0:
        print(f"   cost per success: {tot*p.body.dt_ctrl/(s['success'].sum()/n):.1f}")
    print()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", type=str, default=None)
    ap.add_argument("--n", type=int, default=256)
    args = ap.parse_args()

    if args.ckpt:
        from tools.eval import load_policy
        pol_t = load_policy(args.ckpt, "cpu")
        run(lambda e, o: pol_t(o), args.ckpt, n=args.n)

    from train.policy import hover_action
    ha = hover_action()

    def hover(e, obs):
        a = torch.zeros(obs.shape[0], 4)
        a[:, 0] = ha
        return a

    run(hover, "HOVER", n=args.n)


if __name__ == "__main__":
    main()
