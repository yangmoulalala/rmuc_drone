"""Where does the huge BPTT gradient come from?

The fixed-batch test showed gradient norms of 1e4-5e4 while the CLIP is 5, so
every step is a pure direction step with a magnitude that has no relation to
the loss landscape -- which is exactly why the loss walks uphill.

This attributes the gradient to (a) each cost term and (b) each parameter
tensor, so the culprit is identified instead of guessed.

    python tools/gradterms.py --init runs/dagger/last.pt --horizon 40
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402


def rollout(env, pol, horizon, seed=7):
    """Return per-step dicts of cost terms AND the per-term totals."""
    torch.manual_seed(seed)
    obs = env.reset(env.n)
    per_term = []
    for _ in range(horizon):
        a = pol(obs)
        obs, cost, done, _ = env.step(a)
        per_term.append(dict(env.cost_terms))
    return obs, per_term


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--init", type=str, default="runs/dagger/last.pt")
    ap.add_argument("--envs", type=int, default=32)
    ap.add_argument("--horizon", type=int, default=40)
    ap.add_argument("--d-max", type=float, default=3.0)
    args = ap.parse_args()

    dev = "cuda" if torch.cuda.is_available() else "cpu"
    p = Params()
    p.task.horizon = args.horizon
    env = GapEnv(p, dev)
    env._d_max, env._d_min = args.d_max, p.task.d_min
    env.n = args.envs

    pol = Policy(hidden=96).to(dev)
    ck = torch.load(args.init, map_location=dev, weights_only=False)
    pol.load_state_dict(ck["state_dict"])

    # one forward pass, keeping the graph for the terms
    torch.manual_seed(7)
    obs = env.reset(env.n)
    terms = {}
    for _ in range(args.horizon):
        a = pol(obs)
        obs, cost, done, _ = env.step(a)
        for k, v in env.cost_live.items():
            terms[k] = terms.get(k, 0.0) + v.mean()

    print(f"horizon {args.horizon}, envs {args.envs}, dt {p.body.dt_ctrl}\n")
    print(f"{'term':10s} {'sum':>12s} {'grad_norm':>12s} {'grad/sum':>10s}")
    rows = []
    for k, v in sorted(terms.items(), key=lambda kv: -float(kv[1])):
        # accumulate grads for this term alone
        pol.zero_grad(set_to_none=True)
        if v.requires_grad:
            v.backward(retain_graph=True)
        g = torch.sqrt(sum((pr.grad ** 2).sum() for pr in pol.parameters()
                           if pr.grad is not None) + torch.zeros(()))
        gn = float(g)
        sv = float(v)
        rows.append((k, sv, gn))
        print(f"{k:10s} {sv:12.4f} {gn:12.3f} {gn/max(abs(sv),1e-9):10.3f}")

    # per-parameter-tensor gradient norm of the FULL loss
    pol.zero_grad(set_to_none=True)
    tot = sum(terms.values())
    tot.backward()
    print(f"\nfull loss = {float(tot):.3f}")
    print(f"{'parameter':28s} {'value_norm':>12s} {'grad_norm':>12s} {'ratio':>10s}")
    for name, pr in pol.named_parameters():
        if pr.grad is None:
            continue
        gn = float(pr.grad.norm())
        pn = float(pr.detach().norm())
        print(f"{name:28s} {pn:12.3f} {gn:12.3f} {gn/max(pn,1e-9):10.4f}")


if __name__ == "__main__":
    main()
