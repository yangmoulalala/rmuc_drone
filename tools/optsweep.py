"""Why does ADAM diverge where a plain gradient step does not?

The line search (tools/linesearch.py) proves the gradient DIRECTION is correct:
loss decreases monotonically as the step along -g grows, -2.7% at s=5e-3.
Yet training with Adam climbs.  So the difference is the optimiser, not the
model or the cost.

Adam divides each coordinate by a running RMS of its own gradient.  That makes
the step length per coordinate ~lr regardless of the gradient's true
magnitude, so on a loss whose curvature is wildly anisotropic (here: BPTT
through 100 steps of nonlinear dynamics) it takes the SAME size step in the
stiff directions as in the flat ones -> it overshoots and oscillates.

This runs both optimisers on the identical fixed batch and reports the loss
after each of N steps.  That is the whole argument, measured.

    python tools/optsweep.py --init runs/dagger/last.pt
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from train.policy import Policy                # noqa: E402

SEED = 7


def fixed_loss(env, pol, horizon, grad=True):
    torch.manual_seed(SEED)
    obs = env.reset(env.n)
    tot = torch.zeros(env.n)
    ctx = torch.enable_grad() if grad else torch.no_grad()
    with ctx:
        for _ in range(horizon):
            obs, c, done, _ = env.step(pol(obs))
            tot = tot + c
    return tot.mean()


def train(kind, lr, env, pol, horizon, steps, clip=5.0):
    if kind == "adam":
        opt = torch.optim.Adam(pol.parameters(), lr=lr)
    elif kind == "sgd":
        opt = torch.optim.SGD(pol.parameters(), lr=lr)
    else:
        raise ValueError(kind)
    hist = []
    for _ in range(steps):
        loss = fixed_loss(env, pol, horizon)
        opt.zero_grad(set_to_none=True)
        loss.backward()
        if clip:
            torch.nn.utils.clip_grad_norm_(pol.parameters(), clip)
        opt.step()
        hist.append(float(loss))
    return hist


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--init", type=str, default="runs/dagger/last.pt")
    ap.add_argument("--envs", type=int, default=32)
    ap.add_argument("--horizon", type=int, default=20)
    ap.add_argument("--steps", type=int, default=8)
    args = ap.parse_args()

    dev = "cpu"
    p = Params()
    p.task.horizon = 100
    env = GapEnv(p, dev)
    env._d_max, env._d_min = 3.0, p.task.d_min
    env.n = args.envs

    ck = torch.load(args.init, map_location=dev, weights_only=False)
    base = Policy(hidden=96).to(dev)
    base.load_state_dict(ck["state_dict"])
    sd0 = {k: v.clone() for k, v in base.state_dict().items()}

    L0 = float(fixed_loss(env, base, args.horizon, grad=False))
    print(f"fixed batch: envs={args.envs} H={args.horizon}  loss0={L0:.5f}\n")
    print(f"{'optimiser':22s} {'lr':>9s}  " +
          "  ".join(f"step{i+1}" for i in range(args.steps)))

    for kind, lr, clip in (("adam", 3e-4, 5.0), ("adam", 1e-4, 5.0),
                           ("adam", 3e-5, 5.0),
                           ("sgd", 1e-3, 5.0), ("sgd", 3e-3, 5.0),
                           ("sgd", 1e-2, 5.0), ("sgd", 3e-2, 5.0),
                           ("sgd", 1e-2, 0.0), ("sgd", 3e-2, 0.0)):
        pol = Policy(hidden=96).to(dev)
        pol.load_state_dict(sd0)
        hist = train(kind, lr, env, pol, args.horizon, args.steps, clip)
        tag = f"{kind} clip={clip:g}"
        print(f"{tag:22s} {lr:9.0e}  " + "  ".join(f"{h:8.4f}" for h in hist))


if __name__ == "__main__":
    main()
