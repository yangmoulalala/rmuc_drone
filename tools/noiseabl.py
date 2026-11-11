"""Is the student limited by perception noise or by imitation quality?

    python tools/noiseabl.py --ckpt runs/x/last.pt [--cfg cfg/tuned.json]

Evaluates one checkpoint (SEL_SEED, fresh starts, full horizon) under
  full       : perception noise on, sigma_v on            (the real task)
  no_sigv    : sigma_v = 0
  no_percept : perception noise off (centre/corner px, range, normal, dropout)
  clean      : both off
plus the privileged expert under the same conditions.  A large jump from
`full` to `clean` means the observation, not the learner, is the ceiling.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

import sim.env as E
from sim.params import Params, load
from train.bptt import SEL_SEED, policy_fn
from train.policy import Policy

ap = argparse.ArgumentParser()
ap.add_argument("--ckpt", required=True)
ap.add_argument("--cfg", default="cfg/tuned.json")
ap.add_argument("--n", type=int, default=512)
args = ap.parse_args()
dev = "cuda" if torch.cuda.is_available() else "cpu"
ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
pol.load_state_dict(ck["state_dict"])
pol.eval()


@torch.no_grad()
def run(p, fn, percept_noise):
    env = E.GapEnv(p, dev)
    env.perc.noise = percept_noise
    gen = torch.Generator(device=dev).manual_seed(SEL_SEED)
    torch.manual_seed(SEL_SEED)
    env._d_min, env._d_max = p.task.d_min, p.task.d_max
    obs = env.reset(args.n, gen=gen, informed_p=0.0, horizon=p.task.horizon)
    for _ in range(p.task.horizon):
        obs, _, done, _ = env.step(fn(env, obs))
        if done.all():
            break
    return env.stat["success"].mean().item()


from sim.expert import expert_action   # noqa: E402

for tag, sigv0, pn in (("full", False, True), ("no_sigv", True, True),
                       ("no_percept", False, False), ("clean", True, False)):
    p = load(args.cfg) if args.cfg else Params()
    if sigv0:
        p.task.sigma_v = 0.0
    s = run(p, policy_fn(pol), pn)
    print(f"{tag:11s} student succ {s:.3f}", flush=True)
