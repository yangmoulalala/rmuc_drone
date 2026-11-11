"""Ablation: does the policy actually NEED o_dot (obs 38-40)?

This settles the "does the aircraft have to supply its velocity?" question
directly.  Three conditions, closed loop, same seed:

  normal   : o_dot as the simulator ships it (filtered 1-frame diff of o_b)
  zero     : o_dot = 0   -> if success is unchanged, no velocity information is
             needed at all and the vehicle can skip it entirely
  oracle   : o_dot = the TRUE gate-relative body velocity -> if this is much
             better than 'normal', the shipped o_dot is a poor velocity and a
             real estimator would help

The truth table decides whether to build a velocity estimator, not intuition.
"""
from __future__ import annotations

import sys

import numpy as np
import torch

from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy

BANDS = ((1.5, 3.0, 150), (3.0, 6.0, 220), (6.0, 11.0, 300), (11.0, 15.0, 400))


class ZeroDot(GapEnv):
    def _obs(self):
        o = super()._obs()
        o = o.clone()
        o[:, 38:41] = 0.0
        return o


class OracleDot(GapEnv):
    def _obs(self):
        o = super()._obs().clone()
        R = quat_to_R(self.s.q)
        v_body = torch.einsum("nji,nj->ni", R, self.s.v)
        o[:, 38:41] = (-v_body).clamp(-15.0, 15.0)   # gate is static
        return o


def run(mode, seed=98765, n=256, dmin=1.5, dmax=15.0, horizon=400,
        ckpt="runs/rec192_s1_r7.pt"):
    torch.manual_seed(seed)
    p = load("cfg/tuned.json")
    p.task.horizon = horizon
    cls = {"normal": GapEnv, "zero": ZeroDot, "oracle": OracleDot}[mode]
    env = cls(p, "cpu")
    env._d_max, env._d_min = dmax, dmin
    obs = env.reset(n, informed_p=0.0)

    ck = torch.load(ckpt, map_location="cpu", weights_only=False)
    pol = Policy(42, ck["hidden"])
    pol.load_state_dict(ck["state_dict"])
    pol.eval()

    for k in range(horizon):
        with torch.no_grad():
            a = pol(obs)
        obs, c, done, _ = env.step(a)
        if done.all():
            break
    return float((env.stat["success"] > 0).float().mean())


def main():
    seeds = (98765, 1234, 4242)
    print("closed loop, cfg/tuned, fresh start, full horizon")
    print(f"n=256 per band, mean of seeds {seeds}\n")
    print(f"{'mode':>10}" + "".join(f"{f'{a}-{b}':>11}" for a, b, _ in BANDS)
          + f"{'MEAN':>9}")
    out = {}
    for mode in ("normal", "zero", "oracle"):
        per = []
        for dmin, dmax, hz in BANDS:
            v = np.mean([run(mode, s, 256, dmin, dmax, hz) for s in seeds])
            per.append(v)
        out[mode] = np.array(per)
        print(f"{mode:>10}" + "".join(f"{x:11.3f}" for x in per)
              + f"{np.mean(per):9.3f}")
    print(f"\nzero  - normal = {np.mean(out['zero'] - out['normal']):+.3f}")
    print(f"oracle- normal = {np.mean(out['oracle'] - out['normal']):+.3f}")
    print("\ninterpretation:")
    if abs(np.mean(out['zero'] - out['normal'])) < 0.05:
        print("  o_dot is NOT load-bearing -> the vehicle needs no velocity at all")
    else:
        print("  o_dot matters -> the vehicle must reproduce the same differencing")
    return 0


if __name__ == "__main__":
    sys.exit(main())
