"""Does the informed reset produce PHYSICAL, useful start states?

Before trusting it in training, check the distribution it generates:
  - is every initial state airborne and inside the funnel?
  - does the baseline controller succeed from it?  (if the teacher cannot fly
    from these states, they are not on the good-approach manifold and the
    reset is teaching the policy nonsense)
  - what fraction of them are "already nearly through the gate"?

    python tools/ircheck.py
"""
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

from sim.env import GapEnv                     # noqa: E402
from sim.params import Params                  # noqa: E402
from tools.costcheck import baseline           # noqa: E402


def main():
    p = Params()
    p.task.horizon = 150
    for ip in (0.0, 0.5, 1.0):
        e = GapEnv(p, "cpu")
        e._d_max, e._d_min = 3.0, 0.45
        torch.manual_seed(0)
        n = 512
        obs = e.reset(n, informed_p=ip)

        d = e._signed_dist(e.s.p, e.p_G, e.R_G)
        speed = e.s.v.norm(dim=-1)
        n_G = e.R_G[:, :, 0]
        v_close = -(e.s.v * n_G).sum(-1)
        print(f"== informed_p={ip}")
        print(f"   dist to gate   {d.mean():.2f} m  [{d.min():.2f},{d.max():.2f}]")
        print(f"   speed          {speed.mean():.2f} m/s [{speed.min():.2f},{speed.max():.2f}]")
        print(f"   closing speed  {v_close.mean():+.2f} m/s"
              f"  negative (receding) {(v_close < 0).float().mean():.1%}")
        print(f"   fraction d<0.6 m {(d < 0.6).float().mean():.1%}"
              f"   d<1.0 m {(d < 1.0).float().mean():.1%}")

        # can the teacher fly from these states?
        tot = torch.zeros(n)
        for _ in range(p.task.horizon):
            a = baseline(e, obs, 0)
            obs, c, done, _ = e.step(a)
            tot = tot + c
        s = e.stat
        print(f"   BASELINE from these starts: succ {s['success'].mean():.1%}"
              f"  coll {s['collision'].mean():.1%}"
              f"  tmo {s['timeout'].mean():.1%}"
              f"   cost {tot.mean():.1f}")
        print()


if __name__ == "__main__":
    main()
