"""A/B the sigma_v hypothesis properly: 3 seeds, deploy path with and without
the artificial VIO noise, against the PyTorch reference.

If the deploy path with sigma_v=0.05 matches PyTorch, the port is exact and the
extra success is entirely the missing noise.  Single runs cannot settle a <10
point difference (AGENTS.md section 6: seed noise is +-5 points).
"""
from __future__ import annotations

import sys

import numpy as np
import torch

from deploy.test_closed_loop import BANDS, NpPolicy, run
from train.policy import Policy


def main(ckpt="runs/rec192_s1_r7.pt", n=384):
    ck = torch.load(ckpt, map_location="cpu", weights_only=False)
    tpol = Policy(42, ck["hidden"])
    tpol.load_state_dict(ck["state_dict"])
    tpol.eval()
    npol = NpPolicy(ckpt)

    seeds = (1234, 98765, 4242)
    rows = {}
    for tag, deploy, sv in (("torch", False, None),
                            ("deploy sv=0.05", True, 0.05),
                            ("deploy sv=0", True, 0.0)):
        per_band = np.zeros(len(BANDS))
        for s in seeds:
            for j, (dmin, dmax, hz) in enumerate(BANDS):
                st, _ = run(n, dmin, dmax, hz, s, deploy,
                            np_pol=npol, torch_pol=tpol, sigma_v=sv)
                per_band[j] += st / len(seeds)
        rows[tag] = per_band

    print(f"ckpt={ckpt}  n={n} per band, mean of seeds {seeds}")
    print(f"\n{'':18}" + "".join(f"{f'{a}-{b}':>11}" for a, b, _ in BANDS)
          + f"{'MEAN':>9}")
    for tag, r in rows.items():
        print(f"{tag:18}" + "".join(f"{v:11.3f}" for v in r) + f"{r.mean():9.3f}")
    d = rows["deploy sv=0.05"] - rows["torch"]
    print(f"\ndeploy(sv=0.05) - torch:  max |delta| = {np.abs(d).max():.3f}, "
          f"mean = {d.mean():+.3f}")
    print("  -> small => port is exact")
    return 0


if __name__ == "__main__":
    sys.exit(main())
