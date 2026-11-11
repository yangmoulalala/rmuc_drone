"""Held-out evaluation of several run dirs (e.g. one per seed), per band.

    python tools/eval_seeds.py runs/dg_s0 runs/dg_s1 runs/dg_s2 [--cfg cfg/tuned.json]

For every run dir evaluates best.pt (selected on SEL_SEED) and last.pt on the
held-out TEST_SEED, fresh starts, full horizon; then prints mean +- std over
runs.  Also evaluates the privileged expert once as the reference.
"""
import argparse
import os
import statistics as st
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

from sim.params import Params, load
from train.bptt import BANDS, TEST_SEED, evaluate, expert_fn, policy_fn
from train.policy import Policy

ap = argparse.ArgumentParser()
ap.add_argument("runs", nargs="+")
ap.add_argument("--cfg", default="cfg/tuned.json")
ap.add_argument("--n", type=int, default=1024)
ap.add_argument("--which", nargs="+", default=["best", "last"])
args = ap.parse_args()
dev = "cuda" if torch.cuda.is_available() else "cpu"
p = load(args.cfg) if args.cfg else Params()
band_keys = [f"{a:g}-{b:g}" for a, b in BANDS]


def fmt(m):
    return (f"succ {m['success']:.3f}  coll {m['collision']:.3f}  tmo {m['timeout']:.3f}  "
            f"v_gate {m['v_gate']:.2f}  margin {m['margin_mm']:+.1f} mm  | "
            + "  ".join(f"{k}: {m['bands'][k]:.3f}" for k in band_keys))


ref = evaluate(p, expert_fn, dev, n=args.n, seed=TEST_SEED, bands=True)
print(f"{'expert (privileged)':28s} {fmt(ref)}")

for which in args.which:
    rows = []
    for r in args.runs:
        path = os.path.join(r, f"{which}.pt")
        if not os.path.exists(path):
            print(f"{path}: missing")
            continue
        ck = torch.load(path, map_location=dev, weights_only=False)
        pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
        pol.load_state_dict(ck["state_dict"])
        pol.eval()
        m = evaluate(p, policy_fn(pol), dev, n=args.n, seed=TEST_SEED, bands=True)
        rows.append(m)
        tag = f"{os.path.basename(r)}/{which} (round {ck.get('round', '?')})"
        print(f"{tag:28s} {fmt(m)}", flush=True)
    if len(rows) >= 2:
        def ms(xs):
            return f"{st.mean(xs):.3f}±{st.stdev(xs):.3f}"
        print(f"{'MEAN±STD ' + which:28s} succ {ms([m['success'] for m in rows])}  | "
              + "  ".join(f"{k}: {ms([m['bands'][k] for m in rows])}" for k in band_keys))
