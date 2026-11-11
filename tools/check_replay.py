"""Cross-check: does tools/replay.py's rollout agree with train/bptt.py evaluate()?

Same seed, same n, same protocol.  If the two disagree, the replay data is not
the data the reported numbers came from and the page would be lying.

    python tools/check_replay.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch

from sim.params import load
from train.bptt import evaluate, policy_fn
from train.policy import Policy
from tools.replay import record

dev = "cuda" if torch.cuda.is_available() else "cpu"
p = load("cfg/tuned.json")
ck = torch.load("runs/h192near_r22.pt", map_location=dev, weights_only=False)
pol = Policy(hidden=ck.get("hidden", 192)).to(dev)
pol.load_state_dict(ck["state_dict"])
pol.eval()

ok_all = True
for n in (24, 256):
    ref = evaluate(p, policy_fn(pol), dev, n=n, seed=98765, bands=False)
    eps = record(p, pol, dev, n, 98765)
    succ = sum(e["outcome"] == "success" for e in eps) / n
    coll = sum(e["outcome"] == "collision" for e in eps) / n
    tmo = sum(e["outcome"] == "timeout" for e in eps) / n
    print(f"n={n:4d}  evaluate: succ {ref['success']:.4f} coll {ref['collision']:.4f} "
          f"tmo {ref['timeout']:.4f} v_gate {ref['v_gate']:.3f} margin {ref['margin_mm']:+.2f}")
    print(f"        replay  : succ {succ:.4f} coll {coll:.4f} tmo {tmo:.4f}")
    ok = abs(succ - ref["success"]) < 1e-9 and abs(coll - ref["collision"]) < 1e-9
    ok_all &= ok
    print(f"        {'MATCH' if ok else 'MISMATCH'}")

print("\nOK" if ok_all else "\nFAILED: replay data does not match the evaluation")
sys.exit(0 if ok_all else 1)
