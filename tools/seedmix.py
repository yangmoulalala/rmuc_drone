"""Is the seed variance BIAS or BISTABILITY?

Two very different situations produce the same "success 4.5% .. 14.5%" spread:

  * the runs are all equivalent, and the spread is just the measurement
    (binomial) noise plus a little optimisation noise.
  * the runs fall into different behavioural attractors -- some seeds learn
    "approach and crash", others "hover and time out".  Then averaging them is
    meaningless and the fix is not more compute, it is removing the attractor.

The diagnostic: for each seed, report the OUTCOME MIX, not just success.  A
single attractor gives a similar mix across seeds; bistability gives clusters.

    python tools/seedmix.py --iters 150
"""
import argparse
import os
import re
import subprocess
import sys

sys.path.insert(0, "/home/yang/drone")


def train(seed, out, iters, extra):
    cmd = [sys.executable, "train/bptt.py",
           "--init", "runs/dagger/last.pt", "--out", out,
           "--envs", "512", "--iters", str(iters), "--lr", "1e-4",
           "--d-max", "3", "--horizon", "150", "--segmented", "--seg", "60",
           "--eval-every", str(iters), "--seed", str(seed)] + extra
    r = subprocess.run(cmd, capture_output=True, text=True, cwd="/home/yang/drone")
    m = re.findall(r"EVAL success=([\d.]+) collision=([\d.]+) miss=([\d.]+) timeout=([\d.]+)", r.stdout)
    if not m:
        return None
    return [float(x) for x in m[-1]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--iters", type=int, default=150)
    ap.add_argument("--extra", type=str, default="--ir-p 0.5")
    args = ap.parse_args()
    extra = args.extra.split() if args.extra else []

    print(f"{'seed':>4s} {'succ':>7s} {'coll':>7s} {'miss':>7s} {'tmo':>7s}")
    rows = []
    for s in range(args.seeds):
        out = f"/home/yang/drone/runs/sm_{s}"
        os.makedirs(out, exist_ok=True)
        r = train(s, out, args.iters, extra)
        if r is None:
            print(f"{s:4d}   FAILED")
            continue
        rows.append(r)
        print(f"{s:4d} {r[0]:7.3f} {r[1]:7.3f} {r[2]:7.3f} {r[3]:7.3f}")

    if len(rows) > 1:
        import statistics as st
        for i, nm in enumerate(("succ", "coll", "miss", "tmo")):
            col = [r[i] for r in rows]
            print(f"\n{nm:5s} mean {st.mean(col):.3f}  std {st.stdev(col):.3f}"
                  f"  spread {max(col)-min(col):.3f}")


if __name__ == "__main__":
    main()
