"""How much does the measured success rate move between TRAINING SEEDS?

Every BPTT/DAgger run resamples states and sensor noise, so two runs of the
identical configuration give two different policies.  Before ANY improvement
claim ("informed reset gives +7.6 points") is believable, that natural spread
has to be measured -- otherwise the claim is about the seed, not the method.

Two kinds of variance, and they are different:
  * EVAL variance  - same checkpoint, different evaluation seeds.  Shrinks with
    more eval episodes (it is a binomial count).
  * TRAIN variance - different training seeds, same config.  Does NOT shrink
    with more evaluation; it is a property of the optimisation.

This measures the second one, which is the one improvement claims are usually
silently built on.

    python tools/seedspread.py --iters 60 --seeds 4
"""
import argparse
import os
import re
import subprocess
import sys

sys.path.insert(0, "/home/yang/drone")


def train(seed, out, iters, extra):
    cmd = [sys.executable, "train/bptt.py",
           "--init", "runs/dagger/last.pt",
           "--out", out, "--envs", "512", "--iters", str(iters),
           "--lr", "1e-4", "--d-max", "3", "--horizon", "150",
           "--segmented", "--seg", "60", "--eval-every", str(iters),
           "--seed", str(seed)] + extra
    r = subprocess.run(cmd, capture_output=True, text=True, cwd="/home/yang/drone")
    m = re.findall(r"EVAL success=([\d.]+)", r.stdout)
    if not m:
        print(f"  seed {seed}: FAILED\n{r.stdout[-800:]}\n{r.stderr[-800:]}")
        return None
    return float(m[-1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=4)
    ap.add_argument("--iters", type=int, default=60)
    ap.add_argument("--extra", type=str, default="--ir-p 0.5")
    args = ap.parse_args()

    extra = args.extra.split() if args.extra else []
    vals = []
    print(f"config: {args.extra}   iters={args.iters}")
    for s in range(args.seeds):
        out = f"/home/yang/drone/runs/sp_{s}"
        os.makedirs(out, exist_ok=True)
        v = train(s, out, args.iters, extra)
        if v is not None:
            vals.append(v)
            print(f"  seed {s}: eval success {v:.3f}")

    if len(vals) > 1:
        m = sum(vals) / len(vals)
        sd = (sum((x - m) ** 2 for x in vals) / (len(vals) - 1)) ** 0.5
        print(f"\n  mean {m:.3f}  std {sd:.3f}  range {min(vals):.3f}..{max(vals):.3f}")
        print(f"  -> an improvement must exceed ~{2*sd:.2f} to be convincing")


if __name__ == "__main__":
    main()
