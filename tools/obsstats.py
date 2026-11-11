"""Inspect the observation normalisation baked into a checkpoint.

`Policy.forward` computes z = (obs - mean) / std with std clamped at 1e-3.  If
any channel is (nearly) constant then std hits that clamp and the channel is
multiplied by up to 1000 on its way into the network.  That does not change the
function much but it does change the GRADIENT by the same factor: the weight
column for that channel gets a gradient 1000x larger, so the gradient norm is
dominated by a few coordinates and any step large enough to matter in the other
coordinates destroys the output.

This prints, per channel, the mean, std as stored, and whether it was clamped.

    python tools/obsstats.py --ckpt runs/dagger/last.pt
"""
import argparse
import sys

sys.path.insert(0, "/home/yang/drone")

import torch                                   # noqa: E402

NAMES = (["g_b.x", "g_b.y", "g_b.z"]
         + [f"w.{c}" for c in "xyz"]
         + ["uv.u", "uv.v"]
         + ["valid"]
         + ["logr"]
         + ["aspect"]
         + [f"n_b.{c}" for c in "xyz"]
         + ["quad"]
         + ["uv_prev.u", "uv_prev.v"]
         + ["dlogr"]
         + ["age"]
         + [f"a_hist[{i}]" for i in range(16)]
         + [f"o_b.{c}" for c in "xyz"]
         + [f"o_dot.{c}" for c in "xyz"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", type=str, default="runs/dagger/last.pt")
    args = ap.parse_args()

    ck = torch.load(args.ckpt, map_location="cpu", weights_only=False)
    sd = ck["state_dict"]
    mean = sd.get("obs_mean")
    std = sd.get("obs_std")
    if mean is None:
        print("no normalisation buffers in this checkpoint")
        return
    print(f"{len(mean)} channels\n")
    print(f"{'#':>3s} {'name':14s} {'mean':>10s} {'std':>10s} {'1/std':>10s}  note")
    clamp = 0
    for i, (m, s) in enumerate(zip(mean.tolist(), std.tolist())):
        nm = NAMES[i] if i < len(NAMES) else f"ch{i}"
        note = ""
        if s <= 1.001e-3:
            note = "<-- CLAMPED, amplifies input x1000"
            clamp += 1
        elif s < 0.05:
            note = "<-- very small std, amplifies x%d" % round(1 / max(s, 1e-9))
        print(f"{i:3d} {nm:14s} {m:10.4f} {s:10.5f} {1/max(s,1e-9):10.1f}  {note}")
    print(f"\n{clamp} channels clamped to 1e-3")

    # what the gradient magnitude looks like per input column of layer 0
    if "net.0.weight" in sd:
        W = sd["net.0.weight"]
        col = W.detach().norm(dim=0) / std
        top = torch.topk(col, 6)
        print("\nnet.0.weight column norm / std  (the true input gain):")
        for idx, v in zip(top.indices.tolist(), top.values.tolist()):
            nm = NAMES[idx] if idx < len(NAMES) else f"ch{idx}"
            print(f"   {idx:3d} {nm:14s} {v:10.3f}")


if __name__ == "__main__":
    main()
