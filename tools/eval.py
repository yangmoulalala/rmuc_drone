"""Closed-loop evaluation of a saved policy checkpoint over distance bands."""
import argparse
import os
import sys

sys.path.insert(0, "/home/yang/drone")

import torch

from sim.env import GapEnv
from sim.params import Params
from tools.diag import diag
from train.policy import Policy


def load_policy(path, device="cpu"):
    ck = torch.load(path, map_location=device, weights_only=False)
    pol = Policy(hidden=ck.get("hidden", 96)).to(device)
    pol.load_state_dict(ck["state_dict"])
    pol.eval()
    return pol


def make_policy_fn(pol):
    def fn(env, obs, k):
        with torch.no_grad():
            return pol(obs)
    return fn


BANDS = ((1.5, 3.0, 150), (3.0, 6.0, 220), (6.0, 11.0, 300), (11.0, 15.0, 400))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", type=str, required=True)
    ap.add_argument("--n", type=int, default=256)
    ap.add_argument("--bands", action="store_true")
    args = ap.parse_args()

    # tools.diag runs the env on cpu; keep the policy on the same device
    device = "cpu"
    pol = load_policy(args.ckpt, device)
    fn = make_policy_fn(pol)
    bands = BANDS if args.bands else BANDS[-1:]
    for dmin, dmax, horizon in bands:
        diag(n=args.n, dmax=dmax, dmin=dmin, horizon=horizon, pol=fn,
             tag=f"{os.path.basename(args.ckpt)}")


if __name__ == "__main__":
    main()
