"""Is the 35-dim observation INFORMATION-SUFFICIENT for the teacher's action?

The teacher's lateral channel is  a_u = (v_u_des - v_u)/tau  with
v_u_des = -x_u/tgo.  So it depends on lateral position AND lateral velocity.
The policy never sees either directly -- it sees uv, log_r, uv_prev, dlogr.

If a LINEAR model on the existing 35 obs already predicts the teacher's wx
well, the information is there and the problem is optimisation/capacity.
If it does not, but a linear model on a few derived features (bearing rate,
metric lateral offset) does, then the observation needs those features.
"""
import sys

sys.path.insert(0, "/home/yang/drone")

import torch

from sim.params import Params
from tools.costcheck import baseline
from train.dagger import baseline_dataset
from train.policy import Policy


def report(name, P, Y, sel=None):
    sl = slice(None) if sel is None else sel
    out = [f"{name:28s}"]
    for j, ch in enumerate(["T", "wx", "wy", "wz"]):
        out.append(f"{ch} {(P[:, j] - Y[:, j]).abs().mean():.4f}")
    print("  " + "  ".join(out))


def lstsq_fit(X, Y, iters=1, ridge=1e-4):
    """closed-form ridge regression, with a bias column"""
    Xb = torch.cat([X, torch.ones(X.shape[0], 1)], 1)
    A = Xb.T @ Xb + ridge * torch.eye(Xb.shape[1])
    B = Xb.T @ Y
    Wt = torch.linalg.solve(A, B)
    P = Xb @ Wt
    return P, Wt


def main():
    dev = "cpu"
    p = Params()
    X, Y = baseline_dataset(p, dev, 512, 300, seed=0)
    print("dataset", tuple(X.shape))

    n = X.shape[0]
    tr = torch.zeros(n, dtype=torch.bool)
    tr[: int(0.7 * n)] = True

    report("constant (mean)", Y.mean(0).expand_as(Y), Y)

    P, _ = lstsq_fit(X[tr], Y[tr])
    report("linear on 35 obs (train)", P, Y[tr])
    Xte = torch.cat([X[~tr], torch.ones((~tr).sum(), 1)], 1)
    # refit-free test prediction
    Xa = torch.cat([X[tr], torch.ones(tr.sum(), 1)], 1)
    A = Xa.T @ Xa + 1e-4 * torch.eye(Xa.shape[1])
    Wt = torch.linalg.solve(A, Xa.T @ Y[tr])
    report("linear on 35 obs (TEST)", Xte @ Wt, Y[~tr])

    # the derived features are now part of the observation itself, so the
    # only additional test is whether a linear map on all 41 dims is enough.
    X2 = X
    Xa = torch.cat([X2[tr], torch.ones(tr.sum(), 1)], 1)
    A = Xa.T @ Xa + 1e-4 * torch.eye(Xa.shape[1])
    Wt2 = torch.linalg.solve(A, Xa.T @ Y[tr])
    Xte = torch.cat([X2[~tr], torch.ones((~tr).sum(), 1)], 1)
    report("linear on 41 obs (TEST)", Xte @ Wt2, Y[~tr])

    # ---- the DAgger net -----------------------------------------------
    try:
        ck = torch.load("runs/dagger/last.pt", map_location=dev, weights_only=False)
        pol = Policy(hidden=ck.get("hidden", 96)).to(dev)
        pol.load_state_dict(ck["state_dict"])
        pol.eval()
        with torch.no_grad():
            report("MLP dagger (TEST)", pol(X[~tr]), Y[~tr])
    except RuntimeError as ex:
        print("  (skipped MLP: checkpoint predates the new observation)")


if __name__ == "__main__":
    main()
