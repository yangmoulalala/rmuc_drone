import sys

sys.path.insert(0, "/home/yang/drone")

import torch

from sim.params import Params
from tools.costcheck import baseline
from train.bc import collect
from train.policy import Policy

dev = "cpu"
p = Params()
X, Y = collect(p, dev, 1.5, 3.0, 512, 200, seed=0)
print("X", tuple(X.shape), "Y", tuple(Y.shape))
print(f"{'obs':>4} {'mean':>9} {'std':>8} {'min':>9} {'max':>9}")
for i in range(35):
    print(f"{i:4d} {X[:,i].mean():9.4f} {X[:,i].std():8.4f} {X[:,i].min():9.4f} {X[:,i].max():9.4f}")

pol = Policy().to(dev)
ck = torch.load("runs/bc/last.pt", map_location=dev, weights_only=False)
pol.load_state_dict(ck["state_dict"])
pol.eval()
with torch.no_grad():
    P = pol(X)
print("\nper-channel action error  (T, wx, wy, wz)")
for j, name in enumerate(["T", "wx", "wy", "wz"]):
    d = (P[:, j] - Y[:, j]).abs()
    print(f"  {name:3s} mae {d.mean():.4f}  p90 {d.quantile(0.9):.4f}  "
          f"target_range [{Y[:,j].min():.2f},{Y[:,j].max():.2f}]  "
          f"pred_range [{P[:,j].min():.2f},{P[:,j].max():.2f}]")
