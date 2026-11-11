import sys
sys.path.insert(0, "/home/yang/drone")
import torch
from sim.env import GapEnv
from sim.params import Params

p = Params()
e = GapEnv(p, "cpu")
o = e.reset(8)
print("obs", tuple(o.shape))
for k, v in e.feat.items():
    print(k, tuple(v.shape))
print("a_hist", tuple(e.a_hist.shape), "n", e.n)
print("w", tuple(e.s.w.shape), "g", tuple(e.s.p.shape))
