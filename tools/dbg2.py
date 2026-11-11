import sys
sys.path.insert(0, "/home/yang/drone")
import math
import torch
from sim.env import GapEnv
from sim.params import Params
from sim.quad import quat_to_R

p = Params()
e = GapEnv(p, "cpu")
n = 8
# replicate reset up to the feature computation
e.n = n
src = open("/home/yang/drone/sim/env.py").read()
# monkeypatch _obs to print shapes
import types
R = quat_to_R(torch.tensor([[1.0, 0, 0, 0]]).repeat(n, 1))
g_w = torch.tensor([0.0, 0.0, -1.0]).expand(n, 3)
print("g_b", torch.einsum("nji,nj->ni", R, g_w).shape)
o = e.reset(8)
