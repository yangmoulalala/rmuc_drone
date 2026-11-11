import sys
sys.path.insert(0, "/home/yang/drone")
import torch
from sim.env import GapEnv
from sim.params import Params
from train.policy import Policy

torch.manual_seed(0)
p = Params()
p.task.d_max = 3.0
e = GapEnv(p, "cpu")
e._d_max, e._d_min = 3.0, 1.5
obs = e.reset(4)
print("d0", e.d_prev.tolist())
print("p", e.s.p.tolist())
print("v", e.s.v.tolist())
pol = Policy()
for k in range(6):
    a = pol(obs)
    obs, c, done, _ = e.step(a)
    print(k, "d", [round(x, 3) for x in ((e.s.p - e.p_G) * e.R_G[:, :, 0]).sum(-1).tolist()],
          "|p|", [round(x, 2) for x in e.s.p.norm(dim=-1).tolist()],
          "cost", [round(x, 2) for x in c.tolist()],
          "done", done.tolist())
