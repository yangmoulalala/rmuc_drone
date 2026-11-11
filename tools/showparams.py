import sys

sys.path.insert(0, "/home/yang/drone")
from sim.params import Params   # noqa: E402

p = Params()
t = p.task
print("ir_p      ", t.ir_p)
print("ir_d_min  ", t.ir_d_min)
print("ir_d_max  ", t.ir_d_max)
print("ir_bias   ", t.ir_bias)
print("ir_spread ", t.ir_spread)
print("ir_frac   ", t.ir_frac)
