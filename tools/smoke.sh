#!/bin/bash
set -e
cd /home/yang/drone
V=/home/yang/drone/.venv/bin/python

echo "== params =="
$V -m sim.params

echo "== smoke: 1 iteration, 64 envs, short horizon =="
$V - <<'PY'
import time, torch, sys
sys.path.insert(0, "/home/yang/drone")
from sim.env import GapEnv
from sim.params import Params
from train.policy import Policy

torch.manual_seed(0)
dev = "cuda" if torch.cuda.is_available() else "cpu"
p = Params()
p.task.d_max = 3.0
env = GapEnv(p, dev)
env._d_max, env._d_min = 3.0, 1.5
obs = env.reset(64)
print("obs", obs.shape, "finite", torch.isfinite(obs).all().item())
pol = Policy().to(dev)
t0 = time.time()
tot = torch.zeros(64, device=dev)
for k in range(150):
    a = pol(obs)
    obs, c, done, _ = env.step(a)
    tot += c
loss = tot.mean()
loss.backward()
print("loss", loss.item(), "time", round(time.time()-t0, 2), "s")
s = env.stat
print({k: v.mean().item() for k, v in s.items()})
PY
