#!/bin/bash
# Regression checks for the review fixes.  Each check tests BEHAVIOUR, not
# just that a symbol exists (the old version only checked obs dims == 41,
# which passed while the velocity noise was silently unused).
set -e
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}

echo "[1/4] preflight"
PYTHONIOENCODING=utf-8 $PY sim/preflight_check.py >/dev/null || echo "  (preflight warns: params not measured yet)"

echo "[2/4] env invariants"
$PY - <<'EOF'
import torch
from sim.env import GapEnv
from sim.params import Params

# (a) sigma_v really reaches the observation (dims 38-40)
p = Params(); p.task.dr = False
outs = []
for sv in (0.0, 0.5):
    p.task.sigma_v = sv
    torch.manual_seed(0); e = GapEnv(p, "cpu"); e.perc.noise = False
    o = e.reset(64); a = torch.zeros(64, 4)
    o, *_ = e.step(a); o, *_ = e.step(a)
    outs.append(o[:, 38:41])
d = (outs[0] - outs[1]).abs().mean().item()
assert d > 0.1, f"sigma_v has no effect on o_dot obs (diff {d})"
print(f"  sigma_v reaches obs: mean |diff| {d:.3f}  OK")

# (b) every cost term enters the loss: sum of terms == returned cost
p = Params()
torch.manual_seed(1); e = GapEnv(p, "cpu")
e.reset(256, d_min=0.3, d_max=0.6, informed_p=1.0)
from sim.expert import expert_action
for _ in range(40):
    alive = ~e.done
    _, c, done, _ = e.step(expert_action(e))
    ct = e.cost_terms
    one = ("cross", "term", "prog")
    ref = sum(v for k, v in ct.items() if k not in one) * p.body.dt_ctrl + sum(ct[k] for k in one)
    ref = torch.where(alive, ref, torch.zeros_like(ref))
    assert torch.allclose(c, ref, atol=1e-4), "cost != sum(cost_terms): a term is missing from the loss"
print("  loss == sum of all cost terms (incl. cross)  OK")

# (c) partial reset keeps other envs untouched, timeout is per env
e = GapEnv(p, "cpu"); o = e.reset(8, horizon=5)
for _ in range(3): o, *_ = e.step(torch.zeros(8, 4))
p_before = e.s.p.clone(); m = torch.zeros(8, dtype=torch.bool); m[0] = True
o = e.reset_where(m, o, horizon=5)
assert torch.equal(e.s.p[1:], p_before[1:]) and e.kstep[0] == 0 and e.kstep[1] == 3
print("  reset_where / per-env timeout  OK")
EOF

echo "[3/4] expert solves the nominal task (no DR)"
$PY - <<'EOF'
from sim.params import Params
from train.evaluation import evaluate, expert_fn
p = Params(); p.task.dr = False
m = evaluate(p, expert_fn, "cpu", n=128)
assert m["success"] > 0.95, m
print(f"  expert success {m['success']:.3f}  OK")
EOF

echo "[4/4] strategy and temporal-data regressions"
$PY -m tools.test_dagger_data
$PY -m tools.test_approach_teacher
$PY -m strategies.asymmetric_ppo.test
$PY -m strategies.visual_inertial.test
echo "ALL OK"
