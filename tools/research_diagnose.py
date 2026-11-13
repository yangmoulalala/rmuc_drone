"""Validation-only ablations for the hardware student; no held-out selection."""
import copy
import json
from pathlib import Path
import torch
from sim.params import load
from sim.expert import expert_action
from train.bptt import evaluate
from train.policy import Policy

def main():
    torch.set_num_threads(4)
    device = 'cuda'
    p = load('cfg/hardware-109g-log-thrust.json')
    ck = torch.load('runs/hw109_logthrust_20261113_s25/best.pt', weights_only=False)
    pol = Policy(hidden=192).to(device)
    pol.load_state_dict(ck['state_dict'])
    rows = []
    for name in ('student', 'no-noise', 'no-dr', 'expert', 'expert-no-k', 'expert-los'):
        q = copy.deepcopy(p)
        if name == 'no-noise':
            q.cam.px_noise = q.cam.corner_px_noise = q.cam.dropout_prob = q.task.sigma_v = 0
        if name == 'no-dr':
            q.task.dr = False
        def act(env, obs):
            if not name.startswith('expert'):
                if name == 'no-noise': env.perc.noise = False
                return pol(obs)
            if name == 'expert-no-k': env.k_hat.fill_(1)
            if name == 'expert-los':
                # Oracle position/velocity, but no true gate normal.
                from sim.quad import quat_to_R
                rel = env.s.p-env.p_G
                normal = rel.clone(); normal[:, 2] = 0
                normal = normal/normal.norm(dim=-1, keepdim=True).clamp_min(1e-6)
                up = torch.zeros_like(normal); up[:, 2] = 1
                lateral = torch.linalg.cross(up, normal, dim=-1)
                old = env.R_G
                env.R_G = torch.stack((normal, lateral, up), dim=-1)
                a = expert_action(env)
                env.R_G = old
                return a
            return expert_action(env)
        with torch.no_grad():
            r = dict(name=name, **evaluate(q, act, device, n=512, seed=1234))
        rows.append(r); print(json.dumps(r), flush=True)
    out = Path('artifacts/policy-research-20261113'); out.mkdir(exist_ok=True)
    (out/'diagnosis.json').write_text(json.dumps(rows, indent=2)+'\n')

if __name__ == '__main__': main()
