"""Validation-only target acquisition / observable-heading teacher experiments."""
import argparse
import json
import math
from pathlib import Path

import torch

from sim.params import load
from train.bptt import evaluate
from train.approach_teacher import RayApproachTeacher
from train.temporal_policy import TemporalPolicy


def acquisition_action(obs, p, pitch_deg=25.):
    """Pitch the camera down using gravity/rates only, with nominal hover force."""
    pitch = torch.asin(obs[:, 0].clamp(-.99, .99))
    roll = torch.atan2(-obs[:, 1], -obs[:, 2])
    a = torch.zeros((len(obs), 4), device=obs.device, dtype=obs.dtype)
    force = p.body.mass*9.81/(-obs[:, 2]).clamp_min(.65)
    a[:, 0] = 2*force/p.body.max_thrust-1
    a[:, 1] = (-4*roll-.35*obs[:, 3]*10)/p.body.max_rate
    a[:, 2] = (4*(math.radians(pitch_deg)-pitch)-.35*obs[:, 4]*10)/p.body.max_rate
    a[:, 3] = -.35*obs[:, 5]*10/p.body.max_rate
    return a.clamp(-1, 1)


class AcquisitionPolicy:
    def __init__(self, pol, pitch_deg):
        self.pol, self.pitch_deg = pol, pitch_deg
        self.seen = None

    def act(self, env, obs):
        if env.k == 0:
            self.seen = torch.zeros(len(obs), dtype=torch.bool, device=obs.device)
        self.seen |= obs[:, 8] > .5
        a = self.pol.act(env, obs)
        return torch.where(self.seen[:, None], a, acquisition_action(obs, env.p, self.pitch_deg))


class RayTeacher:
    def __init__(self):
        self.teacher = None

    def act(self, env, obs):
        if env.k == 0:
            self.teacher = RayApproachTeacher(env)
        return self.teacher(env)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--n', type=int, default=512)
    ap.add_argument('--out', type=Path, default=Path('artifacts/policy-improvement-20261115/acquisition-validation.json'))
    args = ap.parse_args()
    torch.set_num_threads(4)
    p = load('cfg/hardware-current.json')
    ck = torch.load('runs/hw110_14deg_lamp56_20261115_s55/best.pt', weights_only=False, map_location='cuda')
    pol = TemporalPolicy(hidden=ck['hidden'], history_indices=ck['history_indices'],
                         history_delays=ck['history_delays']).cuda()
    pol.load_state_dict(ck['state_dict']); pol.eval()
    rows = []
    for name, act in [('native', pol.act),
                      *((f'acquisition-{d}', AcquisitionPolicy(pol, d).act) for d in (14., 25., 35.)),
                      ('ray-teacher', RayTeacher().act)]:
        with torch.no_grad():
            m = evaluate(p, act, 'cuda', n=args.n, seed=1234)
        row = dict(name=name, **m); rows.append(row)
        print(json.dumps(row), flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(dict(seed=1234, n=args.n, results=rows), indent=2)+'\n')


if __name__ == '__main__':
    main()
