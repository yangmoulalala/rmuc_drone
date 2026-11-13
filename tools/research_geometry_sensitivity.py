"""Uncertainty study only: inferred disc shape is NOT measured hardware."""
import copy
import json
from pathlib import Path
import torch
from sim.params import load
from train.bptt import evaluate
from train.policy import Policy

def main():
    torch.set_num_threads(4)
    p=load('cfg/hardware-109g-log-thrust.json')
    ck=torch.load('runs/hw109_logthrust_20261113_s25/best.pt',map_location='cuda',weights_only=False)
    pol=Policy(hidden=192).cuda(); pol.load_state_dict(ck['state_dict'])
    out=Path('artifacts/policy-research-20261113/geometry-sensitivity');out.mkdir(exist_ok=True)
    rows=[]
    for name in ('conservative-square','inferred-four-discs'):
        q=copy.deepcopy(p)
        if name=='inferred-four-discs':
            q.body.collision_box_side=None
            # Only if wheelbase means diagonal motor spacing and 110 mm was
            # the body-axis swept side. This interpretation needs measurement.
            q.body.prop_dia=.110-q.body.wheelbase/(2**.5)
        q.to_json(out/(name+'.json'))
        with torch.no_grad(): m=evaluate(q,lambda env,obs:pol(obs),'cuda',n=2048,seed=1234)
        row=dict(shape=name,prop_dia=q.body.prop_dia,**m)
        rows.append(row);print(json.dumps(row),flush=True)
    (out/'results.json').write_text(json.dumps(rows,indent=2)+'\n')

if __name__=='__main__':main()
