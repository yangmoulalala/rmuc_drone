"""Select a structured IMU thrust residual on validation seed only."""
import argparse
import json
from pathlib import Path
import torch
from sim.params import load
from train.bptt import evaluate
from train.policy import Policy

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--n',type=int,default=512)
    args=ap.parse_args(); torch.set_num_threads(4)
    p=load('cfg/hardware-109g-imu-adapt.json')
    ck=torch.load('runs/hw109_logthrust_20261113_s25/best.pt',weights_only=False,map_location='cuda')
    pol=Policy(hidden=192).cuda(); pol.load_state_dict(ck['state_dict'])
    rows=[]
    for source,strength,reference in [('sensor',0.,1.)]+[
            ('sensor',s,k) for s in (.25,.5,.75,1.) for k in (.98,1.)]+[('oracle',1.,1.)]:
        def act(env,obs):
            obs=obs.clone(); obs[:,41]=0
            a=pol(obs)
            gain=env.sensor_gain if source=='sensor' else env.k_hat
            thrust=(a[:,0]+1)*.5*p.body.max_thrust
            thrust=thrust*(reference/gain).pow(strength)
            return torch.cat(((2*thrust/p.body.max_thrust-1).clamp(-1,1)[:,None],a[:,1:]),-1)
        with torch.no_grad(): m=evaluate(p,act,'cuda',n=args.n,seed=1234)
        row=dict(source=source,strength=strength,reference=reference,**m)
        rows.append(row); print(json.dumps(row),flush=True)
    out=Path('artifacts/policy-research-20261113'); out.mkdir(exist_ok=True)
    (out/'residual-validation.json').write_text(json.dumps(rows,indent=2)+'\n')

if __name__=='__main__':main()
