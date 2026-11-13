"""Validation-only terminal failure decomposition, in metres."""
import json
from pathlib import Path
import torch
from sim.env import GapEnv
from sim.params import load
from sim.quad import quat_to_R
from train.policy import Policy

@torch.no_grad()
def main():
    torch.set_num_threads(4); torch.manual_seed(1234)
    p=load('cfg/hardware-109g-log-thrust.json')
    ck=torch.load('runs/hw109_logthrust_20261113_s25/best.pt',weights_only=False,map_location='cuda')
    pol=Policy(hidden=192).cuda();pol.load_state_dict(ck['state_dict'])
    env=GapEnv(p,'cuda'); obs=env.reset(2048,gen=torch.Generator(device='cuda').manual_seed(1234))
    entries=[]
    for _ in range(p.task.horizon):
        previous=env.s.p.clone(); distance=env.d_prev.clone()
        obs,_,done,info=env.step(pol(obs))
        mask=info['hit']|info['success']
        if mask.any():
            d=env.d_prev; alpha=(distance/(distance-d).clamp_min(1e-6)).clamp(0,1)
            cross=previous+alpha[:,None]*(env.s.p-previous)
            R=quat_to_R(env.s.q); rel=cross-env.p_G
            errors=[]; margins=[]; exts=[]
            for axis,size in ((1,p.gate.width),(2,p.gate.height)):
                direction=env.R_G[:,:,axis]
                components=(R.transpose(-1,-2)@direction.unsqueeze(-1)).squeeze(-1)
                ext=.055*components[:,:2].abs().sum(-1)+.01*components[:,2].abs()
                error=(rel*direction).sum(-1)
                margins.append(size/2-error.abs()-ext); errors.append(error); exts.append(ext)
            entries.append(torch.stack([errors[0],errors[1],margins[0],margins[1],exts[0],exts[1]],-1)[mask].cpu())
        if env.done.all():break
    x=torch.cat(entries); result=dict(n=len(x),success=((x[:,2:] [:,:2]>=0).all(-1)).float().mean().item(),
        horizontal_fail=(x[:,2]<0).sum().item(), vertical_fail=(x[:,3]<0).sum().item(),
        yaw_shape_impossible=(x[:,4]>.07).sum().item(),
        horizontal_error_mm_quantiles=(x[:,0].quantile(torch.tensor([.05,.25,.5,.75,.95]))*1000).tolist(),
        vertical_error_mm_quantiles=(x[:,1].quantile(torch.tensor([.05,.25,.5,.75,.95]))*1000).tolist())
    out=Path('artifacts/policy-research-20261113/failures.json')
    out.write_text(json.dumps(result,indent=2)+'\n'); print(json.dumps(result),flush=True)

if __name__=='__main__': main()
