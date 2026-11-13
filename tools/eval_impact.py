"""Score board-centre accuracy, independently of gap/footprint clearance.

Reports the BODY CENTRE trajectory's intersection with an ideal plane. This
is not a rigid-body first-contact simulator or a measured impact location.
"""
import argparse
import json
from pathlib import Path
import statistics
import time
import torch
from sim.env import GapEnv
from sim.params import load
from tools.research_finalize import policy, action, wilson, sha


@torch.no_grad()
def score(p, fn, seed, n, board_width=.135, board_height=.125, band=None):
    torch.manual_seed(seed)
    env=GapEnv(p,'cuda')
    kwargs={} if band is None else dict(d_min=band[0],d_max=band[1])
    obs=env.reset(n,gen=torch.Generator(device='cuda').manual_seed(seed),informed_p=0.,
                  horizon=p.task.horizon,**kwargs)
    errors=torch.full((n,2),float('inf'),device='cuda')
    crossing_speed=torch.zeros(n,device='cuda')
    crossed=torch.zeros(n,dtype=torch.bool,device='cuda')
    for _ in range(p.task.horizon):
        before=env.s.p.clone(); d0=env.d_prev.clone()
        obs,_,_,_=env.step(fn(env,obs))
        d1=env.d_prev
        new=(d0>0)&(d1<=0)&~crossed
        alpha=(d0/(d0-d1).clamp_min(1e-6)).clamp(0,1)
        point=before+alpha[:,None]*(env.s.p-before)
        rel=point-env.p_G
        u=(rel*env.R_G[:,:,1]).sum(-1);v=(rel*env.R_G[:,:,2]).sum(-1)
        errors[new]=torch.stack((u,v),-1)[new]
        crossing_speed[new]=-(env.s.v*env.R_G[:,:,0]).sum(-1)[new]
        crossed|=new
        if crossed.all():break
    radial=errors.norm(dim=-1);hit=(errors[:,0].abs()<=board_width/2)&(errors[:,1].abs()<=board_height/2)
    finite=radial[crossed]
    thresholds={f'{mm}mm':(radial<=mm/1000).float().mean().item() for mm in (5,10,15,20,25,30,40,50)}
    result=dict(seed=seed,n=n,crossed=int(crossed.sum()),center_inside_board=hit.float().mean().item(),
        center_inside_count=int(hit.sum()),center_inside_wilson95=wilson(hit.float().mean().item(),n),
        tolerance_success=thresholds,
        tolerance_counts={k:round(v*n) for k,v in thresholds.items()},
        radial_mm_quantiles={str(q):(finite.quantile(q)*1000).item() for q in (.5,.9,.95,.99)},
        radial_rms_mm=(finite.square().mean().sqrt()*1000).item(),
        signed_bias_mm=(errors[crossed].mean(0)*1000).tolist(),
        axis_rmse_mm=(errors[crossed].square().mean(0).sqrt()*1000).tolist(),
        mean_crossing_speed=crossing_speed[crossed].mean().item())
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cfg',default='cfg/hardware-109g-log-thrust.json')
    ap.add_argument('--checkpoints',nargs='+',default=['runs/hw109_logthrust_20261113_s25/best.pt',
                                                   'runs/hw109_temporal_20261113_s44/best.pt'])
    ap.add_argument('--seeds',nargs='+',type=int,default=[98765,98766,98767])
    ap.add_argument('--n',type=int,default=2048)
    ap.add_argument('--bands',action='store_true')
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args();torch.set_num_threads(4)
    p=load(args.cfg);args.out.mkdir(parents=True,exist_ok=True)
    report=dict(protocol=dict(cfg=args.cfg,cfg_sha256=sha(args.cfg),n=args.n,seeds=args.seeds,
        horizon=p.task.horizon,informed_p=0.,board_width=.135,board_height=.125,
        reference='body-centre trajectory / ideal board plane; NOT physical first contact',
        interpretation='post-hoc scoring of the configured observation/plant model'),results=[],bands=[])
    for path in args.checkpoints:
        pol,ck=policy(path);fn=action(pol)
        for seed in args.seeds:
            row=dict(path=path,checkpoint_sha256=sha(path),**score(p,fn,seed,args.n))
            report['results'].append(row);print(json.dumps(row),flush=True)
            (args.out/'results.json').write_text(json.dumps(report,indent=2)+'\n')
        if args.bands:
            for band in ((1.5,3.),(3.,6.),(6.,11.),(11.,15.)):
                row=dict(path=path,band=band,**score(p,fn,args.seeds[0]+7,args.n//2,band=band))
                report['bands'].append(row)
                (args.out/'results.json').write_text(json.dumps(report,indent=2)+'\n')
    (args.out/'results.json').write_text(json.dumps(report,indent=2)+'\n')

if __name__=='__main__':main()
