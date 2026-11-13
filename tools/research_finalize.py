"""Freeze validation-selected candidates, then run reproducible held-out tests.

This command never trains, tunes on test seeds, deploys or contacts hardware.
"""
import copy
import dataclasses
import hashlib
import json
from pathlib import Path
import statistics
import time
import torch
from sim.env import GapEnv
from sim.params import load
from train.bptt import evaluate
from train.policy import Policy
from train.temporal_policy import TemporalPolicy

OUT=Path('artifacts/policy-research-20261113')
BASE='runs/hw109_logthrust_20261113_s25/best.pt'
SEEDS=(98765,98766,98767)


def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def policy(path):
    ck=torch.load(path,weights_only=False,map_location='cuda')
    if ck.get('architecture')=='temporal':
        pol=TemporalPolicy(hidden=ck['hidden'],history_indices=ck['history_indices'],
                           history_delays=ck['history_delays']).cuda()
    else: pol=Policy(hidden=ck['hidden']).cuda()
    pol.load_state_dict(ck['state_dict']);pol.eval()
    return pol,ck


def action(pol):
    return pol.act if isinstance(pol,TemporalPolicy) else lambda env,obs:pol(obs)


def wilson(rate,n):
    z=1.959963984540054; den=1+z*z/n
    center=(rate+z*z/(2*n))/den
    half=z*((rate*(1-rate)/n+z*z/(4*n*n))**.5)/den
    return [center-half,center+half]


@torch.no_grad()
def trial(p,fn,seed,n=2048):
    env=GapEnv(p,'cuda');torch.manual_seed(seed)
    obs=env.reset(n,gen=torch.Generator(device='cuda').manual_seed(seed),informed_p=0.,horizon=p.task.horizon)
    for _ in range(p.task.horizon):
        obs,_,_,_=env.step(fn(env,obs))
        if env.done.all():break
    values=env.stat['success'].cpu().tolist(); rate=sum(values)/n
    return dict(success=rate,success_count=int(sum(values)),collision=env.stat['collision'].mean().item(),
                timeout_only=1-rate-env.stat['collision'].mean().item(),
                wilson_95=wilson(rate,n),mean_success_margin_mm=(env.stat['margin'].sum()/env.stat['success'].sum().clamp_min(1)*1000).item(),
                mean_cross_speed=(env.stat['v_gate'].sum()/(env.stat['collision']+env.stat['success']).sum().clamp_min(1)).item(),
                thrust_local_fraction=(env.stat['thrust_local'].sum()/env.stat['thrust_commands'].sum().clamp_min(1)).item(),
                episode_success=values)


def main():
    torch.set_num_threads(4)
    candidates=[f'runs/hw109_temporal_20261113_s{s}/best.pt' for s in (43,44)]
    selection=[]
    for path in candidates:
        last=torch.load(Path(path).parent/'last.pt',weights_only=False,map_location='cpu')
        ds=torch.load(Path(path).parent/'dataset.pt',weights_only=False,map_location='cpu',mmap=True)
        if last['round'] != 12 or ds['round'] != 12:
            raise ValueError('finish and save round12 before freezing candidates')
        ck=torch.load(path,weights_only=False,map_location='cpu')
        selection.append(dict(path=path,sha256=sha(path),round=ck['round'],training_seed=ck['seed'],
                              validation_success=ck['eval_sel']['success']))
    selected=max(selection,key=lambda r:r['validation_success'])['path']
    freeze=dict(selection_seed=1234,selection_n=512,candidates=selection,selected=selected,
        baseline=dict(path=BASE,sha256=sha(BASE)),test_seeds=SEEDS,n=2048,horizon=360,informed_p=0.,
        cfg='cfg/hardware-109g-log-thrust.json',cfg_sha256=sha('cfg/hardware-109g-log-thrust.json'),
        runtime=dict(torch=torch.__version__,device=torch.cuda.get_device_name(),
                     tf32=torch.backends.cuda.matmul.allow_tf32,dtype='float32'),
        source_sha256={str(p):sha(p) for p in [
        Path('sim/env.py'),Path('sim/camera.py'),Path('sim/params.py'),Path('sim/quad.py'),
        Path('train/temporal_policy.py'),Path('train/temporal_dagger.py'),Path(__file__)]})
    frozen=OUT/'frozen-selection.json'
    if frozen.exists():
        if json.loads(frozen.read_text()) != json.loads(json.dumps(freeze)):
            raise ValueError('a different candidate was already frozen; use a separate study')
    else: frozen.write_text(json.dumps(freeze,indent=2)+'\n')
    report=dict(freeze=freeze,results=[],paired=[],sensitivity=[],bands=[])
    p=load(freeze['cfg']); report['effective_cfg']=dataclasses.asdict(p)
    baseline_flags={}
    def save(): (OUT/'held-out-results.json').write_text(json.dumps(report,indent=2)+'\n')
    for path in [BASE]+candidates:
        pol,_=policy(path); fn=action(pol)
        for seed in SEEDS:
            t=time.monotonic(); row=trial(p,fn,seed)
            flags=row.pop('episode_success')
            if path==BASE: baseline_flags[seed]=flags
            else:
                diff=[x-y for x,y in zip(flags,baseline_flags[seed])]
                delta=statistics.mean(diff); se=statistics.stdev(diff)/(len(diff)**.5)
                report['paired'].append(dict(path=path,seed=seed,delta=delta,
                    normal_95=[delta-1.96*se,delta+1.96*se],
                    gains=sum(x>0 for x in diff),losses=sum(x<0 for x in diff)))
            report['results'].append(dict(path=path,seed=seed,seconds=time.monotonic()-t,**row))
            save();print(json.dumps(report['results'][-1]),flush=True)
    # These are uncertainty studies, excluded from selection and the main rate.
    for path in (BASE,selected):
        pol,_=policy(path);fn=action(pol)
        for name in ('raw320','inferred-four-discs'):
            q=load('cfg/hardware-109g-raw320-sensitivity.json') if name=='raw320' else copy.deepcopy(p)
            if name=='inferred-four-discs':
                q.body.collision_box_side=None
                q.body.prop_dia=.110-q.body.wheelbase/(2**.5)
            row=trial(q,fn,98765);row.pop('episode_success')
            report['sensitivity'].append(dict(path=path,scenario=name,**row));save()
            print(json.dumps(report['sensitivity'][-1]),flush=True)
        m=evaluate(p,fn,'cuda',n=2048,seed=98765,bands=True)
        report['bands'].append(dict(path=path,**m));save()
    report['aggregates']=[]
    for path in [BASE]+candidates:
        rates=[r['success'] for r in report['results'] if r['path']==path]
        report['aggregates'].append(dict(path=path,mean=statistics.mean(rates),test_seed_sample_std=statistics.stdev(rates)))
    save();print(json.dumps(report['aggregates']),flush=True)

if __name__=='__main__':main()
