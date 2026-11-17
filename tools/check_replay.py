"""Check saved replay against a fresh canonical evaluation and collision model.

    python -m tools.check_replay --data work/replay.json

Verifies exact outcome counts (including exclusive timeout), success-margin
summary, projected box support, masked policy features and gate coordinates.
Does not treat a small replay batch as the formal held-out success rate.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import torch

from sim.params import load
from sim.expert import expert_action
from train.evaluation import evaluate
from train.temporal_policy import TemporalPolicy
from tools.replay import load_policy, visual_inertial_manifest


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--data', default='work/replay.json')
    args = ap.parse_args()
    data = json.loads(Path(args.data).read_text())
    meta = data['meta']
    assert meta['full_horizon'], 'truncated data cannot establish full-horizon agreement'
    assert [e['id'] for e in data['episodes']] == list(range(meta['n']))
    sha = lambda path: hashlib.sha256(Path(path).read_bytes()).hexdigest()
    assert sha(meta['cfg']) == meta['cfg_sha256']
    if meta['controller'] != 'expert':
        assert sha(meta['ckpt']) == meta['checkpoint_sha256']
    for source, digest in meta['source_sha256'].items():
        assert sha(source) == digest, source
    p = load(meta['cfg'])
    torch.set_num_threads(4)
    torch.backends.cuda.matmul.allow_tf32 = meta.get('allow_tf32', True)
    dev = meta['device']
    p.task.d_min, p.task.d_max = meta['dmin'], meta['dmax']
    vi = meta['controller'] == 'visual-inertial'
    if vi:
        from strategies.visual_inertial.evaluate import run
        manifest = visual_inertial_manifest()
        assert manifest == meta['visual_inertial']
        assert meta['ckpt'] == manifest['checkpoint'] and meta['cfg'] == manifest['cfg']
        saved = json.loads(Path(manifest['evaluation']).read_text())
        total = saved['held_out']['total']
        assert data['summary']['sha256'] == manifest['evaluation_sha256']
        assert data['summary']['aggregate']['success_count'] == total['success']
        assert data['summary']['aggregate']['episodes'] == total['n']
        assert dev == 'cuda', 'independent visual-inertial reference currently requires CUDA'
        ck = torch.load(meta['ckpt'], map_location=dev, weights_only=False)
        result = run(p, ck, meta['n'], meta['seed'], **manifest['controller'])
        terminals = {r['episode']: r for r in result['terminal']}
        assert len(terminals) == meta['n']
        for e in data['episodes']:
            r = terminals[e['id']]
            expected = 'success' if r['success'] else 'collision' if r['collision'] else 'timeout'
            assert e['outcome'] == expected, (e['id'], e['outcome'], expected)
            last = e['frames'][-1]
            expected_t = (r['step'] + (1 if e['cross'] else 0))*p.body.dt_ctrl
            assert abs(last['t']-expected_t) < .0001, e['id']
            if e['cross']:
                for key in ('eu', 'ev', 'mg'):
                    reference_key = {'eu': 'eu_mm', 'ev': 'ev_mm', 'mg': 'margin_mm'}[key]
                    assert abs(e['cross'][key]-r[reference_key]) < .02, (e['id'], key)
        success_margins = [r['margin_mm'] for r in terminals.values() if r['success']]
        reference = {k: result[k] for k in ('success', 'collision', 'timeout')}
        reference.update(margin_mm=sum(success_margins)/max(1, len(success_margins)),
                         method='strategies.visual_inertial.evaluate.run', per_episode_verified=True)
    else:
        if meta['controller'] == 'expert':
            fn = lambda env, obs: expert_action(env)
        else:
            pol, _ = load_policy(meta['ckpt'], dev)
            fn = pol.act if isinstance(pol, TemporalPolicy) else lambda env, obs: pol(obs)
        reference = evaluate(p, fn, dev, n=meta['n'], seed=meta['seed'], horizon=p.task.horizon)
    counts = {name: sum(e['outcome'] == name for e in data['episodes'])
              for name in ('success', 'collision', 'timeout', 'truncated')}
    assert counts['truncated'] == 0
    assert counts['success'] == round(reference['success']*meta['n'])
    assert counts['collision'] == round(reference['collision']*meta['n'])
    assert counts['timeout'] == meta['n']-counts['success']-counts['collision']
    mean_margin = sum(e['cross']['mg'] for e in data['episodes'] if e['outcome'] == 'success')/max(1, counts['success'])
    assert abs(mean_margin-reference['margin_mm']) < .02
    frames = 0
    for episode in data['episodes']:
        fs = episode['frames']
        assert len(fs) == episode['n'] and fs
        assert all(a['t'] < b['t'] for a, b in zip(fs, fs[1:]))
        assert all(abs((b['t']-a['t'])-p.body.dt_ctrl) < 2e-6 for a, b in zip(fs, fs[1:]))
        previous_nav = None
        for k, f in enumerate(fs):
            frames += 1
            assert max(abs(a-b) for a, b in zip(f['pw'], (f['x'], f['y'], f['z']))) < .00011
            if not p.cam.quad_features:
                assert not f['quad'] and f['nb'] == [0., 0., 0.]
            if p.cam.observation_contract == 'lamp':
                assert f['aspect'] == 1.
            if not p.task.thrust_feature:
                assert f['khat'] == 1.
            if vi and not f.get('terminal_geometry_only'):
                controller, sensor = f['controller'], f['sensors']
                assert controller['stage'] in ('fallback', 'rendezvous', 'crossing')
                assert 0 <= controller['hypothesis'] < 27 and controller['seen'] >= 0
                assert all(math.isfinite(controller[key]) for key in ('range', 'speed', 'gain'))
                assert len(sensor['lamp_px']) == 4 and all(len(q) == 2 for q in sensor['lamp_px'])
                for key in ('specific_force', 'nav_velocity_body'):
                    assert len(sensor[key]) == 3 and all(map(math.isfinite, sensor[key]))
                assert all(math.isfinite(v) for q in sensor['lamp_px'] for v in q)
                assert math.isfinite(sensor['voltage'])
                assert sensor['nav_sigma'] == manifest['controller']['nav_sigma']
                assert sensor['nav_new'] == (k % manifest['sensor_assumptions']['nav_update_steps'] == 0)
                if not sensor['nav_new']:
                    assert sensor['nav_velocity_body'] == previous_nav
                previous_nav = sensor['nav_velocity_body']
            if p.body.collision_box_side is not None:
                # Polygon bounds must give the same aperture margin as the
                # environment's independent support-function collision check.
                projected = min(p.gate.width*500-max(abs(f['eu']+q[0]) for q in f['sil']),
                                p.gate.height*500-max(abs(f['ev']+q[1]) for q in f['sil']))
                assert abs(projected-f['mg']) < .02, (projected, f['mg'])
        if episode['cross']:
            cross = episode['cross']
            assert (cross['mg'] >= 0) == (episode['outcome'] == 'success')
            assert fs[-1]['terminal_geometry_only'] and fs[-1]['x'] == 0
            assert fs[-1]['sil'] == cross['sil']
            assert abs(fs[-1]['t']-cross['t']) <= .00051
    result = dict(passed=True, episodes=meta['n'], frames=frames, counts=counts,
                  canonical=reference, mean_replay_success_margin_mm=mean_margin,
                  config=meta['cfg'], checkpoint=meta['ckpt'], seed=meta['seed'],
                  controller=meta['controller'], fresh_start=True, horizon=p.task.horizon)
    dest = Path(args.data).with_suffix('.validation.json')
    dest.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    print('PASS: canonical counts/margins, exact box projection, causal masked features, terminal pose and timing')


if __name__ == '__main__':
    main()
