"""Check saved replay against a fresh canonical evaluation and collision model.

    python -m tools.check_replay --data runs/replay.json

Verifies exact outcome counts (including exclusive timeout), success-margin
summary, projected box support, masked policy features and gate coordinates.
Does not treat a small replay batch as the formal held-out success rate.
"""
import argparse
import hashlib
import json
from pathlib import Path

import torch

from sim.params import load
from train.bptt import evaluate
from train.temporal_policy import TemporalPolicy
from tools.replay import load_policy


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--data', default='runs/replay.json')
    args = ap.parse_args()
    data = json.loads(Path(args.data).read_text())
    meta = data['meta']
    assert meta['full_horizon'], 'truncated data cannot establish full-horizon agreement'
    assert [e['id'] for e in data['episodes']] == list(range(meta['n']))
    sha = lambda path: hashlib.sha256(Path(path).read_bytes()).hexdigest()
    assert sha(meta['cfg']) == meta['cfg_sha256']
    assert sha(meta['ckpt']) == meta['checkpoint_sha256']
    for source, digest in meta['source_sha256'].items():
        assert sha(source) == digest, source
    p = load(meta['cfg'])
    torch.set_num_threads(4)
    torch.backends.cuda.matmul.allow_tf32 = True
    dev = meta['device']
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
        for f in fs:
            frames += 1
            assert max(abs(a-b) for a, b in zip(f['pw'], (f['x'], f['y'], f['z']))) < .00011
            if not p.cam.quad_features:
                assert not f['quad'] and f['nb'] == [0., 0., 0.]
            if p.cam.observation_contract == 'lamp':
                assert f['aspect'] == 1.
            if not p.task.thrust_feature:
                assert f['khat'] == 1.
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
                  fresh_start=True, horizon=p.task.horizon)
    dest = Path(args.data).with_suffix('.validation.json')
    dest.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    print('PASS: canonical counts/margins, exact box projection, causal masked features, terminal pose and timing')


if __name__ == '__main__':
    main()
