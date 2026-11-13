"""Regression checks that the audit detects idealized or mismatched setups."""
import copy

import torch

from sim.params import load
from sim.env import GapEnv
from sim.quad import step
from tools.audit_gap_domains import audit


def codes(result):
    return {f['code'] for f in result['findings'] if f['level'] == 'error'}


def main():
    p = load('cfg/hardware-109g-raw640-70fps.json')
    torch.manual_seed(91)
    before = torch.random.get_rng_state().clone()
    result = audit(p, n=512, measured_gate_mm=(140., 140.))
    assert not codes(result), result['findings']
    assert not result['ready_for_hardware_claim']
    assert torch.equal(before, torch.random.get_rng_state())
    assert result['sampled']['cold_invisible_non_neutral'] == 0
    assert result['sampled']['fresh_initial_speed_mps']['max'] <= p.task.v0_max * 3**.5 + 1e-6
    assert result['sampled']['speed_contract']['hard_velocity_limiter'] is False
    assert result['sampled']['analytic_informed_initial_speed_mps']['p50'] > 1.
    assert audit(p, n=512, measured_gate_mm=(140., 140.)) == result
    assert 'gate_unconfirmed' in codes(audit(p, n=128))
    assert 'gate_mismatch' in codes(audit(p, n=128, measured_gate_mm=(150., 140.)))
    ideal = copy.deepcopy(p)
    ideal.task.dr = False
    ideal.cam.px_noise = 0
    ideal.cam.observation_contract = 'legacy'
    ideal.task.delay_s = .001
    found = codes(audit(ideal, n=128))
    assert {'dynamics_disabled', 'observation_noise', 'frontend_contract',
            'delay_clipping', 'sample_spread_mass', 'cold_start_truth'} <= found, found
    wrong = copy.deepcopy(p)
    wrong.task.objective = 'impact'
    blocked = audit(wrong, n=128)
    assert codes(blocked) == {'objective'} and not blocked['sampled']
    # Randomization must reach the plant and persist for an entire episode.
    env = GapEnv(p, 'cpu')
    obs = env.reset(128)
    original = {key: value.clone() for key, value in env.dr.items()}
    u = torch.zeros(128, 4)
    u[:, 0] = p.body.mass * 9.81
    one = torch.ones(128)
    nominal = dict(mass=one*p.body.mass, thrust_gain=one, drag_scale=one,
                   tau_scale=one, voltage=env.dr['voltage'])
    heavy = {**nominal, 'mass': nominal['mass'] * 1.1}
    a = step(env.s, u, p, p.body.dt_ctrl, dr=nominal)
    b = step(env.s, u, p, p.body.dt_ctrl, dr=heavy)
    assert (a.v-b.v).abs().max() > .001
    env.s.v[:, 0] = p.task.v_cap + 2.
    fast = step(env.s, u, p, p.body.dt_ctrl, dr=nominal)
    assert (fast.v.norm(dim=-1) > p.task.v_cap).all(), 'soft cost is not a safety speed limiter'
    obs, _, _, _ = env.step(torch.zeros(128, 4))
    for key in original:
        torch.testing.assert_close(original[key], env.dr[key], atol=0, rtol=0)
    mask = torch.arange(128) % 2 == 0
    env.reset_where(mask, obs)
    for key in original:
        torch.testing.assert_close(original[key][~mask], env.dr[key][~mask], atol=0, rtol=0)
        assert not torch.equal(original[key][mask], env.dr[key][mask])
    print('PASS: actual DR spread/bounds, cold-start masking, mismatch detection, reproducibility, RNG isolation, gap-only scope')
    print('PASS: randomized mass affects dynamics; episode parameters persist; partial reset preserves continuing episodes')


if __name__ == '__main__':
    main()
