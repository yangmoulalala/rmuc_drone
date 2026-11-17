"""Physical mapping, saturation, delay and gradient regression checks."""
import copy
import math
import torch
from sim.params import load
from sim.thrust import curve, inverse, executed_thrust
from sim.env import GapEnv
from sim.quad import step as quad_step


def main():
    p = load('cfg/hardware-current.json')
    m = p.thrust
    u = torch.linspace(0, 1, 1001, dtype=torch.float64)
    v = torch.full_like(u, 3.2)
    force = curve(u, v, m)
    torch.testing.assert_close(inverse(force, v, m), u, atol=1e-12, rtol=1e-12)
    assert (force[1:] > force[:-1]).all()
    for edge in (m.local_u_min, m.local_u_max):
        near = curve(torch.tensor([edge-1e-8, edge+1e-8], dtype=u.dtype), 3.2, m)
        assert abs(float(near[1]-near[0])) < 1e-6
    local = u[(u >= m.local_u_min) & (u <= m.local_u_max)]
    torch.testing.assert_close(curve(local, 3.2, m),
                              (3.2/3.5)**2*(m.calibration_c1*local+m.calibration_c2*local**2))
    torch.testing.assert_close(curve(u, 3.0, m)/3.0**2, curve(u, 3.4, m)/3.4**2)
    hover = torch.tensor([p.body.mass*9.81], dtype=torch.float64)
    rc = inverse(hover, 3.2, m)
    assert m.local_u_min < rc.item() < m.local_u_max
    assert abs(executed_thrust(hover, 3.2, p).item()-hover.item()) > 0.005
    torch.testing.assert_close(inverse(torch.tensor([100.]), 3.2, m), torch.ones(1))

    env = GapEnv(p, 'cpu')
    env.reset(8, gen=torch.Generator().manual_seed(42), informed_p=0)
    env.dr['voltage'].fill_(3.2)
    initial = copy.deepcopy(env.s)
    old = env.u_prev.clone()
    expected = quad_step(initial, old, p, p.body.dt_ctrl, u_old=old,
                         delay_extra=env.delay_extra, dr=env.dr)
    action = torch.zeros(8, 4, requires_grad=True)
    env.step(action)
    # First new command is queued; existing fractional delay still executes hover.
    torch.testing.assert_close(env.s.p, expected.p)
    env.step(torch.ones(8, 4))
    cap = m.tail_full_thrust*(3.2/m.reference_voltage)**2
    torch.testing.assert_close(env.u_prev[:, 0], torch.full((8,), cap))
    torch.testing.assert_close(env.a_norm_prev[:, 0], torch.full((8,), 2*cap/p.body.max_thrust-1))
    assert env.stat['thrust_saturated'].sum() == 8
    env.step(torch.zeros(8, 4))
    # At 70 Hz the delayed first command needs more than three control steps.
    for _ in range(math.ceil((p.task.delay_s+p.task.delay_jitter_s)/p.body.dt_ctrl)):
        env.step(torch.zeros(8, 4))
    env.s.v.sum().backward()
    assert action.grad is not None and torch.isfinite(action.grad).all() and action.grad.abs().sum() > 0

    # Disabled curves cannot alter either random draws or the legacy plant.
    p.thrust.enabled = False
    other = copy.deepcopy(p)
    other.thrust.plant_c1 = 999.
    paired = []
    for cfg in (p, other):
        torch.manual_seed(7)
        e = GapEnv(cfg, 'cpu')
        o = e.reset(8, gen=torch.Generator().manual_seed(8))
        for k in range(5):
            torch.manual_seed(9+k)
            o, *_ = e.step(torch.zeros(8, 4))
        paired.append((o, e.s.p))
    for a, b in zip(*paired):
        torch.testing.assert_close(a, b, atol=0, rtol=0)
    print(f'PASS: curve/inverse/voltage/saturation/delay/autograd/disabled; hover RC={1000+1000*rc.item():.1f} us')


if __name__ == '__main__':
    main()
