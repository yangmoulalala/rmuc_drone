"""Check collision margins against explicit 3D box vertices and legacy discs."""
import itertools
import math

import torch

from sim.env import GapEnv, _euler_to_R
from sim.params import Params


def main():
    torch.manual_seed(98765)
    p = Params()
    p.body.collision_box_side = 0.110
    env = GapEnv(p, 'cpu')
    n = 128
    env.p_G = torch.zeros(n, 3)
    angles = (torch.rand(n, 6) * 2 - 1) * math.pi
    body_R = _euler_to_R(*angles[:, :3].unbind(-1))
    gate_R = _euler_to_R(*angles[:, 3:].unbind(-1))
    pos = torch.randn(n, 3) * 0.02
    signs = torch.tensor(list(itertools.product((-1.0, 1.0), repeat=3)))
    vertices = signs * torch.tensor([0.055, 0.055, p.body.thickness / 2])
    world = pos[:, None, :] + torch.einsum('bij,kj->bki', body_R, vertices)
    gate_vertices = torch.einsum('bkj,bji->bki', world, gate_R)
    vertex_margin = torch.minimum(
        p.gate.width / 2 - gate_vertices[:, :, 1].abs().amax(-1),
        p.gate.height / 2 - gate_vertices[:, :, 2].abs().amax(-1))
    _, _, support_margin = env._aperture(pos, gate_R, body_R)
    torch.testing.assert_close(support_margin, vertex_margin, atol=2e-8, rtol=1e-5)

    # Exact geometric fit/contact/fail on a 140mm opening: 15mm each side.
    eye = torch.eye(3).repeat(3, 1, 1)
    env.p_G = torch.zeros(3, 3)
    _, _, margin = env._aperture(torch.tensor([[0., .014, 0.],
        [0., .015, 0.], [0., .016, 0.]]), eye, eye)
    torch.testing.assert_close(margin, torch.tensor([.001, 0., -.001]), atol=1e-8, rtol=1e-5)
    assert abs(p.body.horizontal_support(math.pi / 4) * 2 - .110 * math.sqrt(2)) < 1e-12

    # With the option absent, preserve the historical formula exactly.
    p.body.collision_box_side = None
    env.p_G = torch.zeros(n, 3)
    reference = []
    for axis, opening in ((1, p.gate.width), (2, p.gate.height)):
        d = gate_R[:, :, axis]
        direction_b = torch.einsum('bji,bj->bi', body_R, d)
        dx, dy, dz = direction_b.unbind(-1)
        ext = (p.body.arm * (dx.abs() + dy.abs())
               + p.body.prop_r * (1 - dz * dz).clamp_min(1e-6).sqrt()
               + p.body.thickness / 2 * dz.abs())
        reference.append(opening / 2 - (pos * d).sum(-1).abs() - ext)
    _, _, legacy_margin = env._aperture(pos, gate_R, body_R)
    torch.testing.assert_close(legacy_margin, torch.minimum(*reference), atol=2e-8, rtol=1e-5)
    print('PASS: arbitrary 3D box projections, boundary contact, yaw span, legacy discs')


if __name__ == '__main__':
    main()
