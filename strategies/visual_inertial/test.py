"""Noisy sensor packet and observation-only visual inertial controller."""
import torch

from sim.env import GapEnv
from sim.params import load
from strategies.visual_inertial.controller import VisualInertialController, MultiHypothesisController
from sim.camera import sensor_pixels


def main():
    torch.set_num_threads(4)
    torch.manual_seed(7)
    p = load('cfg/hardware-current.json')
    env = GapEnv(p, 'cpu')
    obs = env.reset(8, informed_p=0.)
    feat = env.perc.observe(env.s.p, env.s.q, env.p_G, env.R_G, noise=True)
    assert feat['lamp_endpoints_px'].shape == (8, 4, 2)
    assert feat['lamp_endpoints_valid'].dtype == torch.bool
    packet = dict(specific_force=torch.tensor([[0., 0., 9.81]]).repeat(8, 1),
                  lamp_px=feat['lamp_endpoints_px'], lamp_valid=feat['lamp_endpoints_valid'],
                  voltage=env.dr['voltage'], nav_velocity_body=torch.zeros(8, 3),
                  nav_new=True, nav_sigma=.05)
    for controller in (VisualInertialController(p, speed=1.5),
                       MultiHypothesisController(p, speed=1.5)):
        action = controller.control(obs, packet, torch.zeros(8, 4))
        assert torch.isfinite(action).all() and action.abs().max() <= 1
        assert not hasattr(controller, 'true_gate_normal')
    # The sensor provides distorted RAW pixels; the estimator converts them
    # back to its rectified projection coordinate.
    undistorted = torch.rand(64, 4, 2)
    undistorted[..., 0] = undistorted[..., 0]*500+70
    undistorted[..., 1] = undistorted[..., 1]*350+45
    raw = torch.stack(sensor_pixels(undistorted[..., 0], undistorted[..., 1], p.cam), -1)
    rectified = VisualInertialController(p).rectify_pixels(raw)
    torch.testing.assert_close(rectified, undistorted, atol=2e-3, rtol=0)

    # GNC2.1-inspired Huber/NIS outlier rejection & Rice online noise estimation:
    # Place gates at ~2.0 m in front so all 8 episodes have valid lamp endpoints,
    # run 18 clean steps so EKF matures, then inject a +80 px reflection glitch.
    obs2 = env.reset(8, informed_p=0.)
    env.s.p[:] = torch.tensor([0., 0., 1.0])
    env.s.q[:] = torch.tensor([1., 0., 0., 0.])
    env.p_G[:] = torch.tensor([1.8, 0., 1.45])
    env.R_G[:] = torch.diag(torch.tensor([-1., -1., 1.]))
    obs2[:, :3] = torch.tensor([0., 0., -1.])
    obs2[:, 3:6] = 0.
    obs2[:, 35:38] = torch.tensor([1.8 - p.cam.offset_x, 0., 0.45 - p.cam.offset_z])
    feat2 = env.perc.observe(env.s.p, env.s.q, env.p_G, env.R_G, noise=False)
    clean_px = feat2['lamp_endpoints_px'].clone()
    clean_valid = feat2['lamp_endpoints_valid'].clone()
    assert clean_valid.all()
    robust = VisualInertialController(p, speed=1.5, huber_delta=5.0, rice_adapt=True)
    unguarded = VisualInertialController(p, speed=1.5, huber_delta=None, rice_adapt=False)
    gen = torch.Generator().manual_seed(19)
    for _ in range(15):
        jitter = torch.randn(clean_px.shape, generator=gen) * float(p.cam.corner_px_noise)
        pkt = dict(specific_force=torch.tensor([[0., 0., 9.81]]).repeat(8, 1),
                   lamp_px=clean_px + jitter, lamp_valid=clean_valid,
                   voltage=env.dr['voltage'], nav_velocity_body=torch.zeros(8, 3),
                   nav_new=True, nav_sigma=.05)
        robust.control(obs2, pkt, torch.zeros(8, 4))
        unguarded.control(obs2, pkt, torch.zeros(8, 4))
    r_before_rob = robust.r.clone()
    r_before_ung = unguarded.r.clone()
    glitch_pkt = dict(specific_force=torch.tensor([[0., 0., 9.81]]).repeat(8, 1),
                      lamp_px=clean_px + 80.0, lamp_valid=clean_valid,
                      voltage=env.dr['voltage'], nav_velocity_body=torch.zeros(8, 3),
                      nav_new=True, nav_sigma=.05)
    robust.control(obs2, glitch_pkt, torch.zeros(8, 4))
    unguarded.control(obs2, glitch_pkt, torch.zeros(8, 4))
    jump_rob_mm = float((robust.r - r_before_rob).norm(dim=-1).max() * 1000.0)
    jump_ung_mm = float((unguarded.r - r_before_ung).norm(dim=-1).max() * 1000.0)
    assert (robust.outliers_rejected >= 1).all()
    assert jump_rob_mm < 15.0 and jump_ung_mm > 50.0 and jump_rob_mm < jump_ung_mm * 0.15, (jump_rob_mm, jump_ung_mm)

    # Optional Rice online noise adaptation: tripling pixel noise raises rice_sigma_px smoothly.
    for _ in range(40):
        jitter = torch.randn(clean_px.shape, generator=gen) * (3.0 * float(p.cam.corner_px_noise))
        pkt = dict(specific_force=torch.tensor([[0., 0., 9.81]]).repeat(8, 1),
                   lamp_px=clean_px + jitter, lamp_valid=clean_valid,
                   voltage=env.dr['voltage'], nav_velocity_body=torch.zeros(8, 3),
                   nav_new=True, nav_sigma=.05)
        robust.control(obs2, pkt, torch.zeros(8, 4))
    assert float(robust.rice_sigma_px.mean()) > 1.35 * float(p.cam.corner_px_noise), float(robust.rice_sigma_px.mean())
    print(f'PASS: noisy four-lamp packet; robust Huber glitch jump {jump_rob_mm:.2f}mm vs {jump_ung_mm:.1f}mm unguarded; Rice sigma={float(robust.rice_sigma_px.mean()):.2f}px')


if __name__ == '__main__':
    main()
