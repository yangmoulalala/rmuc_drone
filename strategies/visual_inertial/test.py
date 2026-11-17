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
    print('PASS: noisy four-lamp sensor packet; observation-only finite bounded control')


if __name__ == '__main__':
    main()
