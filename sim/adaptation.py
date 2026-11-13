"""Causal thrust adaptation. No plant parameters, pose, velocity or gate inputs.

The accelerometer supplies body-z specific force (m/s^2), including drag.
The predictor uses only sent Newton commands, nominal lag and nominal latency.
Its gain absorbs mass, thrust and local RC-map error. This is an experimental
sensor contract, NOT the legacy simulator's privileged thrust estimator.
"""
import torch


def predict_force(force, command, old_command, params):
    b = params.body
    h = b.dt_ctrl / b.n_sub
    extra = max(0., min(b.dt_ctrl, params.task.delay_s-b.dt_ctrl))
    for i in range(b.n_sub):
        target = old_command if i*h < extra else command
        force = force + min(1., h/b.tau_thrust)*(target-force)
    return force


def update_gain(gain, specific_z, predicted_n, mass, alpha=0.08):
    nominal_acc = predicted_n / mass
    sample = (specific_z / nominal_acc.clamp_min(2.)).clamp(0.7, 1.4)
    good = ((nominal_acc > 4.) & (specific_z > 3.) & (specific_z < 20.))
    return torch.where(good, gain + alpha*(sample-gain), gain)
