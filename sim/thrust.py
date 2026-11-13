"""Local log calibration with explicit unmeasured tails and voltage feedforward.

Policy actions remain Newtons. RC commands use the first-flight calibration;
the simulated plant uses the combined fit plus existing thrust-gain uncertainty.
The two curves are deliberately distinct. Only the local quadratic is fitted.
"""
import torch


def curve(u, voltage, model, *, plant=False):
    """Quasi-steady Newtons for normalized receiver throttle, clipped to [0,1]."""
    u = u.clamp(0, 1)
    c1, c2 = ((model.plant_c1, model.plant_c2) if plant else
              (model.calibration_c1, model.calibration_c2))
    lo, hi = model.local_u_min, model.local_u_max
    f_lo, f_hi = c1*lo + c2*lo*lo, c1*hi + c2*hi*hi
    low = u * (f_lo / lo)
    high = f_hi + (u-hi) * ((model.tail_full_thrust-f_hi) / (1-hi))
    reference_force = torch.where(u < lo, low, torch.where(u > hi, high, c1*u+c2*u*u))
    return reference_force * (voltage / model.reference_voltage)**2


def inverse(force, voltage, model):
    """Invert the calibration curve, saturating RC at 1000..2000 microseconds."""
    y = force.clamp_min(0) * (model.reference_voltage / voltage)**2
    c1, c2 = model.calibration_c1, model.calibration_c2
    lo, hi = model.local_u_min, model.local_u_max
    f_lo, f_hi = c1*lo+c2*lo*lo, c1*hi+c2*hi*hi
    local = 2*y / (c1 + (c1*c1 + 4*c2*y).sqrt())
    low = y * (lo/f_lo)
    high = hi + (y-f_hi) * ((1-hi)/(model.tail_full_thrust-f_hi))
    return torch.where(y < f_lo, low, torch.where(y > f_hi, high, local)).clamp(0, 1)


def rc_command(force, voltage, params):
    if params.thrust.compensate:
        return inverse(force, voltage, params.thrust)
    # Diagnostic: exactly the current board's linear normalized-action -> RC map.
    return (force / params.body.max_thrust).clamp(0, 1)


def executed_thrust(force, voltage, params):
    return curve(rc_command(force, voltage, params), voltage, params.thrust, plant=True)
