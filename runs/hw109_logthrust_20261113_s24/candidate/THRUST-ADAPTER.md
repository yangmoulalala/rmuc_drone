This bundle requires the voltage-aware adapter in thrust_map.h.
Policy a0 represents 2*T_newtons/2.8-1. Convert to Newtons, then call
candidate_thrust_rc_us(T, measured_battery_volts). The board currently uses
a different linear conversion; replacing policy.h alone is insufficient.
Action history must retain Newton-normalized commands after saturation,
with T_clipped=min(T, 2.8*(V/3.5)^2), as used by this simulation.
Only RC 1588..1776 us and V 3.04..3.41 lie in the rectangular log support;
even there the force is an IMU proxy from gentle ANGLE flight. Outside it,
piecewise linear tails and the 2.8 N endpoint at 3.5 V are assumptions.
The voltage is constant per simulated episode, not a discharge model.
This adapter has numerical checks; it has not been integrated or flight tested.
