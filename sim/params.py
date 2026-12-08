"""Platform / task parameters.

Every number marked TODO must be MEASURED on the real vehicle and camera.
Defaults model a ~100 mm wheelbase, 2-inch prop quad.

Override without touching code:
    python -c "from sim.params import P; P=load('cfg/my.json')"
"""
from __future__ import annotations

import dataclasses
import json
from dataclasses import dataclass, field


@dataclass
class Body:
    # --- mass & geometry -------------------------------------------------
    mass: float = 0.060            # kg            TODO weigh with battery
    wheelbase: float = 0.070       # m, motor-to-motor diagonal  (measured)
    prop_dia: float = 0.040        # m, 1.5 inch                (measured)
    thickness: float = 0.020       # m, lowest to highest point  TODO measure
    # Optional conservative square envelope, INCLUDING swept props (metres).
    # This overrides collision geometry only; it is NOT a measured prop diameter.
    # None preserves the historical four-disc footprint.
    collision_box_side: float | None = None
    # half-extents of the collision box in the BODY frame.
    # For an X quad the prop discs occupy (+-a, +-a) with a = wheelbase/(2*sqrt2).
    # Bounding box half width = a + prop_dia/2.
    @property
    def arm(self) -> float:
        """motor centre offset from the body centre, along x or y"""
        return self.wheelbase / (2 ** 0.5) / 2

    @property
    def prop_r(self) -> float:
        return self.prop_dia / 2

    @property
    def half_span(self) -> float:
        """Aligned half-width of the configured collision footprint.

        The footprint is the convex hull of four discs, so its support
        function along a body direction at angle t is a(|cos t|+|sin t|)+r.
        This value is that support at t=0 (i.e. best case, wings level and
        yaw aligned with the gate).
        """
        if self.collision_box_side is not None:
            return self.collision_box_side / 2
        return self.arm + self.prop_r

    @property
    def half_span_diag(self) -> float:
        """Worst-case half-width: support along the 45 deg diagonal."""
        if self.collision_box_side is not None:
            return self.collision_box_side / (2 ** 0.5)
        return self.arm * (2 ** 0.5) + self.prop_r

    def horizontal_support(self, yaw: float) -> float:
        """Horizontal half-width at a yaw in radians (level vehicle)."""
        import math
        cs = abs(math.cos(yaw)) + abs(math.sin(yaw))
        if self.collision_box_side is not None:
            return self.collision_box_side / 2 * cs
        return self.arm * cs + self.prop_r

    # --- actuation -------------------------------------------------------
    max_thrust: float = 2.8        # N, total (T/W ~ 4.8)   TODO bench test
    tau_thrust: float = 0.020      # s, motor+prop first order lag
    tau_rate: float = 0.025        # s, BF rate loop first order approximation
    max_rate: float = 10.0         # rad/s, command clamp
    # --- drag (body frame acceleration) ----------------------------------
    drag_c1: float = 0.80          # 1/s   linear
    drag_c2: float = 0.060         # 1/m   quadratic (a = c1*v + c2*|v|*v)
    # --- control loop -----------------------------------------------------
    dt_ctrl: float = 1.0 / 30.0    # s, one vision frame
    n_sub: int = 4                 # integration substeps per control step


@dataclass
class Camera:
    width: int = 2560
    height: int = 1440
    # measured: D 90, H 81, V 51 deg  -> consistent with a 16:9 sensor, so
    # setting hfov alone reproduces the given vertical field of view
    hfov_deg: float = 81.0          # measured
    tilt_deg: float = 12.0          # historical/general default; current hardware is explicit in hardware-current.json
    # camera position in body frame (m)
    offset_x: float = 0.020
    offset_z: float = 0.000
    # The front-end runs on the ISP-downscaled image (docs/policy-design.md), so every
    # pixel quantity below is in PROCESSING pixels (proc_width wide), not in
    # sensor pixels.  Noise in sensor pixels = value * width / proc_width.
    proc_width: int = 1280
    # detection noise (processing pixels)
    px_noise: float = 1.5          # 1-sigma pixel noise on the centre
    corner_px_noise: float = 1.5
    min_blob_px: float = 2.0       # smallest detectable blob "width"
    min_quad_px: float = 15.0      # need >= this apparent width for a 4-edge fit
    n_noise_deg: float = 2.0       # normal-vector noise at n_ref_px apparent width
    n_ref_px: float = 60.0         # (grows ~1/width below that, capped x10)
    dropout_prob: float = 0.05
    quad_features: bool = True    # False: detector has no measured normal/quad
    observation_contract: str = 'legacy'  # 'lamp': constant aspect, cold invisible reset
    # Optional calibrated physical sensor model. Policy uv remains in the
    # canonical training FoV; these values control projection and visibility.
    fx: float | None = None
    fy: float | None = None
    cx: float | None = None
    cy: float | None = None
    distortion: list[float] | None = None  # Brown-Conrady k1,k2,p1,p2,k3
    # Physical recognition target is separate from the traversable opening.
    # None preserves historical square-gate imaging for old experiments.
    target_width: float | None = None
    target_height: float | None = None
    lamp_length: float | None = None

    @property
    def f(self) -> float:
        import math
        if self.fx is not None and self.fy is not None:
            return math.sqrt(self.fx * self.fy)
        return (self.width / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)


@dataclass
class Gate:
    width: float = 0.140           # m
    height: float = 0.140          # m
    bar: float = 0.020             # m, frame bar thickness (collision depth)


@dataclass
class Task:
    objective: str = 'gap'        # 'gap', 'impact', or 'continuous_impact'
    impact_tolerance: float = 0.020  # m; user confirmed 2026-11-13
    impact_restitution: float = 0.36  # horizontal wall bounce restitution (matches rmuc2027_sim)
    impact_min_speed: float = 0.35    # m/s minimum normal speed to count as impact
    impact_cooldown_s: float = 0.35   # s minimum interval between counted impacts
    retreat_dist: float = 0.90        # m standoff distance for continuous re-strike
    retreat_speed: float = 1.65       # m/s target retreat speed
    retreat_z_offset: float = -0.14   # m vertical offset during retreat (keeps target in 14 deg camera FoV)
    continuous_max_dist: float = 18.0 # m out-of-bounds radius in continuous_impact
    continuous_wall_half_extent: float = 0.65  # m solid base wall half-extent around armor plate
    d_min: float = 1.5             # m, closest sampled start distance
    d_max: float = 15.0            # m
    cone_deg: float = 22.0         # half angle of the start "funnel"
    yaw_err_deg: float = 12.0      # initial yaw error
    v0_max: float = 0.30           # m/s initial speed
    v_cap: float = 4.5             # m/s soft speed cap (cost only)
    v_work: float = 2.0            # m/s working forward speed (baseline)
    horizon: int = 360             # control steps (11 s @30 Hz)
    # cost weights
    w_time: float = 1.0
    w_tgo: float = 1.0             # dense "estimated time to reach the gate"
    tgo_cost_max: float = 25.0     # s, clip on the tgo cost (far / stalled)
    w_prog: float = 2.0            # potential-based (d - d_prev): the only term with a gradient when flying AWAY (tgo clamps)
    w_bear: float = 1.0
    w_center: float = 2.0          # coarse funnel shaping (predicted error)
    w_margin: float = 6.0          # terminal cost on the predicted margin
    short_cap: float = 3.0         # cap on the normalised margin shortfall
    d_hard: float = 0.55           # m, hard cutoff on the predicted-margin term
    w_cross: float = 20.0          # terminal cost on the TRUE crossing margin
    margin_target: float = 0.45    # want this fraction of the best-case margin
    l_pred: float = 0.20           # m, coarse predicted-error scale (at the gate)
    center_k: float = 0.25         # scale grows by this per metre of distance
    d_fine: float = 0.80           # m, distance at which accuracy bites
    tgo_max: float = 3.0           # s, clip on time-to-go extrapolation
    w_align: float = 1.0
    w_coll: float = 6.0
    w_act: float = 0.2
    w_fov: float = 1.5
    w_speed: float = 2.0
    # distance shaping lengths (m): cost_s = exp(-(d/L)^2)
    d_center: float = 2.0
    d_align: float = 1.2
    d_coll: float = 0.35
    coll_penalty: float = 25.0     # terminal cost, in "seconds"
    coll_soft: float = 0.003       # m, sigmoid width of the collision penalty (0 = boolean, no gradient)
    timeout_penalty: float = 40.0  # worst outcome: never even reached the gate
    # TOTAL command latency: image exposure -> motors.  One control step
    # (dt_ctrl) is structural (ZOH); the remainder is applied as a fractional
    # delay inside the step.  The original design estimated 55-60 ms end to end.
    delay_s: float = 0.055         # TODO measure (M0)
    delay_jitter_s: float = 0.008  # uniform +- per episode
    # ---- domain randomisation (per episode, uniform +-fraction) ----------
    dr: bool = True
    dr_mass: float = 0.10
    dr_thrust: float = 0.10
    dr_drag: float = 0.20
    dr_tau: float = 0.20
    # ---- informed reset (ZJU Algorithm S1) ----------------------------
    # With probability ir_p an episode starts mid-approach instead of at a
    # fresh start.  This attacks the state-distribution mismatch directly:
    # the policy quickly leaves the narrow "fresh start" slice and lives
    # somewhere else entirely, so training only on fresh starts optimises a
    # distribution it never sees.
    ir_p: float = 0.3
    ir_d_min: float = 0.45         # m, closest informed start distance
    ir_d_max: float | None = None  # m, farthest (None = the band's dmax)
    ir_bias: float = 2.5           # distance exponent: >1 concentrates near the gate
    ir_frac: float = 0.30          # unused; kept for config compatibility
    ir_spread: float = 0.55        # lateral sigma as a fraction of the cone radius
    # ---- velocity estimation noise (simulates real sensor fusion) --------
    sigma_v: float = 0.05          # m/s, 1-sigma velocity estimation error
    thrust_feature: bool = True   # False: observe k_hat=1, as on current board
    observation_period_s: float | None = None  # physical history interval; None = legacy per-step
    thrust_estimator: str = 'legacy'  # 'imu': causal command model + accelerometer
    accel_noise: float = 0.15     # m/s^2, assumed IMU noise, not measured
    accel_bias: float = 0.15      # m/s^2, per-episode uniform bias assumption


@dataclass
class ThrustModel:
    # Log-derived local RC-throttle proxy. Disabled for historical experiments.
    enabled: bool = False
    compensate: bool = True       # invert calibration before sending RC
    reference_voltage: float = 3.5
    voltage_min: float = 3.04
    voltage_max: float = 3.41
    local_u_min: float = 0.588     # u=(RC throttle-1000)/1000, NOT motor PWM
    local_u_max: float = 0.776
    calibration_c1: float = 0.799001941082238
    calibration_c2: float = 1.6451533972269232
    plant_c1: float = 1.0772932692863892
    plant_c2: float = 1.270173667878505
    tail_full_thrust: float = 2.8  # assumed endpoint at reference V; UNMEASURED
    source_fit: str = ''
    source_sha256: str = ''


@dataclass
class Params:
    body: Body = field(default_factory=Body)
    cam: Camera = field(default_factory=Camera)
    gate: Gate = field(default_factory=Gate)
    task: Task = field(default_factory=Task)
    thrust: ThrustModel = field(default_factory=ThrustModel)

    def to_json(self, path: str) -> None:
        with open(path, "w") as f:
            json.dump(_to_dict(self), f, indent=2)


def _to_dict(dc: dataclasses.dataclass) -> dict:
    out = {}
    for f in dataclasses.fields(dc):
        v = getattr(dc, f.name)
        out[f.name] = _to_dict(v) if dataclasses.is_dataclass(v) else v
    return out


def load(path: str) -> Params:
    p = Params()
    with open(path) as f:
        d = json.load(f)
    for k, v in d.items():
        sub = getattr(p, k)
        for kk, vv in v.items():
            setattr(sub, kk, vv)
    if p.body.collision_box_side is not None and p.body.collision_box_side <= 0:
        raise ValueError('body.collision_box_side must be positive or null')
    if p.task.thrust_estimator not in ('legacy', 'imu'):
        raise ValueError('unknown thrust estimator')
    if p.task.objective not in ('gap', 'impact', 'continuous_impact') or p.task.impact_tolerance <= 0:
        raise ValueError('invalid task objective / impact tolerance')
    if p.cam.observation_contract not in ('legacy', 'lamp'):
        raise ValueError('unknown camera observation contract')
    intrinsics = (p.cam.fx, p.cam.fy, p.cam.cx, p.cam.cy)
    if any(x is not None for x in intrinsics):
        import math
        if (any(x is None or not math.isfinite(x) for x in intrinsics)
                or min(p.cam.fx, p.cam.fy) <= 0):
            raise ValueError('calibrated camera requires finite fx/fy/cx/cy and positive focal lengths')
    if p.cam.distortion is not None:
        import math
        if (p.cam.fx is None or len(p.cam.distortion) != 5
                or not all(math.isfinite(x) for x in p.cam.distortion)):
            raise ValueError('distortion requires calibrated intrinsics and five finite coefficients')
    if ((p.cam.target_width is not None and p.cam.target_width <= 0)
            or (p.cam.target_height is not None and p.cam.target_height <= 0)
            or (p.cam.lamp_length is not None and p.cam.lamp_length <= 0)):
        raise ValueError('physical target dimensions and lamp length must be positive')
    if (p.cam.lamp_length is not None
            and (p.cam.target_width is None or p.cam.target_height is None)):
        raise ValueError('lamp-length range proxy requires explicit physical target width and height')
    if min(p.task.accel_noise, p.task.accel_bias) < 0:
        raise ValueError('accelerometer noise/bias must be non-negative')
    m = p.thrust
    if m.enabled:
        if not (0 < m.local_u_min < m.local_u_max < 1
                and 0 < m.voltage_min <= m.voltage_max and m.reference_voltage > 0):
            raise ValueError('invalid local thrust/voltage support')
        for c1, c2 in ((m.calibration_c1, m.calibration_c2), (m.plant_c1, m.plant_c2)):
            if min(c1, c2) <= 0 or m.tail_full_thrust <= c1*m.local_u_max + c2*m.local_u_max**2:
                raise ValueError('thrust curve and assumed tail must be positive and monotone')
    return p


if __name__ == "__main__":
    import math

    p = Params()
    half = p.body.half_span
    diag = p.body.half_span_diag
    fits = 2 * diag <= p.gate.width
    print(f"footprint span (yaw 0)     : {2*half*1000:.1f} mm")
    print(f"footprint span (yaw 45deg) : {2*diag*1000:.1f} mm"
          f"   {'fits' if fits else '<-- CANNOT FIT'}")
    print(f"lateral margin (yaw 0)     : +-{(p.gate.width/2 - half)*1000:.2f} mm   <-- THE number that matters")
    print(f"lateral margin (yaw 45deg) : +-{(p.gate.width/2 - diag)*1000:.2f} mm   (worst case)")
    # max yaw offset while level: a(|cos|+|sin|) + r <= W/2 (only binds if !fits)
    a = p.body.collision_box_side / 2 if p.body.collision_box_side is not None else p.body.arm
    r = 0.0 if p.body.collision_box_side is not None else p.body.prop_r
    max_abs_cos_sin = (p.gate.width / 2 - r) / a
    if max_abs_cos_sin >= 2 ** 0.5:
        print(f"max yaw misalignment       : unconstrained (any yaw fits)")
    else:
        yaw_lim = math.degrees(math.asin(max_abs_cos_sin / 2 ** 0.5) - math.pi / 4)
        print(f"max yaw misalignment       : +-{yaw_lim:.1f} deg (level flight)")
    print(f"vertical margin            : +-{(p.gate.height/2 - p.body.thickness/2)*1000:.2f} mm")
    # "yaw is unconstrained" (it FITS at any yaw) is not the same as "yaw is
    # free" (it costs margin).  The margin falls about 0.23 mm per degree,
    # because the 4-disc footprint is rotationally symmetric only in yaw, and
    # tilting it sideways widens the projection.  Judge the budget at the yaw
    # error the policy actually flies, not at yaw 0.
    print("lateral margin vs yaw error (level flight):")
    for yd in (0, 5, 10, 15, 25, 45):
        t2 = p.body.thickness / 2
        mu = p.gate.width / 2 - p.body.horizontal_support(math.radians(yd))
        mv = p.gate.height / 2 - t2
        print(f"    yaw {yd:2d} deg -> margin_u {mu*1000:+7.2f} mm"
              f"   worst {min(mu, mv)*1000:+7.2f} mm")
    print(f"focal length        : {p.cam.f:.0f} px")
    for d in (15, 10, 5, 3, 2, 1, 0.5):
        print(f"  gate width @{d:5.1f} m : {p.cam.f*p.gate.width/d:7.1f} px")
    vh = 2 * math.degrees(math.atan(math.tan(math.radians(p.cam.hfov_deg)/2) * p.cam.height/p.cam.width))
    print(f"vertical fov        : {vh:.1f} deg")
    print(f"corner-limit dist   : {(p.gate.height/2)/math.tan(math.radians(vh/2))*1000:.0f} mm")
