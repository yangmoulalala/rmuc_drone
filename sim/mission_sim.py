"""Adversarial closed-loop 3D physics simulator for the autonomous hard-target mission.

Calls the ACTUAL compiled onboard C stack (onboard/build/native/libmission_sim.so:
mission_control.c + vertical_estimator.c + flight_control.c + control_guard.c + msp.c)
with real MTF02P alignment=8 (CW270_DEG_FLIP) and 5-frame/160 ms RAW10 target_guard,
inside a high-fidelity adversarial 3D physics & hardware-fault testbed:
  - 110 g, 90 mm wheelbase, 110 mm box, 65 mm thickness, 14 deg camera pitch
  - Mass/thrust/drag domain randomization, v11 roll/pitch trim bias, wind draft, ground effect
  - Exact Betaflight 2026.6.2 armingDisableFlags bitmask (ANGLE, THROTTLE, CRASH_DETECTED,
    CRASHFLIP, ARM_SWITCH) with patched companion interlock + 150 ms DShot dwell
  - 1 kHz pre-LPF PT1 (alpha=0.35) linear accel & forward -X decel peak latching + BMI270
    +-16 g clipping + realistic prop vibration noise + 40 Hz 0x2F31 polling latency
  - Real vision.c 145 px close-range cutoff (~0.34 m), angled targets, point-pair range
    foreshortening, motion blur dropout, and SC3336 camera stall injection
  - Real MTF02P 4 counts/deg quantization (0.218 m/s steps @ 1 m), UART jitter, 37 ms delay,
    tilted/inverted ToF ceiling returns, and near-ground ToF dropout
  - High-inertia 110 g CrashFlip physics (alpha=140 rad/s^2, crashflip_rate=0 worst case)
    + Betaflight Mahony AHRS 750 ms post-crash convergence delay
  - Indoor room boundary wall collision tracking + target yaw-spin impact perturbation
  - Nonlinear 1S LiPo discharge + dynamic internal-resistance voltage sag down to <2.5 V
"""
from __future__ import annotations

import ctypes
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
LIB_PATH = ROOT / "onboard" / "build" / "native" / "libmission_sim.so"
HW_CFG_PATH = ROOT / "cfg" / "hardware-current.json"

STATE_NAMES = {
    0: "MISSION_IDLE",
    1: "MISSION_TAKEOFF",
    2: "MISSION_SEARCH",
    3: "MISSION_APPROACH",
    4: "MISSION_TERMINAL_RAM",
    5: "MISSION_IMPACT_RECOVER",
    6: "MISSION_MISS_BRAKE",
    7: "MISSION_RETREAT",
    8: "MISSION_GROUND_RECOVER",
    9: "MISSION_TURTLE_PREP",
    10: "MISSION_TURTLE_FLIP",
    11: "MISSION_TURTLE_SETTLE",
    12: "MISSION_LOW_BATTERY_LAND",
    13: "MISSION_LANDED_DONE",
    14: "MISSION_FAULT_DISARM",
}

# Betaflight armingDisableFlags bits
BF_FLAG_ANGLE = 1 << 7
BF_FLAG_THROTTLE = 1 << 9
BF_FLAG_CRASH_DETECTED = 1 << 16
BF_FLAG_ARM_SWITCH = 1 << 20
BF_FLAG_CRASHFLIP = 1 << 25


class MissionSimStepOut(ctypes.Structure):
    _fields_ = [
        ("rc_valid", ctypes.c_int),
        ("use_raw_sticks", ctypes.c_int),
        ("fc_mode", ctypes.c_int),
        ("state", ctypes.c_int),
        ("semantic_rc", ctypes.c_uint16 * 4),
        ("action", ctypes.c_float * 4),
        ("applied_action", ctypes.c_float * 4),
        ("height_m", ctypes.c_float),
        ("vel_fwd_m_s", ctypes.c_float),
        ("vel_left_m_s", ctypes.c_float),
        ("battery_filtered_v", ctypes.c_float),
        ("flow_valid", ctypes.c_int),
        ("low_battery_latched", ctypes.c_int),
        ("last_impact_succeeded", ctypes.c_int),
        ("impact_count", ctypes.c_uint),
        ("miss_count", ctypes.c_uint),
        ("attack_attempts", ctypes.c_uint),
        ("turtle_attempts", ctypes.c_uint),
        ("total_turtle_flips", ctypes.c_uint),
        ("reason", ctypes.c_char * 64),
    ]


def _load_bridge():
    if not LIB_PATH.exists():
        raise FileNotFoundError(f"Build libmission_sim.so first via `make -C onboard all`: {LIB_PATH}")
    lib = ctypes.CDLL(str(LIB_PATH))
    lib.mission_sim_create.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_uint]
    lib.mission_sim_create.restype = ctypes.c_void_p
    lib.mission_sim_destroy.argtypes = [ctypes.c_void_p]
    lib.mission_sim_destroy.restype = None
    lib.mission_sim_step.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint64,
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_int, ctypes.c_uint,
        ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.POINTER(MissionSimStepOut),
    ]
    lib.mission_sim_step.restype = ctypes.c_int
    return lib


def quat_to_R(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    n = max(1e-12, w * w + x * x + y * y + z * z)
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([
        [1.0 - (yy + zz), xy - wz, xz + wy],
        [xy + wz, 1.0 - (xx + zz), yz - wx],
        [xz - wy, yz + wx, 1.0 - (xx + yy)],
    ], dtype=np.float64)


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], dtype=np.float64)


def quat_exp(w: np.ndarray, dt: float) -> np.ndarray:
    norm_w = float(np.linalg.norm(w))
    ang = norm_w * dt
    if ang < 1e-7:
        return np.array([1.0, 0.5 * w[0] * dt, 0.5 * w[1] * dt, 0.5 * w[2] * dt], dtype=np.float64)
    axis = w / norm_w
    s = math.sin(0.5 * ang)
    return np.array([math.cos(0.5 * ang), axis[0] * s, axis[1] * s, axis[2] * s], dtype=np.float64)


def euler_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    r = math.radians(roll_deg) * 0.5
    p = math.radians(pitch_deg) * 0.5
    y = math.radians(-yaw_deg) * 0.5
    qr = np.array([math.cos(r), math.sin(r), 0.0, 0.0])
    qp = np.array([math.cos(p), 0.0, math.sin(p), 0.0])
    qy = np.array([math.cos(y), 0.0, 0.0, math.sin(y)])
    q = quat_mul(quat_mul(qy, qp), qr)
    return q / np.linalg.norm(q)


def R_to_euler_deg(R: np.ndarray) -> tuple[float, float, float]:
    sin_p = float(np.clip(-R[2, 0], -1.0, 1.0))
    pitch = math.asin(sin_p)
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw_ccw = math.atan2(R[1, 0], R[0, 0])
    yaw_cw = -math.degrees(yaw_ccw)
    while yaw_cw < 0.0:
        yaw_cw += 360.0
    while yaw_cw >= 360.0:
        yaw_cw -= 360.0
    return math.degrees(roll), math.degrees(pitch), yaw_cw


@dataclass
class ScenarioConfig:
    name: str = "nominal"
    seed: int = 42
    duration_s: float = 45.0
    init_pos: tuple[float, float, float] = (0.0, 0.0, 0.0325)
    init_euler_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    target_pos: tuple[float, float, float] = (2.5, 0.0, 1.0)
    target_yaw_deg: float = 0.0            # board orientation yaw (deg)
    approach_speed_m_s: float = 1.55
    init_voltage: float = 3.82
    low_battery_volts: float = 3.25
    discharge_rate_v_per_s: float = 0.015
    flow_quality: int = 180
    # Adversarial hardware/environment parameters
    mass_scale: float = 1.0
    thrust_scale: float = 1.0
    drag_scale: float = 1.0
    roll_bias_deg: float = 0.0             # persistent v11-style trim bias (deg)
    pitch_bias_deg: float = 0.0
    wind_xy: tuple[float, float] = (0.0, 0.0)
    prop_vib_g: float = 0.65               # realistic whoop vertical/lateral prop vibration RMS (g)
    mtf_quantize: bool = True              # real 4 counts/deg MTF02P integer quantization
    real_vision_145px: bool = True         # real vision.c 145 px close-range cutoff (~0.34 m)
    turtle_alpha_rad_s2: float = 140.0     # realistic 110 g whoop reverse-prop angular accel
    turtle_crashflip_rate: float = 0.0     # 0 = BF default (no FC attenuator, worst case!)
    ahrs_post_crash_err_deg: float = 18.0  # Mahony AHRS tilt error until 750 ms quiet settle
    room_x_min: float | None = -0.85       # indoor rear wall behind takeoff origin
    room_y_lim: float | None = 2.40        # indoor side walls
    ceiling_z_m: float = 2.80              # inverted ToF ceiling reflection
    tof_dropout_below_m: float = 0.0       # e.g. 0.25 m to test landing ToF dropout
    tof_dead_from_start: bool = False      # e.g. ToF dead during takeoff
    force_miss_on_first_ram: bool = False
    force_severe_crash_on_hit: int = 0
    yaw_spin_on_hit_deg: float = 0.0       # e.g. 150 deg violent yaw spin on hit 1
    camera_stall_at_s: float | None = None
    human_cut_override_at_s: float | None = None
    voltage_sag_spike_at_s: float | None = None
    battery_poll_ms: int = 150             # real fc_link 20 Hz slow loop -> 150 ms battery cadence
    cam_noise: bool = True
    cam_dropout_prob: float = 0.03


@dataclass
class SimResult:
    scenario: str
    passed: bool
    summary: str
    impacts: list[dict[str, Any]] = field(default_factory=list)
    ctrl_impacts: int = 0
    false_impacts: int = 0
    retreat_rehits: int = 0
    wall_hits: int = 0
    misses: int = 0
    turtle_flips: int = 0
    states_visited: list[str] = field(default_factory=list)
    landed_low_battery: bool = False
    landed_done: bool = False
    final_state: str = ""
    final_voltage: float = 0.0
    final_z: float = 0.0
    trace: dict[str, list[float]] = field(default_factory=dict)


class MissionSimulator:
    def __init__(self, hw_path: Path = HW_CFG_PATH):
        self.hw = json.loads(hw_path.read_text())
        self.lib = _load_bridge()
        b = self.hw["body"]
        c = self.hw["cam"]
        t = self.hw["thrust"]
        self.mass = float(b["mass"])
        self.max_thrust = float(b["max_thrust"])
        self.tau_thrust = float(b["tau_thrust"])
        self.tau_rate = float(b["tau_rate"])
        self.max_rate = float(b["max_rate"])
        self.drag_c1 = float(b["drag_c1"])
        self.drag_c2 = float(b["drag_c2"])
        self.half_box = float(b["collision_box_side"]) * 0.5
        self.half_thick = float(b["thickness"]) * 0.5
        self.dt_ctrl = float(b["dt_ctrl"])
        self.n_sub = 12  # ~840 Hz substeps matching real BF ~800-1000 Hz accUpdate()!

        self.cam_w = int(c["width"])
        self.cam_h = int(c["height"])
        self.cam_fx = float(c["fx"])
        self.cam_fy = float(c["fy"])
        self.cam_cx = float(c["cx"])
        self.cam_cy = float(c["cy"])
        self.cam_dist = [float(x) for x in c["distortion"]]
        self.cam_off = np.array([float(c["offset_x"]), 0.0, float(c["offset_z"])], dtype=np.float64)
        self.target_w = float(c["target_width"])
        self.target_h = float(c["target_height"])
        self.lamp_len = float(c["lamp_length"])
        tilt = math.radians(float(c["tilt_deg"]))
        ct, st = math.cos(tilt), math.sin(tilt)
        self.R_bc = np.array([
            [0.0, st, ct],
            [-1.0, 0.0, 0.0],
            [0.0, -ct, st],
        ], dtype=np.float64)

        self.ref_v = float(t["reference_voltage"])
        self.lo_u = float(t["local_u_min"])
        self.hi_u = float(t["local_u_max"])
        self.plant_c1 = float(t["plant_c1"])
        self.plant_c2 = float(t["plant_c2"])
        self.tail_T = float(t["tail_full_thrust"])

    def _rc_throttle_to_thrust(self, rc_us: int, voltage: float, thrust_scale: float) -> float:
        u = float(np.clip((rc_us - 1000.0) / 1000.0, 0.0, 1.0))
        f_lo = self.plant_c1 * self.lo_u + self.plant_c2 * self.lo_u * self.lo_u
        f_hi = self.plant_c1 * self.hi_u + self.plant_c2 * self.hi_u * self.hi_u
        if u < self.lo_u:
            f_ref = u * (f_lo / self.lo_u)
        elif u > self.hi_u:
            f_ref = f_hi + (u - self.hi_u) * ((self.tail_T - f_hi) / (1.0 - self.hi_u))
        else:
            f_ref = self.plant_c1 * u + self.plant_c2 * u * u
        return float(f_ref * (voltage / self.ref_v) ** 2 * thrust_scale)

    def _distort(self, x: float, y: float) -> tuple[float, float]:
        k1, k2, p1, p2, k3 = self.cam_dist
        r2 = x * x + y * y
        rad = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
        xd = x * rad + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
        yd = y * rad + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
        return self.cam_fx * xd + self.cam_cx, self.cam_fy * yd + self.cam_cy

    def _project_point(self, p_b: np.ndarray, R_bw: np.ndarray, pt_w: np.ndarray) -> tuple[float, float, float, float, float]:
        xb = R_bw.T @ (pt_w - p_b) - self.cam_off
        xc = self.R_bc.T @ xb
        z = float(xc[2])
        if z <= 0.05:
            return -1e6, -1e6, -1e6, -1e6, z
        x = float(xc[0]) / z
        y = float(xc[1]) / z
        u = self.cam_fx * x + self.cam_cx
        v = self.cam_fy * y + self.cam_cy
        us, vs = self._distort(x, y)
        return u, v, us, vs, z

    def _observe_camera(self, p_b: np.ndarray, R_bw: np.ndarray, w_b: np.ndarray,
                        target_p: np.ndarray, target_n: np.ndarray, target_lat: np.ndarray,
                        rng: np.random.Generator, cfg: ScenarioConfig) -> tuple[int, float, float, float, float]:
        cam_w = p_b + R_bw @ self.cam_off
        # Camera must be in front of the front-facing board (along target_n)
        signed_front = float(np.dot(cam_w - target_p, target_n))
        if signed_front <= 0.04:
            return 0, 0.0, 0.0, 30.0, 0.0

        hw = self.target_w * 0.5
        hl = self.lamp_len * 0.5
        up = np.array([0.0, 0.0, 1.0])
        lamp_pts = [
            target_p - hw * target_lat + hl * up,
            target_p - hw * target_lat - hl * up,
            target_p + hw * target_lat - hl * up,
            target_p + hw * target_lat + hl * up,
        ]
        u_list, v_list = [], []
        for pt in lamp_pts:
            u, v, us, vs, z = self._project_point(p_b, R_bw, pt)
            if z < 0.22 or us < 4 or us > self.cam_w - 4 or vs < 4 or vs > self.cam_h - 4:
                return 0, 0.0, 0.0, 30.0, 0.0
            u_list.append(u); v_list.append(v)

        # Motion blur dropout at high angular rate
        blur_prob = cfg.cam_dropout_prob + (0.08 if float(np.linalg.norm(w_b)) > 2.0 else 0.0)
        if cfg.cam_noise and rng.random() < blur_prob:
            return 0, 0.0, 0.0, 30.0, 0.0

        uc, vc, usc, vsc, zc = self._project_point(p_b, R_bw, target_p)
        if zc < 0.22 or usc < 4 or usc > self.cam_w - 4 or vsc < 4 or vsc > self.cam_h - 4:
            return 0, 0.0, 0.0, 30.0, 0.0

        if cfg.cam_noise:
            uc += float(rng.normal(0.0, 1.4))
            vc += float(rng.normal(0.0, 1.4))
            for i in range(4):
                u_list[i] += float(rng.normal(0.0, 1.4))
                v_list[i] += float(rng.normal(0.0, 1.4))

        l0 = math.hypot((u_list[0] - u_list[1]) / self.cam_fx, (v_list[0] - v_list[1]) / self.cam_fy)
        l1 = math.hypot((u_list[2] - u_list[3]) / self.cam_fx, (v_list[2] - v_list[3]) / self.cam_fy)
        lamp_px = 0.5 * (math.hypot(u_list[0] - u_list[1], v_list[0] - v_list[1]) +
                         math.hypot(u_list[2] - u_list[3], v_list[2] - v_list[3]))
        # P1-3: Real vision.c:244 rejects lamps > 145 px (~0.34 m from body COM)!
        max_lamp_px = 145.0 if cfg.real_vision_145px else 320.0
        if lamp_px < 4.0 or lamp_px > max_lamp_px:
            return 0, 0.0, 0.0, 30.0, 0.0

        nx = (uc - self.cam_cx) / self.cam_fx
        ny = (vc - self.cam_cy) / self.cam_fy
        # Beyond ~2.4 m, real vision.c falls back to VISION_POINT_PAIR (board width foreshortens with angle!)
        if cfg.real_vision_145px and zc > 2.4:
            span_u = abs(0.5 * (u_list[2] + u_list[3]) - 0.5 * (u_list[0] + u_list[1])) / self.cam_fx
            z_est = (self.target_w / max(1e-4, span_u)) * math.sqrt(1.0 + nx * nx + ny * ny)
        else:
            mean_l = max(1e-5, 0.5 * (l0 + l1))
            z_est = (self.lamp_len / mean_l) * math.sqrt(1.0 + nx * nx + ny * ny)
        z_est = float(np.clip(z_est, 0.15, 25.0))
        uv_x = nx / 0.8540813798
        uv_y = -ny / 0.4804207761
        return 1, uv_x, uv_y, z_est, lamp_px

    def run(self, cfg: ScenarioConfig) -> SimResult:
        rng = np.random.default_rng(cfg.seed)
        handle = self.lib.mission_sim_create(
            cfg.approach_speed_m_s, cfg.low_battery_volts, 2.00, 3
        )
        assert handle, "mission_sim_create failed"
        try:
            return self._run_loop(handle, cfg, rng)
        finally:
            self.lib.mission_sim_destroy(handle)

    def _run_loop(self, handle, cfg: ScenarioConfig, rng: np.random.Generator) -> SimResult:
        p = np.array(cfg.init_pos, dtype=np.float64)
        v = np.zeros(3, dtype=np.float64)
        q = euler_to_quat(*cfg.init_euler_deg)
        w = np.zeros(3, dtype=np.float64)
        T = 0.0

        target_p = np.array(cfg.target_pos, dtype=np.float64)
        ty = math.radians(cfg.target_yaw_deg)
        # Normal points generally toward -X (rotated by target_yaw_deg around Z)
        target_n = np.array([-math.cos(ty), -math.sin(ty), 0.0], dtype=np.float64)
        target_lat = np.array([-math.sin(ty), math.cos(ty), 0.0], dtype=np.float64)

        mass_true = self.mass * cfg.mass_scale
        drag_c1_true = self.drag_c1 * cfg.drag_scale
        drag_c2_true = self.drag_c2 * cfg.drag_scale
        wind_w = np.array([cfg.wind_xy[0], cfg.wind_xy[1], 0.0], dtype=np.float64)

        delay_frames = 4
        cmd_queue: list[tuple[float, np.ndarray, int, int, int]] = [
            (0.0, np.zeros(3), 0, 1500, 1500) for _ in range(delay_frames)
        ]

        # Exact Betaflight 2026.6.2 armingDisableFlags state machine (mirrors patched core.c!)
        human_arm = 1
        human_override = 1
        bf_flags = 0
        R0 = quat_to_R(q)
        if R0[2, 2] <= 0.70:
            bf_flags |= BF_FLAG_ANGLE
        fc_armed = 1 if bf_flags == 0 else 0
        fc_crashflip = 0
        fc_dwell_until_ms = 0
        fc_requested_mode = 0
        last_rc_throttle = 1000
        next_0x2f31_ms = 0

        # Mahony AHRS post-crash error state (mirrors BF imu.c 250 ms quiet + 500 ms reset)
        ahrs_err_roll = 0.0
        ahrs_err_pitch = 0.0
        ahrs_quiet_since_ms: int | None = None

        # Battery model (nonlinear 1S LiPo + dynamic R_int sag + real MSP polling cadence)
        v_oc = cfg.init_voltage
        v_meas = v_oc
        v_reported = v_oc
        next_bat_poll_ms = 0

        # 1 kHz pre-LPF PT1 accelerometer filter + 120 ms latched peaks (mirrors patched imu.c!)
        acc_pt1_g = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        impact_peak_g = 0.0
        impact_peak_ms = -1000
        fwd_decel_peak_g = 0.0
        fwd_decel_peak_ms = -1000

        # MTF02P 49 Hz schedule + jitter + 37 ms delayed flow buffer
        next_mtf_ms = 0
        flow_history: list[tuple[float, float, float]] = []

        n_steps = int(cfg.duration_s / self.dt_ctrl)
        h = self.dt_ctrl / self.n_sub
        g_world = np.array([0.0, 0.0, -9.81], dtype=np.float64)

        impacts: list[dict[str, Any]] = []
        states_visited: list[str] = []
        miss_gust_applied = False
        severe_crash_applied = False
        yaw_spin_applied = False
        crash_tumble_until_ms = -1
        cooldown_hit_ms = -1000
        retreat_rehits = 0
        wall_hits = 0
        prev_ctrl_impacts = 0
        false_impacts = 0
        last_phys_hit_ms = -10000
        out = MissionSimStepOut()

        trace: dict[str, list[float]] = {
            "t": [], "x": [], "y": [], "z": [], "speed": [],
            "roll": [], "pitch": [], "yaw": [], "state": [],
            "voltage": [], "impact_g": [], "vis": [],
        }

        for step in range(n_steps):
            t_s = step * self.dt_ctrl
            now_ms = int(round(t_s * 1000.0))

            if cfg.human_cut_override_at_s is not None and t_s >= cfg.human_cut_override_at_s:
                human_override = 0
            cam_stalled = cfg.camera_stall_at_s is not None and t_s >= cfg.camera_stall_at_s

            # 1. Exact Betaflight 2026.6.2 arming & patched companion interlock state machine
            R = quat_to_R(q)
            roll_true, pitch_true, yaw_deg = R_to_euler_deg(R)
            # Apply Mahony AHRS post-crash estimation error + persistent trim bias
            roll_meas = roll_true + ahrs_err_roll
            pitch_meas = pitch_true + ahrs_err_pitch
            cos_tilt_true = float(R[2, 2])
            upright = cos_tilt_true >= 0.82

            # Mahony AHRS convergence when disarmed & quiet (<15 deg/s = 0.262 rad/s)
            if not fc_armed and float(np.linalg.norm(w)) < 0.262:
                if ahrs_quiet_since_ms is None:
                    ahrs_quiet_since_ms = now_ms
                elif now_ms - ahrs_quiet_since_ms >= 250:
                    decay = math.exp(-self.dt_ctrl / 0.14)
                    ahrs_err_roll *= decay
                    ahrs_err_pitch *= decay
            else:
                ahrs_quiet_since_ms = None
                if fc_armed and cos_tilt_true > 0.7:
                    ahrs_err_roll *= math.exp(-self.dt_ctrl / 1.5)
                    ahrs_err_pitch *= math.exp(-self.dt_ctrl / 1.5)

            interlock_ok = 1 if (human_arm and human_override) else 0
            if not interlock_ok:
                fc_requested_mode = 0
                if fc_crashflip:
                    fc_crashflip = 0
                    fc_armed = 0
                if not human_arm:
                    bf_flags &= ~(BF_FLAG_ARM_SWITCH | BF_FLAG_CRASH_DETECTED | BF_FLAG_CRASHFLIP)
                    fc_armed = 0
            else:
                # Mirror patched core.c updateArmingStatus() + tryArm() faithfully
                if fc_armed:
                    if fc_requested_mode == 2 or (fc_requested_mode == 1 and not fc_crashflip):
                        fc_armed = 0
                        fc_crashflip = 0
                        fc_dwell_until_ms = now_ms + 150
                    elif fc_crashflip and fc_requested_mode != 1:
                        fc_armed = 0
                        fc_crashflip = 0
                        fc_dwell_until_ms = now_ms + 150
                else:
                    if not upright and fc_requested_mode != 1:
                        bf_flags |= BF_FLAG_ANGLE
                    else:
                        bf_flags &= ~BF_FLAG_ANGLE
                    if last_rc_throttle > 1050:
                        bf_flags |= BF_FLAG_THROTTLE
                    else:
                        bf_flags &= ~BF_FLAG_THROTTLE
                    if fc_dwell_until_ms == 0 and (bf_flags & (BF_FLAG_CRASHFLIP | BF_FLAG_CRASH_DETECTED)):
                        fc_dwell_until_ms = now_ms + 150
                    if fc_dwell_until_ms != 0 and now_ms >= fc_dwell_until_ms:
                        bf_flags &= ~(BF_FLAG_CRASHFLIP | BF_FLAG_CRASH_DETECTED)
                    recoverable_mask = (BF_FLAG_ARM_SWITCH | BF_FLAG_ANGLE | BF_FLAG_THROTTLE |
                                        BF_FLAG_CRASHFLIP | BF_FLAG_CRASH_DETECTED)
                    clear_mask = (BF_FLAG_ARM_SWITCH | BF_FLAG_CRASHFLIP | BF_FLAG_CRASH_DETECTED)
                    ignore_companion = (bf_flags & ~recoverable_mask) == 0
                    if fc_requested_mode != 2 and (fc_dwell_until_ms == 0 or now_ms >= fc_dwell_until_ms) and (bf_flags & ~clear_mask) == 0:
                        bf_flags &= ~BF_FLAG_ARM_SWITCH
                    if bf_flags != 0 and not ignore_companion:
                        bf_flags |= BF_FLAG_ARM_SWITCH
                    # tryArm()
                    if fc_requested_mode != 2 and (fc_dwell_until_ms == 0 or now_ms >= fc_dwell_until_ms) and bf_flags == 0:
                        fc_crashflip = 1 if fc_requested_mode == 1 else 0
                        fc_armed = 1
                        fc_dwell_until_ms = 0

            # 2. Sensor measurements
            if cam_stalled:
                vis_valid, vis_u, vis_v, vis_range, vis_lamp_px = 0, 0.0, 0.0, 30.0, 0.0
                vis_new_frame = 0
            else:
                vis_valid, vis_u, vis_v, vis_range, vis_lamp_px = self._observe_camera(
                    p, R, w, target_p, target_n, target_lat, rng, cfg
                )
                vis_new_frame = 1

            # MTF02P @ ~49 Hz with +-4 ms UART jitter + 4 counts/deg quantization + ceiling ToF when inverted
            range_new = 0
            flow_new = 0
            range_mm = 0
            range_q = 0
            flow_rx = 0.0
            flow_ry = 0.0
            flow_q = 0
            if now_ms >= next_mtf_ms:
                next_mtf_ms = now_ms + 20 + int(rng.integers(-3, 4))
                if cfg.tof_dead_from_start:
                    range_mm = 0
                    range_q = 0
                    range_new = 1
                elif cos_tilt_true > 0.35:
                    if cfg.tof_dropout_below_m > 0.0 and p[2] < cfg.tof_dropout_below_m:
                        range_mm = 0
                        range_q = 0
                        range_new = 1
                    else:
                        true_slant = max(0.025, p[2] / max(0.35, cos_tilt_true))
                        range_mm = int(round((true_slant + float(rng.normal(0.0, 0.005))) * 1000.0))
                        range_mm = max(15, min(6000, range_mm))
                        range_q = 1
                        range_new = 1
                elif cos_tilt_true < -0.35:
                    # P1-5: Real inverted ToF points UP at the indoor ceiling!
                    ceil_slant = max(0.10, (cfg.ceiling_z_m - p[2]) / max(0.35, -cos_tilt_true))
                    range_mm = int(round(min(6000.0, ceil_slant * 1000.0)))
                    range_q = 1
                    range_new = 1

                if cos_tilt_true > 0.65 and p[2] >= 0.07 and range_q > 0:
                    if len(flow_history) >= 2:
                        fx_d, fy_d, _ = flow_history[-2]
                    else:
                        v_b_now = R.T @ v
                        clr = max(0.08, p[2])
                        fx_d = v_b_now[1] / clr + w[0]
                        fy_d = -v_b_now[0] / clr + w[1]
                    if cfg.mtf_quantize:
                        # Real MTF02P: 4 counts/deg over 20 ms -> 1 count = 0.218 rad/s!
                        q_step = math.radians(0.25) / 0.020
                        flow_rx = round((fx_d + float(rng.normal(0.0, 0.04))) / q_step) * q_step
                        flow_ry = round((fy_d + float(rng.normal(0.0, 0.04))) / q_step) * q_step
                    else:
                        flow_rx = float(fx_d + rng.normal(0.0, 0.04))
                        flow_ry = float(fy_d + rng.normal(0.0, 0.04))
                    flow_q = cfg.flow_quality
                    flow_new = 1

            # 40 Hz (25 ms) 0x2F31 mission telemetry polling + real battery poll cadence
            if now_ms >= next_bat_poll_ms:
                v_reported = v_meas
                next_bat_poll_ms = now_ms + max(14, cfg.battery_poll_ms)
            mission_telem_new = 0
            if now_ms >= next_0x2f31_ms:
                next_0x2f31_ms = now_ms + 25
                mission_telem_new = 1
            if now_ms - impact_peak_ms > 120:
                impact_peak_g = 0.0
            if now_ms - fwd_decel_peak_ms > 120:
                fwd_decel_peak_g = 0.0

            # 3. Call the ACTUAL compiled onboard C mission stack (alignment=8, 5-frame/160ms guard, real blocks)
            rc = self.lib.mission_sim_step(
                handle, now_ms,
                human_arm, human_override, fc_armed, fc_crashflip, interlock_ok, mission_telem_new,
                roll_meas, pitch_meas, yaw_deg,
                float(w[0]), float(w[1]), float(w[2]),
                float(acc_pt1_g[0]), float(acc_pt1_g[1]), float(acc_pt1_g[2]),
                float(impact_peak_g), float(fwd_decel_peak_g), float(v_reported),
                range_new, range_mm, range_q,
                flow_new, flow_rx, flow_ry, flow_q, 20,
                vis_valid, vis_new_frame, 1 if cam_stalled else 0,
                vis_u, vis_v, vis_range, vis_lamp_px,
                ctypes.byref(out),
            )
            assert rc == 0, f"mission_sim_step error at t={t_s:.2f}s"

            if out.impact_count > prev_ctrl_impacts:
                if now_ms - last_phys_hit_ms > 350:
                    false_impacts += (out.impact_count - prev_ctrl_impacts)
                prev_ctrl_impacts = out.impact_count

            st_name = STATE_NAMES.get(out.state, f"STATE_{out.state}")
            if not states_visited or states_visited[-1] != st_name:
                states_visited.append(st_name)
            if mission_telem_new:
                fc_requested_mode = out.fc_mode

            if cfg.force_miss_on_first_ram and not miss_gust_applied and out.state == 4:
                v[1] += 1.45
                miss_gust_applied = True

            if out.rc_valid and fc_armed:
                last_rc_throttle = int(out.semantic_rc[3])
                if out.use_raw_sticks:
                    T_cmd = 0.0
                    w_cmd = np.zeros(3)
                    raw_roll = int(out.semantic_rc[0])
                    raw_pitch = int(out.semantic_rc[1])
                else:
                    T_cmd = self._rc_throttle_to_thrust(int(out.semantic_rc[3]), v_meas, cfg.thrust_scale)
                    w_cmd = np.array([
                        out.applied_action[1] * self.max_rate,
                        out.applied_action[2] * self.max_rate,
                        out.applied_action[3] * self.max_rate,
                    ], dtype=np.float64)
                    raw_roll = 1500
                    raw_pitch = 1500
            else:
                last_rc_throttle = 1000
                T_cmd = 0.0
                w_cmd = np.zeros(3)
                raw_roll = 1500
                raw_pitch = 1500

            cmd_queue.append((T_cmd, w_cmd, fc_crashflip, raw_roll, raw_pitch))
            T_exec, w_exec, flip_exec, flip_roll_rc, flip_pitch_rc = cmd_queue.pop(0)

            # Persistent v11-style trim bias torque/accel expressed as small body tilt offset
            bias_a_b = np.array([
                9.81 * math.sin(math.radians(cfg.pitch_bias_deg)),
                -9.81 * math.sin(math.radians(cfg.roll_bias_deg)),
                0.0,
            ], dtype=np.float64)

            # 4. High-rate ~840 Hz physics + pre-LPF 1 kHz IMU substeps
            k_T = min(1.0, h / self.tau_thrust)
            k_w = min(1.0, h / self.tau_rate)
            for _ in range(self.n_sub):
                R = quat_to_R(q)
                on_ground = p[2] <= self.half_thick + 0.004

                if not fc_armed or now_ms < crash_tumble_until_ms:
                    T = T + (0.0 - T) * k_T
                    if on_ground:
                        g_b = R.T @ np.array([0.0, 0.0, -1.0])
                        sign_z = 1.0 if R[2, 2] >= 0.0 else -1.0
                        w_settle = np.array([6.0 * sign_z * g_b[1], -6.0 * sign_z * g_b[0], 0.0])
                        w = w + (w_settle - 8.0 * w) * h
                    else:
                        w = w * (1.0 - 1.0 * h)
                elif flip_exec:
                    # P0-8: Realistic high-inertia 110 g CrashFlip (default crashflip_rate=0 -> NO attenuator!)
                    T = 0.0
                    dr = (flip_roll_rc - 1500.0) / 500.0
                    dp = (flip_pitch_rc - 1500.0) / 500.0
                    if on_ground and (abs(dr) > 0.15 or abs(dp) > 0.15):
                        if cfg.turtle_crashflip_rate > 0.0:
                            atten = max(0.0, min(1.0, (0.5 - R[2, 2]) / 0.5))
                        else:
                            atten = 1.0  # Real BF default crashflip_rate=0!
                        alpha = np.array([cfg.turtle_alpha_rad_s2 * dr * atten,
                                          cfg.turtle_alpha_rad_s2 * dp * atten, 0.0])
                        w = w + (alpha - 2.5 * w) * h
                        if R[2, 2] < 0.35:
                            v[2] += 1.5 * abs(dr + dp) * h
                    else:
                        w = w * (1.0 - 5.0 * h)
                else:
                    T = T + (T_exec - T) * k_T
                    if on_ground and T < mass_true * 9.81 * 0.78:
                        w = w + (0.0 - w) * min(1.0, 10.0 * h)
                    else:
                        w = w + (w_exec - w) * k_w

                # Ground effect boost (+12% below 0.20 m)
                ge = 1.0 + 0.12 * max(0.0, 1.0 - p[2] / 0.20)
                v_rel_w = v - wind_w
                v_b = R.T @ v_rel_w
                a_drag_b = -(drag_c1_true * v_b + drag_c2_true * np.abs(v_b) * v_b)
                a_thrust_w = (R @ np.array([0.0, 0.0, T * ge])) / mass_true
                a_world = g_world + a_thrust_w + (R @ (a_drag_b + bias_a_b))

                p_prev = p.copy()
                v_prev = v.copy()
                p = p + v * h + 0.5 * a_world * h * h
                v = v + a_world * h
                q = quat_mul(q, quat_exp(w, h))
                q /= np.linalg.norm(q)

                # Hard target rigid-body board collision (supports angled target_yaw_deg!)
                d_prev = float(np.dot(p_prev - target_p, target_n))
                d_now = float(np.dot(p - target_p, target_n))
                lat_err = float(np.dot(p - target_p, target_lat))
                z_err = float(p[2] - target_p[2])
                v_into = float(-np.dot(v, target_n))
                in_board = (abs(lat_err) <= (self.target_w * 0.5 + self.half_box) and
                            abs(z_err) <= (self.target_h * 0.5 + self.half_thick))
                if (d_prev > self.half_box >= d_now) and in_board and v_into > 0.20:
                    v_imp_speed = float(np.linalg.norm(v))
                    restitution = float(rng.uniform(0.30, 0.42))
                    v_before_hit = v.copy()
                    p = p + (self.half_box + 0.003 - d_now) * target_n
                    v = v + (1.0 + restitution) * v_into * target_n
                    v = v + np.array([0.0, float(rng.normal(0.0, 0.12)), float(rng.normal(0.0, 0.12))])

                    if cfg.force_severe_crash_on_hit and not severe_crash_applied and (len(impacts) + 1) == cfg.force_severe_crash_on_hit:
                        q = euler_to_quat(165.0, -15.0, yaw_deg)
                        w = np.array([4.0, -2.0, 1.0], dtype=np.float64)
                        v = 0.8 * target_n + np.array([0.0, 0.0, -2.6])
                        T = 0.0
                        crash_tumble_until_ms = now_ms + 550
                        bf_flags |= BF_FLAG_CRASH_DETECTED
                        ahrs_err_roll = cfg.ahrs_post_crash_err_deg
                        ahrs_err_pitch = -0.7 * cfg.ahrs_post_crash_err_deg
                        severe_crash_applied = True
                    else:
                        w[0] += float(np.clip(lat_err * 22.0 + rng.normal(0.0, 1.8), -5.0, 5.0))
                        w[1] += float(np.clip(-z_err * 24.0 - 2.2 + rng.normal(0.0, 1.5), -6.5, 4.5))
                        w[2] += float(rng.normal(0.0, 1.2))
                        if cfg.yaw_spin_on_hit_deg != 0.0 and not yaw_spin_applied:
                            q = quat_mul(euler_to_quat(0.0, 0.0, cfg.yaw_spin_on_hit_deg), q)
                            q /= np.linalg.norm(q)
                            yaw_spin_applied = True

                    # Physical impact impulse passed through real pre-LPF PT1 + BMI270 +-16 g clip!
                    a_imp_w = (v - v_before_hit) / 0.015
                    a_imp_b_g = np.clip((R.T @ a_imp_w) / 9.81, -16.0, 16.0)
                    acc_pt1_g = acc_pt1_g + 0.35 * (a_imp_b_g - acc_pt1_g)
                    lin_b = acc_pt1_g - R[2, :]
                    lin_mag = float(np.linalg.norm(lin_b))
                    fwd_dec = max(0.0, float(-lin_b[0]))
                    if lin_mag >= impact_peak_g or now_ms - impact_peak_ms > 120:
                        impact_peak_g = lin_mag
                        impact_peak_ms = now_ms
                    if fwd_dec >= fwd_decel_peak_g or now_ms - fwd_decel_peak_ms > 120:
                        fwd_decel_peak_g = fwd_dec
                        fwd_decel_peak_ms = now_ms

                    last_phys_hit_ms = now_ms
                    if out.state == 7:  # MISSION_RETREAT
                        retreat_rehits += 1
                    elif now_ms - cooldown_hit_ms > 400:
                        impacts.append({
                            "t_s": round(t_s, 3),
                            "speed_m_s": round(v_imp_speed, 3),
                            "ey_m": round(lat_err, 4),
                            "ez_m": round(z_err, 4),
                            "radial_err_m": round(math.hypot(lat_err, z_err), 4),
                            "impact_g": round(lin_mag, 2),
                            "fwd_decel_g": round(fwd_dec, 2),
                            "state": st_name,
                        })
                        cooldown_hit_ms = now_ms

                # Indoor room boundary walls
                if cfg.room_x_min is not None and p[0] < cfg.room_x_min + self.half_box:
                    p[0] = cfg.room_x_min + self.half_box
                    if v[0] < -0.15:
                        wall_hits += 1
                    v[0] = max(0.0, -0.2 * v[0])
                if cfg.room_y_lim is not None and abs(p[1]) > cfg.room_y_lim - self.half_box:
                    s_y = 1.0 if p[1] > 0 else -1.0
                    p[1] = s_y * (cfg.room_y_lim - self.half_box)
                    if s_y * v[1] > 0.15:
                        wall_hits += 1
                    v[1] = -0.2 * v[1]

                # Ground plane contact
                if p[2] < self.half_thick:
                    if v[2] < -0.6:
                        ahrs_err_roll += float(rng.normal(0.0, 4.0))
                    p[2] = self.half_thick
                    if v[2] < 0.0:
                        v[2] = -0.15 * v[2] if abs(v[2]) > 0.6 else 0.0
                    v[0] *= max(0.0, 1.0 - 14.0 * h)
                    v[1] *= max(0.0, 1.0 - 14.0 * h)

                # Pre-LPF ~840 Hz IMU sample with prop vibration noise & BMI270 +-16 g clip
                a_spec_w = (v - v_prev) / h - g_world
                raw_acc_b_g = (R.T @ a_spec_w) / 9.81
                if fc_armed and cfg.prop_vib_g > 0.0:
                    vib_scale = cfg.prop_vib_g * (0.4 + 0.6 * min(1.0, T / max(0.2, self.mass * 9.81)))
                    # Whoop vibration is primarily along Z (rotor thrust axis) and minor X/Y
                    raw_acc_b_g = raw_acc_b_g + np.array([
                        rng.normal(0.0, 0.35 * vib_scale),
                        rng.normal(0.0, 0.35 * vib_scale),
                        rng.normal(0.0, 1.00 * vib_scale),
                    ])
                raw_acc_b_g = np.clip(raw_acc_b_g, -16.0, 16.0)
                acc_pt1_g = acc_pt1_g + 0.35 * (raw_acc_b_g - acc_pt1_g)
                lin_b = acc_pt1_g - R[2, :]
                lin_mag = float(np.linalg.norm(lin_b))
                fwd_dec = max(0.0, float(-lin_b[0]))
                if lin_mag >= impact_peak_g or now_ms - impact_peak_ms > 120:
                    impact_peak_g = lin_mag
                    impact_peak_ms = now_ms
                if fwd_dec >= fwd_decel_peak_g or now_ms - fwd_decel_peak_ms > 120:
                    fwd_decel_peak_g = fwd_dec
                    fwd_decel_peak_ms = now_ms

            R_end = quat_to_R(q)
            v_b_end = R_end.T @ v
            clr_end = max(0.08, p[2])
            flow_history.append((v_b_end[1] / clr_end + w[0], -v_b_end[0] / clr_end + w[1], t_s))
            if len(flow_history) > 8:
                flow_history.pop(0)

            # Nonlinear 1S LiPo discharge + dynamic voltage sag (can drop below 2.5 V on severe knee!)
            power_factor = (T / (self.mass * 9.81)) ** 1.4 if fc_armed else 0.08
            knee_mult = 1.8 if v_oc < 3.35 else 1.0
            v_oc = max(2.65, v_oc - cfg.discharge_rate_v_per_s * knee_mult * (0.25 + 0.75 * power_factor) * self.dt_ctrl)
            sag = 0.15 * (T / self.max_thrust) * (1.0 + 0.9 * (T / self.max_thrust))
            if cfg.voltage_sag_spike_at_s is not None and cfg.voltage_sag_spike_at_s <= t_s <= cfg.voltage_sag_spike_at_s + 0.45:
                sag += 0.55
            v_meas = max(2.35, v_oc - sag)

            if step % 3 == 0:
                trace["t"].append(round(t_s, 3))
                trace["x"].append(round(float(p[0]), 4))
                trace["y"].append(round(float(p[1]), 4))
                trace["z"].append(round(float(p[2]), 4))
                trace["speed"].append(round(float(np.linalg.norm(v)), 3))
                trace["roll"].append(round(roll_true, 2))
                trace["pitch"].append(round(pitch_true, 2))
                trace["yaw"].append(round(yaw_deg, 2))
                trace["state"].append(int(out.state))
                trace["voltage"].append(round(v_meas, 3))
                trace["impact_g"].append(round(float(fwd_decel_peak_g), 2))
                trace["vis"].append(int(vis_valid))

            if out.state == 13 and now_ms > 2000:
                break

        final_state = STATE_NAMES.get(out.state, f"STATE_{out.state}")
        return SimResult(
            scenario=cfg.name,
            passed=True,
            summary="",
            impacts=impacts,
            ctrl_impacts=int(out.impact_count),
            false_impacts=false_impacts,
            retreat_rehits=retreat_rehits,
            wall_hits=wall_hits,
            misses=int(out.miss_count),
            turtle_flips=int(out.total_turtle_flips),
            states_visited=states_visited,
            landed_low_battery=(out.state == 13 and bool(out.low_battery_latched)),
            landed_done=(out.state == 13),
            final_state=final_state,
            final_voltage=round(v_meas, 3),
            final_z=round(float(p[2]), 3),
            trace=trace,
        )
