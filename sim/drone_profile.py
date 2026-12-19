"""Configurable drone hardware profile, 1S/NS LiPo battery model, and mounting/domain randomization.

Loads `cfg/drone-sim-profile.json` (or any custom profile path) and samples a
per-episode `SampledDroneHardware` instance containing concrete physical,
electrical, sensor, and mounting parameters (with optional domain randomization).
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PROFILE_PATH = ROOT / "cfg" / "drone-sim-profile.json"


def _euler_zyx_R(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Intrinsic ZYX rotation matrix (roll about X, pitch about Y, yaw about Z)."""
    cr, sr = math.cos(math.radians(roll_deg)), math.sin(math.radians(roll_deg))
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return Rz @ Ry @ Rx


def camera_mount_R_bc(
    tilt_up_deg: float,
    roll_deg: float = 0.0,
    yaw_deg: float = 0.0,
    sensor_roll_deg: float = 0.0,
) -> np.ndarray:
    """Camera->Body rotation matrix with arbitrary mounting tilt, roll, yaw, and sensor optical roll.

    Body frame is FLU (+X fwd, +Y left, +Z up).
    Camera frame is OpenCV (+X right, +Y down, +Z optical axis).
    At (tilt=0, roll=0, yaw=0, sensor_roll=0), camera +Z = body +X, camera +X = body -Y, camera +Y = body -Z.
    `sensor_roll_deg` (e.g. 180 deg on V2 upside-down camera) rotates about camera +Z (optical axis)
    so the +14 deg upward tilt is preserved while raw image X/Y are flipped 180 deg.
    """
    a = math.radians(tilt_up_deg)
    c, s = math.cos(a), math.sin(a)
    R_nom = np.array([
        [0.0, s, c],
        [-1.0, 0.0, 0.0],
        [0.0, -c, s],
    ], dtype=np.float64)
    if abs(sensor_roll_deg) >= 1e-9:
        sr_rad = math.radians(sensor_roll_deg)
        cs, ss = math.cos(sr_rad), math.sin(sr_rad)
        R_sens = np.array([
            [cs, -ss, 0.0],
            [ss, cs, 0.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        R_nom = R_nom @ R_sens
    if abs(roll_deg) < 1e-9 and abs(yaw_deg) < 1e-9:
        return R_nom
    # Mounting roll (about body X / optical roll) and yaw (about body Z)
    R_err = _euler_zyx_R(roll_deg, 0.0, yaw_deg)
    return R_err @ R_nom


class LiPoBatteryModel:
    """Physics-based 1S/NS Coulomb-counting LiPo/LiHV model calibrated to 1S 550mAh real logs.

    Captures:
      - Nonlinear SoC -> OCV discharge curve (steep drop below 20% SoC)
      - Throttle-dependent propulsion current + avionics quiescent load (RV1103 + SC3336 + MTF02P)
      - SoC-dependent internal resistance R_int(SoC) + electrochemical polarization RC voltage drop
      - Instantaneous voltage sag under burst throttle & recovery on idle/landing
    """

    def __init__(
        self,
        cells: int,
        capacity_mah: float,
        start_soc: float,
        idle_current_a: float,
        hover_power_w: float,
        hover_thrust_ref_n: float,
        max_current_a: float,
        r_int_nominal_ohm: float,
        r_int_low_soc_extra_ohm: float,
        polarization_ohm: float,
        polarization_tau_s: float,
        sag_filter_tau_s: float,
        hard_cutoff_v: float,
        ocv_curve_per_cell: list[list[float]],
    ) -> None:
        self.cells = max(1, int(cells))
        self.capacity_mah = max(50.0, float(capacity_mah))
        self.capacity_as = self.capacity_mah * 3.6  # 1 mAh = 3.6 As (Coulombs)
        self.soc = float(np.clip(start_soc, 0.0, 1.0))
        self.used_mah = (1.0 - self.soc) * self.capacity_mah
        self.idle_current_a = float(idle_current_a)
        self.hover_power_w = max(1.0, float(hover_power_w))
        self.hover_thrust_ref_n = max(0.1, float(hover_thrust_ref_n))
        self.max_current_a = max(5.0, float(max_current_a))
        self.r_int_nominal_ohm = float(r_int_nominal_ohm)
        self.r_int_low_soc_extra_ohm = float(r_int_low_soc_extra_ohm)
        self.polarization_ohm = float(polarization_ohm)
        self.polarization_tau_s = max(0.2, float(polarization_tau_s))
        self.sag_filter_tau_s = max(0.02, float(sag_filter_tau_s))
        self.hard_cutoff_v = float(hard_cutoff_v)

        pts = sorted(ocv_curve_per_cell, key=lambda x: x[0])
        self._soc_pts = np.array([p[0] for p in pts], dtype=np.float64)
        self._ocv_pts = np.array([p[1] for p in pts], dtype=np.float64)

        self.v_pol = 0.0
        self.current_a = self.idle_current_a
        self.power_w = self.idle_current_a * self.ocv_at_soc(self.soc)
        self.v_oc = self.ocv_at_soc(self.soc)
        self.v_terminal = max(self.hard_cutoff_v, self.v_oc - self.current_a * self.r_int_at_soc(self.soc))
        self.v_filtered = self.v_terminal

    def ocv_at_soc(self, soc: float) -> float:
        s = float(np.clip(soc, 0.0, 1.0))
        cell_v = float(np.interp(s, self._soc_pts, self._ocv_pts))
        return cell_v * self.cells

    def r_int_at_soc(self, soc: float) -> float:
        s = float(np.clip(soc, 0.0, 1.0))
        # Internal resistance climbs sharply below 30% SoC (real 1S LiPo knee)
        low_factor = max(0.0, (0.30 - s) / 0.30) ** 1.5
        return (self.r_int_nominal_ohm + self.r_int_low_soc_extra_ohm * low_factor) * self.cells

    def step(self, dt: float, thrust_n: float, armed: bool) -> float:
        """Advance battery electrical state by dt seconds using momentum-theory power P ~ T^1.5."""
        self.v_oc = self.ocv_at_soc(self.soc)
        r_int = self.r_int_at_soc(self.soc)
        v_eff = max(self.hard_cutoff_v, self.v_oc - self.v_pol)

        if armed and thrust_n > 0.03:
            p_prop = self.hover_power_w * (max(0.0, float(thrust_n)) / self.hover_thrust_ref_n) ** 1.5
        else:
            p_prop = 0.0

        # Solve exact quadratic V^2 - (v_eff - I_idle*R)*V + P_prop*R = 0 for terminal voltage under load
        v_no_prop = max(self.hard_cutoff_v, v_eff - self.idle_current_a * r_int)
        disc = v_no_prop * v_no_prop - 4.0 * p_prop * r_int
        if disc >= 0.0:
            v_inst = 0.5 * (v_no_prop + math.sqrt(disc))
            i_prop = p_prop / max(self.hard_cutoff_v, v_inst)
        else:
            # Maximum power transfer reached (battery sagging into hard knee)
            v_inst = max(self.hard_cutoff_v, 0.5 * v_no_prop)
            i_prop = min(self.max_current_a, p_prop / max(self.hard_cutoff_v, v_inst))

        self.current_a = min(self.max_current_a, self.idle_current_a + i_prop)
        v_inst = max(self.hard_cutoff_v, v_eff - self.current_a * r_int)
        self.power_w = self.current_a * v_inst

        # Coulomb counting
        dq_as = self.current_a * dt
        self.soc = float(np.clip(self.soc - dq_as / self.capacity_as, 0.0, 1.0))
        self.used_mah = (1.0 - self.soc) * self.capacity_mah

        # Electrochemical polarization RC state (slow recovery after load release)
        a_pol = min(1.0, dt / self.polarization_tau_s)
        v_pol_target = self.current_a * self.polarization_ohm * self.cells
        self.v_pol += a_pol * (v_pol_target - self.v_pol)

        a_sag = min(1.0, dt / self.sag_filter_tau_s)
        self.v_terminal += a_sag * (v_inst - self.v_terminal)
        self.v_filtered = self.v_terminal
        return self.v_terminal

    def force_low_soc(self, target_soc: float = 0.06) -> None:
        self.soc = float(np.clip(target_soc, 0.0, 1.0))
        self.used_mah = (1.0 - self.soc) * self.capacity_mah
        self.v_oc = self.ocv_at_soc(self.soc)
        self.v_terminal = max(self.hard_cutoff_v, self.v_oc - self.current_a * self.r_int_at_soc(self.soc))

    def est_remaining_s(self) -> float:
        rem_as = self.soc * self.capacity_as
        i_eff = max(self.idle_current_a, self.current_a)
        return rem_as / i_eff


@dataclass
class SampledDroneHardware:
    """Concrete hardware + mounting realization for one simulation episode."""
    profile_name: str
    randomized: bool
    randomization_strength: float

    # Airframe & propulsion
    mass_kg: float
    wheelbase_m: float
    half_box_m: float
    half_thick_m: float
    cg_offset_m: np.ndarray
    drag_c1: float
    drag_c2: float
    ground_effect_gain: float
    ground_effect_height_m: float
    dt_ctrl_s: float
    physics_substeps: int

    max_thrust_n: float
    thrust_scale: float
    tau_thrust_s: float
    tau_rate_s: float
    max_rate_rad_s: float
    ref_v: float
    lo_u: float
    hi_u: float
    plant_c1: float
    plant_c2: float
    tail_full_thrust_n: float
    trim_roll_deg: float
    trim_pitch_deg: float
    turtle_alpha_rad_s2: float
    motor_idle: float
    motor_output_limit: float
    esc_desync_enabled: bool
    esc_desync_thresh: float
    esc_desync_hold_ms: float
    yaw_spin_recovery_enabled: bool
    impact_fwd_default_g: float

    # Battery parameters
    bat_cells: int
    bat_capacity_mah: float
    bat_start_soc: float
    bat_low_land_v: float
    bat_hard_cutoff_v: float
    bat_idle_current_a: float
    bat_hover_power_w: float
    bat_hover_thrust_ref_n: float
    bat_max_current_a: float
    bat_r_int_nominal_ohm: float
    bat_r_int_low_extra_ohm: float
    bat_pol_ohm: float
    bat_pol_tau_s: float
    bat_sag_tau_s: float
    bat_poll_ms: int
    bat_ocv_curve: list[list[float]]

    # Mounting extrinsics (realized with installation tolerances)
    cam_offset_m: np.ndarray
    cam_tilt_up_deg: float
    cam_sensor_roll_deg: float
    cam_roll_deg: float
    cam_yaw_deg: float
    cam_R_bc: np.ndarray

    mtf_offset_m: np.ndarray
    mtf_roll_deg: float
    mtf_pitch_deg: float
    mtf_yaw_deg: float
    mtf_calib_yaw_deg: float
    mtf_R_bm: np.ndarray
    mtf_scale_factor: float
    mtf_scale_x: float
    mtf_scale_y: float
    launch_yaw_err_deg: float

    imu_roll_deg: float
    imu_pitch_deg: float
    imu_yaw_deg: float
    imu_R_bi: np.ndarray
    imu_gyro_bias_rad_s: np.ndarray

    # Sensor noise & timing
    imu_delay_ms: float
    imu_gyro_delay_ms: float
    imu_jitter_ms: float
    imu_gyro_noise_rad_s: np.ndarray
    imu_prop_vib_g: float
    imu_prop_vib_xyz_scale: np.ndarray
    imu_accel_pt1_alpha: float
    imu_accel_clip_g: float
    imu_ahrs_post_crash_err_deg: float

    baro_enabled: bool
    baro_period_ms: float
    baro_noise_m: float
    baro_drift_m_s: float
    baro_hover_propwash_m: float
    baro_punch_suction_gain: float
    baro_ground_effect_offset_m: float
    baro_ground_effect_height_m: float

    cam_pipeline_delay_frames: int
    cam_noise_sigma: float
    cam_exposure_scale: float
    cam_bloom_gain: float
    cam_frame_drop_prob: float
    cam_burst_enter_prob: float
    cam_burst_min_ms: float
    cam_burst_max_ms: float
    cam_distractor_lights: bool
    cam_motion_blur_thresh: float

    mtf_period_ms: float
    mtf_jitter_ms: float
    mtf_flow_delay_ms: float
    mtf_flow_quantize: bool
    mtf_counts_per_deg: float
    mtf_flow_noise_rad_s: float
    mtf_flow_q_bright: int
    mtf_flow_q_shadow: int
    mtf_flow_dark_dropout_prob: float
    mtf_tof_noise_m: float
    mtf_tof_outlier_prob: float
    mtf_tof_min_m: float
    mtf_tof_max_m: float
    mtf_tof_dropout_below_m: float

    rc_direct_ctrl_enabled: bool
    rc_cmd_delay_frames: int
    rc_cmd_delay_ms: float
    rc_cmd_jitter_ms: float
    impact_rate_min_rad_s: float
    impact_rate_max_rad_s: float
    impact_ahrs_err_deg: float

    # Environment
    wind_xy_m_s: np.ndarray
    gust_std_m_s: float
    ceiling_z_m: float

    # Summary dict for telemetry & UI display
    summary: dict[str, Any] = field(default_factory=dict)

    def make_battery(self) -> LiPoBatteryModel:
        return LiPoBatteryModel(
            cells=self.bat_cells,
            capacity_mah=self.bat_capacity_mah,
            start_soc=self.bat_start_soc,
            idle_current_a=self.bat_idle_current_a,
            hover_power_w=self.bat_hover_power_w,
            hover_thrust_ref_n=self.bat_hover_thrust_ref_n,
            max_current_a=self.bat_max_current_a,
            r_int_nominal_ohm=self.bat_r_int_nominal_ohm,
            r_int_low_soc_extra_ohm=self.bat_r_int_low_extra_ohm,
            polarization_ohm=self.bat_pol_ohm,
            polarization_tau_s=self.bat_pol_tau_s,
            sag_filter_tau_s=self.bat_sag_tau_s,
            hard_cutoff_v=self.bat_hard_cutoff_v,
            ocv_curve_per_cell=self.bat_ocv_curve,
        )


def load_profile_dict(profile_path: Path = DEFAULT_PROFILE_PATH) -> dict[str, Any]:
    return json.loads(Path(profile_path).read_text(encoding="utf-8"))


def sample_drone_hardware(
    profile: dict[str, Any],
    rng: np.random.Generator,
    randomize: bool | None = None,
    strength_override: float | None = None,
    overrides: dict[str, Any] | None = None,
) -> SampledDroneHardware:
    """Sample a concrete hardware + sensor + mounting configuration from profile dict."""
    af = profile["airframe"]
    pr = profile["propulsion"]
    bt = profile["battery"]
    mt = profile["mounting"]
    sn = profile["sensors"]
    ev = profile["environment"]
    rd = profile.get("randomization", {})

    do_rand = bool(rd.get("enabled", False)) if randomize is None else bool(randomize)
    s = float(rd.get("strength", 1.0)) if strength_override is None else float(strength_override)
    s = float(np.clip(s, 0.0, 2.0)) if do_rand else 0.0

    def u_scale(key: str, default_val: float = 1.0) -> float:
        if s <= 0.0 or key not in rd:
            return default_val
        lo, hi = rd[key]
        raw = float(rng.uniform(lo, hi))
        return default_val + s * (raw - default_val)

    def u_delta(key: str) -> float:
        if s <= 0.0 or key not in rd:
            return 0.0
        lo, hi = rd[key]
        return s * float(rng.uniform(lo, hi))

    def u_vec3(key: str) -> np.ndarray:
        if s <= 0.0 or key not in rd:
            return np.zeros(3, dtype=np.float64)
        lim = rd[key]
        return np.array([s * float(rng.uniform(-lim[i], lim[i])) for i in range(3)], dtype=np.float64)

    mass_scale = u_scale("mass_scale_range", 1.0)
    thrust_scale = u_scale("thrust_scale_range", 1.0)
    drag_scale = u_scale("drag_scale_range", 1.0)
    tau_t_scale = u_scale("tau_thrust_scale_range", 1.0)
    tau_r_scale = u_scale("tau_rate_scale_range", 1.0)

    cg_off = np.array(af.get("cg_offset_m", [0.0, 0.0, 0.0]), dtype=np.float64)
    cg_off[0] += u_delta("cg_offset_xy_m_range")
    cg_off[1] += u_delta("cg_offset_xy_m_range")

    # CG offset induces an additional physical trim tilt (~atan(cg / wheelbase) * 0.4)
    trim_roll = float(pr.get("hover_trim_roll_deg", 0.0)) + u_delta("trim_roll_deg_range")
    trim_pitch = float(pr.get("hover_trim_pitch_deg", 0.0)) + u_delta("trim_pitch_deg_range")

    # Battery
    bat_cap = float(bt["capacity_mah"]) * u_scale("battery_capacity_scale_range", 1.0)
    bat_rint = float(bt["r_int_nominal_ohm"]) * u_scale("battery_r_int_scale_range", 1.0)
    if s > 0.0 and "battery_start_soc_range" in rd:
        lo_s, hi_s = rd["battery_start_soc_range"]
        nom_s = float(bt["start_soc"])
        bat_soc = float(np.clip(nom_s + s * (float(rng.uniform(lo_s, hi_s)) - nom_s), 0.15, 1.0))
    else:
        bat_soc = float(bt["start_soc"])

    # Camera mounting
    cm = mt["camera"]
    cam_off = np.array(cm["offset_m"], dtype=np.float64) + u_vec3("camera_offset_m_range")
    cam_tilt = float(cm["tilt_up_deg"]) + u_delta("camera_tilt_deg_range")
    cam_sensor_roll = float(cm.get("sensor_roll_deg", 0.0))
    cam_roll = float(cm["roll_deg"]) + u_delta("camera_roll_deg_range")
    cam_yaw = float(cm["yaw_deg"]) + u_delta("camera_yaw_deg_range")
    cam_R = camera_mount_R_bc(cam_tilt, cam_roll, cam_yaw, sensor_roll_deg=cam_sensor_roll)

    # MTF02P mounting
    mm = mt["mtf02p"]
    mtf_off = np.array(mm["offset_m"], dtype=np.float64) + u_vec3("mtf_offset_m_range")
    mtf_roll = float(mm["roll_deg"]) + u_delta("mtf_roll_deg_range")
    mtf_pitch = float(mm["pitch_deg"]) + u_delta("mtf_pitch_deg_range")
    mtf_calib_yaw = float(mm["yaw_deg"])
    mtf_yaw = mtf_calib_yaw + u_delta("mtf_yaw_deg_range")
    mtf_R = _euler_zyx_R(mtf_roll, mtf_pitch, mtf_yaw)
    mtf_scale = float(mm.get("scale_factor", 1.0)) * u_scale("mtf_scale_range", 1.0)
    mtf_scale_x = float(mm.get("scale_factor_x", 1.0)) * mtf_scale * u_scale("mtf_scale_xy_range", 1.0)
    mtf_scale_y = float(mm.get("scale_factor_y", 1.0)) * mtf_scale * u_scale("mtf_scale_xy_range", 1.0)
    launch_yaw_err_deg = u_delta("launch_yaw_err_deg_range")

    # IMU mounting, bias & vibration
    im = mt["imu"]
    imu_roll = float(im["roll_deg"]) + u_delta("imu_roll_deg_range")
    imu_pitch = float(im["pitch_deg"]) + u_delta("imu_pitch_deg_range")
    imu_yaw = float(im["yaw_deg"]) + u_delta("imu_yaw_deg_range")
    imu_R = _euler_zyx_R(imu_roll, imu_pitch, imu_yaw)
    imu_bias_deg = np.array(sn["imu"].get("gyro_bias_deg_s", [0.0, 0.0, 0.0]), dtype=np.float64)
    for axis in range(3):
        imu_bias_deg[axis] += u_delta("imu_gyro_bias_deg_s_range")
    imu_prop_vib = float(sn["imu"]["prop_vib_g"]) * u_scale("prop_vib_scale_range", 1.0)
    imu_vib_xyz = np.array(sn["imu"].get("prop_vib_xyz_scale", [0.25, 0.50, 0.85]), dtype=np.float64)

    sb = sn.get("baro", {})
    baro_enabled = bool(sb.get("enabled", False))
    baro_drift = float(sb.get("drift_m_s", 0.003)) * (float(rng.choice([-1.0, 1.0])) if s > 0.0 else 1.0)

    # Sensor camera noise / exposure
    sc = sn["camera"]
    cam_exp = float(sc["exposure_scale"]) * u_scale("camera_exposure_range", 1.0)
    if s > 0.0 and "camera_noise_sigma_range" in rd:
        lo_n, hi_n = rd["camera_noise_sigma_range"]
        nom_n = float(sc["pixel_noise_sigma"])
        cam_noise = max(0.0, nom_n + s * (float(rng.uniform(lo_n, hi_n)) - nom_n))
    else:
        cam_noise = float(sc["pixel_noise_sigma"])

    sm = sn["mtf02p"]
    fq_delta = int(round(u_delta("mtf_flow_quality_delta_range")))
    fq_bright = max(55, min(255, int(sm["flow_quality_bright"]) + fq_delta))
    fq_shadow = max(20, min(140, int(sm["flow_quality_shadow"]) + fq_delta))

    wind = np.array(ev.get("wind_xy_m_s", [0.0, 0.0]), dtype=np.float64)
    wind[0] += u_delta("wind_xy_m_s_range")
    wind[1] += u_delta("wind_xy_m_s_range")

    dt_ctrl = float(af["dt_ctrl_s"])
    rc_delay_ms = float(sn["rc_link"]["cmd_delay_ms"])
    rc_jitter_ms = float(sn["rc_link"].get("cmd_jitter_ms", 0.0))
    rc_delay_frames = max(1, int(round(rc_delay_ms / (dt_ctrl * 1000.0))))
    burst_range = sc.get("burst_drop_ms_range", [70.0, 260.0])
    imp_range = rd.get("impact_rate_range_rad_s", [3.0, 12.0])
    imp_ahrs_err = float(rd.get("impact_ahrs_err_deg", 12.0))

    hw = SampledDroneHardware(
        profile_name=str(profile.get("profile_name", "custom")),
        randomized=do_rand and s > 0.0,
        randomization_strength=s,
        mass_kg=float(af["mass_kg"]) * mass_scale,
        wheelbase_m=float(af["wheelbase_m"]),
        half_box_m=float(af["collision_box_side_m"]) * 0.5,
        half_thick_m=float(af["thickness_m"]) * 0.5,
        cg_offset_m=cg_off,
        drag_c1=float(af["drag_c1"]) * drag_scale,
        drag_c2=float(af["drag_c2"]) * drag_scale,
        ground_effect_gain=float(af["ground_effect_gain"]),
        ground_effect_height_m=float(af["ground_effect_height_m"]),
        dt_ctrl_s=dt_ctrl,
        physics_substeps=int(af.get("physics_substeps", 12)),
        max_thrust_n=float(pr["max_thrust_n"]),
        thrust_scale=thrust_scale,
        tau_thrust_s=float(pr["tau_thrust_s"]) * tau_t_scale,
        tau_rate_s=float(pr["tau_rate_s"]) * tau_r_scale,
        max_rate_rad_s=float(pr["max_rate_rad_s"]),
        ref_v=float(pr["reference_voltage_v"]),
        lo_u=float(pr["local_u_min"]),
        hi_u=float(pr["local_u_max"]),
        plant_c1=float(pr["plant_c1"]),
        plant_c2=float(pr["plant_c2"]),
        tail_full_thrust_n=float(pr["tail_full_thrust_n"]),
        trim_roll_deg=trim_roll,
        trim_pitch_deg=trim_pitch,
        turtle_alpha_rad_s2=float(pr.get("turtle_alpha_rad_s2", 140.0)),
        motor_idle=float(pr.get("motor_idle", 0.12)),
        motor_output_limit=float(pr.get("motor_output_limit", 1.0)),
        esc_desync_enabled=bool(pr.get("esc_desync_enabled", False)),
        esc_desync_thresh=float(pr.get("esc_desync_thresh", 0.985)),
        esc_desync_hold_ms=float(pr.get("esc_desync_hold_ms", 80.0)),
        yaw_spin_recovery_enabled=bool(pr.get("yaw_spin_recovery_enabled", False)),
        impact_fwd_default_g=float(pr.get("impact_fwd_default_g", 2.8 if int(bt["cells"]) >= 2 else 1.0)),
        bat_cells=int(bt["cells"]),
        bat_capacity_mah=bat_cap,
        bat_start_soc=bat_soc,
        bat_low_land_v=float(bt["low_battery_land_v"]),
        bat_hard_cutoff_v=float(bt["hard_cutoff_v"]),
        bat_idle_current_a=float(bt["idle_current_a"]),
        bat_hover_power_w=float(bt["hover_power_w"]),
        bat_hover_thrust_ref_n=float(bt["hover_thrust_ref_n"]),
        bat_max_current_a=float(bt.get("max_current_a", 26.0)),
        bat_r_int_nominal_ohm=bat_rint,
        bat_r_int_low_extra_ohm=float(bt["r_int_low_soc_extra_ohm"]),
        bat_pol_ohm=float(bt["polarization_ohm"]),
        bat_pol_tau_s=float(bt["polarization_tau_s"]),
        bat_sag_tau_s=float(bt["sag_filter_tau_s"]),
        bat_poll_ms=int(bt["poll_period_ms"]),
        bat_ocv_curve=bt["ocv_curve_per_cell"],
        cam_offset_m=cam_off,
        cam_tilt_up_deg=cam_tilt,
        cam_sensor_roll_deg=cam_sensor_roll,
        cam_roll_deg=cam_roll,
        cam_yaw_deg=cam_yaw,
        cam_R_bc=cam_R,
        mtf_offset_m=mtf_off,
        mtf_roll_deg=mtf_roll,
        mtf_pitch_deg=mtf_pitch,
        mtf_yaw_deg=mtf_yaw,
        mtf_calib_yaw_deg=mtf_calib_yaw,
        mtf_R_bm=mtf_R,
        mtf_scale_factor=mtf_scale,
        mtf_scale_x=mtf_scale_x,
        mtf_scale_y=mtf_scale_y,
        launch_yaw_err_deg=launch_yaw_err_deg,
        imu_roll_deg=imu_roll,
        imu_pitch_deg=imu_pitch,
        imu_yaw_deg=imu_yaw,
        imu_R_bi=imu_R,
        imu_gyro_bias_rad_s=np.radians(imu_bias_deg),
        imu_delay_ms=float(sn["imu"]["telemetry_delay_ms"]),
        imu_gyro_delay_ms=float(sn["imu"].get("gyro_delay_ms", max(0.0, float(sn["imu"]["telemetry_delay_ms"]) - 3.0))),
        imu_jitter_ms=float(sn["imu"]["telemetry_jitter_ms"]),
        imu_gyro_noise_rad_s=np.radians(np.array(sn["imu"]["gyro_noise_deg_s"], dtype=np.float64)),
        imu_prop_vib_g=imu_prop_vib,
        imu_prop_vib_xyz_scale=imu_vib_xyz,
        imu_accel_pt1_alpha=float(sn["imu"]["accel_pt1_alpha"]),
        imu_accel_clip_g=float(sn["imu"]["accel_clip_g"]),
        imu_ahrs_post_crash_err_deg=float(sn["imu"]["ahrs_post_crash_err_deg"]),
        baro_enabled=baro_enabled,
        baro_period_ms=float(sb.get("period_ms", 25.0)),
        baro_noise_m=float(sb.get("noise_m", 0.045)),
        baro_drift_m_s=baro_drift,
        baro_hover_propwash_m=float(sb.get("hover_propwash_m", 0.25)),
        baro_punch_suction_gain=float(sb.get("punch_suction_gain", 0.45)),
        baro_ground_effect_offset_m=float(sb.get("ground_effect_offset_m", -0.65)),
        baro_ground_effect_height_m=float(sb.get("ground_effect_height_m", 0.25)),
        cam_pipeline_delay_frames=int(sc["pipeline_delay_frames"]),
        cam_noise_sigma=cam_noise,
        cam_exposure_scale=cam_exp,
        cam_bloom_gain=float(sc["bloom_gain"]),
        cam_frame_drop_prob=float(sc["frame_drop_prob"]),
        cam_burst_enter_prob=float(sc.get("burst_drop_enter_prob", 0.008)),
        cam_burst_min_ms=float(burst_range[0]),
        cam_burst_max_ms=float(burst_range[1]),
        cam_distractor_lights=bool(sc.get("distractor_lights_enabled", True)),
        cam_motion_blur_thresh=float(sc["motion_blur_rate_thresh_rad_s"]),
        mtf_period_ms=float(sm["period_ms"]),
        mtf_jitter_ms=float(sm["jitter_ms"]),
        mtf_flow_delay_ms=float(sm["flow_delay_ms"]),
        mtf_flow_quantize=bool(sm["flow_quantize"]),
        mtf_counts_per_deg=float(sm["flow_counts_per_deg"]),
        mtf_flow_noise_rad_s=float(sm["flow_noise_rad_s"]),
        mtf_flow_q_bright=fq_bright,
        mtf_flow_q_shadow=fq_shadow,
        mtf_flow_dark_dropout_prob=float(sm.get("flow_dark_dropout_prob", 0.0)),
        mtf_tof_noise_m=float(sm["tof_noise_m"]),
        mtf_tof_outlier_prob=float(sm["tof_outlier_prob"]),
        mtf_tof_min_m=float(sm["tof_min_m"]),
        mtf_tof_max_m=float(sm["tof_max_m"]),
        mtf_tof_dropout_below_m=float(sm["tof_dropout_below_m"]),
        rc_direct_ctrl_enabled=bool(sn["rc_link"].get("direct_ctrl_enabled", False)),
        rc_cmd_delay_frames=rc_delay_frames,
        rc_cmd_delay_ms=rc_delay_ms,
        rc_cmd_jitter_ms=rc_jitter_ms,
        impact_rate_min_rad_s=float(imp_range[0]),
        impact_rate_max_rad_s=float(imp_range[1]),
        impact_ahrs_err_deg=imp_ahrs_err,
        wind_xy_m_s=wind,
        gust_std_m_s=float(ev.get("gust_std_m_s", 0.06)),
        ceiling_z_m=float(ev.get("ceiling_z_m", 4.20)),
    )

    if overrides:
        for k, v in overrides.items():
            if hasattr(hw, k) and v is not None:
                setattr(hw, k, v)

    hw.summary = {
        "profile_name": hw.profile_name,
        "randomized": hw.randomized,
        "strength": round(hw.randomization_strength, 2),
        "mass_g": round(hw.mass_kg * 1000.0, 1),
        "thrust_scale": round(hw.thrust_scale, 3),
        "drag_c1": round(hw.drag_c1, 3),
        "trim_rp_deg": [round(hw.trim_roll_deg, 2), round(hw.trim_pitch_deg, 2)],
        "bat_cells": hw.bat_cells,
        "bat_mah": round(hw.bat_capacity_mah, 0),
        "bat_start_soc_pct": round(hw.bat_start_soc * 100.0, 1),
        "bat_r_int_mohm": round(hw.bat_r_int_nominal_ohm * hw.bat_cells * 1000.0, 1),
        "cam_mount_deg": [round(hw.cam_roll_deg, 2), round(hw.cam_tilt_up_deg, 2), round(hw.cam_yaw_deg, 2)],
        "cam_sensor_roll_deg": round(hw.cam_sensor_roll_deg, 1),
        "cam_offset_mm": [round(float(x) * 1000.0, 1) for x in hw.cam_offset_m],
        "cam_delay_frames": hw.cam_pipeline_delay_frames,
        "mtf_offset_mm": [round(float(x) * 1000.0, 1) for x in hw.mtf_offset_m],
        "mtf_mount_deg": [round(hw.mtf_roll_deg, 2), round(hw.mtf_pitch_deg, 2), round(hw.mtf_yaw_deg, 2)],
        "mtf_scale": round(hw.mtf_scale_factor, 3),
        "mtf_scale_xy": [round(hw.mtf_scale_x, 3), round(hw.mtf_scale_y, 3)],
        "launch_yaw_err_deg": round(hw.launch_yaw_err_deg, 2),
        "imu_mount_deg": [round(hw.imu_roll_deg, 2), round(hw.imu_pitch_deg, 2), round(hw.imu_yaw_deg, 2)],
        "imu_prop_vib_g": round(hw.imu_prop_vib_g, 2),
        "baro_enabled": hw.baro_enabled,
        "direct_ctrl": hw.rc_direct_ctrl_enabled,
        "motor_output_limit": round(hw.motor_output_limit, 2),
        "cg_offset_mm": [round(float(x) * 1000.0, 1) for x in hw.cg_offset_m],
        "wind_xy_m_s": [round(float(hw.wind_xy_m_s[0]), 2), round(float(hw.wind_xy_m_s[1]), 2)],
    }
    return hw
