"""Realistic 3D closed-loop RMUC 2027 simulation platform.

Combines:
  - Configurable hardware, 1S 550mAh LiPo battery, sensor & mounting
    randomization profile (`cfg/drone-sim-profile.json`, calibrated directly
    from real Betaflight blackbox + RV1103 flight logs)
  - Exact RMUC2027 STEP arena geometry (1.6M-triangle C99 BVH for 840 Hz
    ellipsoid collision & 49 Hz downward MTF02P ToF raycasting)
  - GPU OpenGL 4.6 SC3336 640x480 camera renderer with OpenCV K/D lens
    distortion, physical mounting randomization, 3-frame (~42ms) pipeline
    latency, & realistic red-LED optical bloom
  - ACTUAL compiled onboard C vision stack (vision_detect_nv12 +
    camera_build_target_measurement)
  - ACTUAL compiled onboard C unified autopilot stack (autopilot_core.c +
    target_eskf.c + flight_control.c + flight_safety.c, 100% shared with real drone)
  - Exact Betaflight 2026.6.2 arming/interlock/CrashFlip/Mahony-AHRS/1 kHz
    pre-LPF IMU (20ms telemetry delay + mounting error) & momentum-theory
    1S 550mAh Coulomb-counting battery model (~2 min real hover endurance).
"""
from __future__ import annotations

import ctypes
import json
import math
import os
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from sim.drone_profile import (
    DEFAULT_PROFILE_PATH,
    LiPoBatteryModel,
    SampledDroneHardware,
    load_profile_dict,
    sample_drone_hardware,
)
# Betaflight armingDisableFlags bits
BF_FLAG_ANGLE = 1 << 7
BF_FLAG_THROTTLE = 1 << 9
BF_FLAG_CRASH_DETECTED = 1 << 16
BF_FLAG_ARM_SWITCH = 1 << 20
BF_FLAG_CRASHFLIP = 1 << 25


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
from sim.rmuc2027_map import (
    CAT_BASE_MINUS_X,
    CAT_BASE_MINUS_X_ARMOR,
    CAT_BASE_PLUS_X,
    CAT_BASE_PLUS_X_ARMOR,
    CAT_FLOOR,
    CAT_NAMES,
    CAT_OBSTACLE,
    CAT_OUTPOST_MINUS_X,
    CAT_OUTPOST_MINUS_X_ARMOR,
    CAT_OUTPOST_PLUS_X,
    CAT_OUTPOST_PLUS_X_ARMOR,
    CAT_PAD_1,
    CAT_PAD_2,
    CAT_TOWER,
    DEFAULT_OUT_DIR,
    DEFAULT_STEP,
    OUTPOST_ROTATION_RAD_S,
    build_sim_assets,
)
from sim.rmuc2027_renderer import RMUC2027CameraRenderer

ROOT = Path(__file__).resolve().parents[1]
HW_CFG_PATH = ROOT / "cfg" / "hardware-v2.json"
FULL_SIM_LIB = ROOT / "onboard" / "build" / "native" / "libfull_sim.so"
ARENA_GEOM_LIB = ROOT / "onboard" / "build" / "native" / "libarena_geom.so"


class FullSimVisionOut(ctypes.Structure):
    _fields_ = [
        ("valid", ctypes.c_int),
        ("geometry_valid", ctypes.c_int),
        ("quad_ok", ctypes.c_int),
        ("lamp_pair", ctypes.c_int),
        ("area", ctypes.c_int),
        ("cx", ctypes.c_float),
        ("cy", ctypes.c_float),
        ("lamp_length_px", ctypes.c_float),
        ("lamp_centers", ctypes.c_float * 4),
        ("lamp_quads", ctypes.c_float * 16),
        ("board_quad", ctypes.c_float * 8),
        ("uv", ctypes.c_float * 2),
        ("sensor_uv", ctypes.c_float * 2),
        ("range_m", ctypes.c_float),
        ("score", ctypes.c_float),
        ("meas_valid", ctypes.c_int),
        ("meas_kind", ctypes.c_int),
        ("pts_norm", ctypes.c_float * 8),
        ("center_norm", ctypes.c_float * 2),
        ("sep_px", ctypes.c_float),
        ("sigma_px", ctypes.c_float),
        ("green_valid", ctypes.c_int),
        ("green_norm", ctypes.c_float * 2),
        ("green_px", ctypes.c_float * 2),
        ("green_box", ctypes.c_float * 4),
        ("green_area_px", ctypes.c_float),
        ("armor_box", ctypes.c_float * 4),
    ]


class FullSimStepOut(ctypes.Structure):
    _fields_ = [
        ("rc_valid", ctypes.c_int),
        ("use_raw_sticks", ctypes.c_int),
        ("fc_mode", ctypes.c_int),
        ("state", ctypes.c_int),
        ("s55_active", ctypes.c_int),
        ("hold_active", ctypes.c_int),
        ("terminal_coast", ctypes.c_int),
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
        ("d_standoff_m", ctypes.c_float),
        ("speed_capped_by_tw", ctypes.c_int),
        ("impact_speed_est_m_s", ctypes.c_float),
        ("k_hat", ctypes.c_float),
        ("sigma_lat_m", ctypes.c_float),
        ("sigma_z_m", ctypes.c_float),
        ("state_name", ctypes.c_char * 32),
        ("mode_name", ctypes.c_char * 32),
        ("reason", ctypes.c_char * 64),
        ("direct_ctrl_active", ctypes.c_int),
        ("direct_throttle", ctypes.c_float),
        ("direct_rates", ctypes.c_float * 3),
        ("baro_valid", ctypes.c_int),
        ("baro_z_m", ctypes.c_float),
        ("baro_bias_m", ctypes.c_float),
        ("baro_veto_count", ctypes.c_uint),
        ("vib_fwd_floor_g", ctypes.c_float),
        ("vib_tot_floor_g", ctypes.c_float),
        ("outpost_locked", ctypes.c_int),
        ("outpost_omega_sign", ctypes.c_int),
        ("outpost_fit_rms_m", ctypes.c_float),
        ("outpost_strike_plate", ctypes.c_int),
    ]


def _load_full_sim_lib() -> ctypes.CDLL:
    if not FULL_SIM_LIB.exists():
        raise FileNotFoundError(f"Compile onboard native libraries first (`make -C onboard all`): {FULL_SIM_LIB}")
    lib = ctypes.CDLL(str(FULL_SIM_LIB))
    lib.full_sim_vision_create.argtypes = [ctypes.c_int, ctypes.c_int] + [ctypes.c_float] * 12
    lib.full_sim_vision_create.restype = ctypes.c_void_p
    lib.full_sim_vision_set_color.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.full_sim_vision_set_color.restype = None
    lib.full_sim_vision_destroy.argtypes = [ctypes.c_void_p]
    lib.full_sim_vision_destroy.restype = None
    lib.full_sim_vision_detect_nv12.argtypes = [
        ctypes.c_void_p, ctypes.c_void_p, ctypes.c_float, ctypes.c_double,
        ctypes.POINTER(FullSimVisionOut),
    ]
    lib.full_sim_vision_detect_nv12.restype = ctypes.c_int

    lib.full_sim_ctrl_create.argtypes = [
        ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_uint
    ]
    lib.full_sim_ctrl_create.restype = ctypes.c_void_p
    lib.full_sim_ctrl_set_params.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.c_float),
    ]
    lib.full_sim_ctrl_set_params.restype = None
    lib.full_sim_ctrl_set_target_mode.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.full_sim_ctrl_set_target_mode.restype = None
    lib.full_sim_ctrl_destroy.argtypes = [ctypes.c_void_p]
    lib.full_sim_ctrl_destroy.restype = None
    lib.full_sim_ctrl_step.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint64,
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_int, ctypes.c_uint,
        ctypes.c_int, ctypes.c_int,
        ctypes.POINTER(FullSimVisionOut),
        ctypes.c_int, ctypes.c_float, ctypes.c_float,
        ctypes.c_int,
        ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float,
        ctypes.POINTER(FullSimStepOut),
    ]
    lib.full_sim_ctrl_step.restype = ctypes.c_int
    return lib


def _load_arena_geom_lib() -> ctypes.CDLL:
    if not ARENA_GEOM_LIB.exists():
        raise FileNotFoundError(f"Compile arena BVH first (`make -C onboard all`): {ARENA_GEOM_LIB}")
    lib = ctypes.CDLL(str(ARENA_GEOM_LIB))
    lib.arena_bvh_create.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int]
    lib.arena_bvh_create.restype = ctypes.c_void_p
    lib.arena_bvh_destroy.argtypes = [ctypes.c_void_p]
    lib.arena_bvh_destroy.restype = None
    lib.arena_bvh_tri_count.argtypes = [ctypes.c_void_p]
    lib.arena_bvh_tri_count.restype = ctypes.c_int
    lib.arena_bvh_raycast.argtypes = [
        ctypes.c_void_p,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float,
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_int),
    ]
    lib.arena_bvh_raycast.restype = ctypes.c_int
    lib.arena_bvh_collide_ellipsoid.argtypes = [
        ctypes.c_void_p,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_int),
    ]
    lib.arena_bvh_collide_ellipsoid.restype = ctypes.c_int
    return lib


class RMUC2027World:
    """Shared RMUC 2027 3D arena BVH, GPU SC3336 camera renderer, and C vision stack."""

    def __init__(
        self,
        assets_dir: Path = DEFAULT_OUT_DIR,
        step_path: Path = DEFAULT_STEP,
        hw_cfg_path: Path = HW_CFG_PATH,
        profile_path: Path = DEFAULT_PROFILE_PATH,
        enable_gpu_camera: bool = True,
        add_vertical_boards: bool = True,
    ) -> None:
        self.assets_dir = Path(assets_dir)
        self.profile_path = Path(profile_path)
        mesh_npz = self.assets_dir / "rmuc2027_sim_mesh.npz"
        meta_json = self.assets_dir / "rmuc2027_metadata.json"
        if not mesh_npz.exists() or not meta_json.exists():
            build_sim_assets(step_path, self.assets_dir)

        self.hw = json.loads(hw_cfg_path.read_text())
        self.profile = load_profile_dict(self.profile_path)
        self.meta = json.loads(meta_json.read_text())
        if "cross_arena_20m_to_base_plus_x" not in self.meta.get("presets", {}):
            armor_px = self.meta["bases"]["plus_x"]["front_upper_armor"]
            self.meta.setdefault("presets", {})["cross_arena_20m_to_base_plus_x"] = {
                "label": "全场20m纯自主跨场进攻：己方后场(-8.8,-1.2) → +X基地 (20.3m)",
                "spawn_pos": [-8.8, -1.2, 0.033],
                "spawn_yaw_deg": 0.0,
                "target_base": "plus_x",
                "target_armor": armor_px,
                "distance_m": round(math.hypot(armor_px["center"][0] - (-8.8), armor_px["center"][1] - (-1.2)), 2),
                "description": "从己方后场起飞区 (-8.8, -1.2) 纯自主起飞、沿南侧走廊绕越中心塔飞越 20.3 m 抵达 +X 敌方基地并完成连续复撞。",
            }
        self.lib_ctrl = _load_full_sim_lib()
        self.lib_geom = _load_arena_geom_lib()

        t0 = time.time()
        data = np.load(mesh_npz)
        verts = np.ascontiguousarray(data["verts"], dtype=np.float32)
        tri_cat = np.ascontiguousarray(data["tri_cat"], dtype=np.uint8)
        n_tris = len(tri_cat)
        self.bvh = self.lib_geom.arena_bvh_create(verts.ctypes.data, tri_cat.ctypes.data, n_tris)
        if not self.bvh:
            raise RuntimeError("arena_bvh_create failed")
        self.bvh_build_s = time.time() - t0
        self.n_tris = n_tris

        # Rotating Outpost middle 3-armor local-frame BVHs
        self.outpost_rotors: dict[str, dict[str, Any]] = {}
        self.outpost_angles_rad: dict[str, float] = {"plus_x": 0.0, "minus_x": 0.0}
        for okey in ("plus_x", "minus_x"):
            vk = f"outpost_{okey}_verts"
            if vk in data:
                ov = np.ascontiguousarray(data[vk], dtype=np.float32)
                oc = np.ascontiguousarray(data[f"outpost_{okey}_tri_cat"], dtype=np.uint8)
                oax = data[f"outpost_{okey}_axis"].astype(np.float64)
                rbvh = self.lib_geom.arena_bvh_create(ov.ctypes.data, oc.ctypes.data, len(oc))
                if not rbvh:
                    raise RuntimeError(f"arena_bvh_create failed for outpost {okey}")
                self.outpost_rotors[okey] = {
                    "bvh": rbvh,
                    "axis": oax,
                    "n_tris": len(oc),
                }

        sc = self.profile["sensors"]["camera"]
        d = sc["distortion"]
        self.vision_ctx = self.lib_ctrl.full_sim_vision_create(
            int(sc["width"]), int(sc["height"]),
            float(sc["fx"]), float(sc["fy"]), float(sc["cx"]), float(sc["cy"]),
            float(d[0]), float(d[1]), float(d[2]), float(d[3]), float(d[4]),
            float(sc["target_width_m"]), float(sc["target_height_m"]), float(sc["lamp_length_m"]),
        )
        if not self.vision_ctx:
            raise RuntimeError("full_sim_vision_create failed")

        self.renderer: RMUC2027CameraRenderer | None = None
        if enable_gpu_camera:
            self.renderer = RMUC2027CameraRenderer(
                mesh_npz=mesh_npz,
                meta_json=meta_json,
                hw_cfg_path=hw_cfg_path,
                mesh_data=data,
                add_vertical_boards=add_vertical_boards,
                camera_cfg=sc,
            )

    def reload_profile(self, profile_path: Path | None = None) -> dict[str, Any]:
        """Hot-reload `cfg/drone-sim-profile.json` after hardware edits without restarting."""
        if profile_path is not None:
            self.profile_path = Path(profile_path)
        self.profile = load_profile_dict(self.profile_path)
        return self.profile

    def set_outpost_angles(self, plus_x_rad: float, minus_x_rad: float) -> None:
        """Update real-time Z-rotation angles (rad) of both Outpost middle rotors (BVH + GPU)."""
        self.outpost_angles_rad["plus_x"] = float(plus_x_rad)
        self.outpost_angles_rad["minus_x"] = float(minus_x_rad)
        if self.renderer is not None:
            self.renderer.set_outpost_angles(plus_x_rad, minus_x_rad)

    def raycast(self, origin: np.ndarray, direction: np.ndarray, max_dist: float = 10.0) -> tuple[bool, float, np.ndarray, int]:
        hd = ctypes.c_float(0.0)
        nx, ny, nz = ctypes.c_float(0.0), ctypes.c_float(0.0), ctypes.c_float(1.0)
        cat = ctypes.c_int(-1)
        hit = self.lib_geom.arena_bvh_raycast(
            self.bvh,
            float(origin[0]), float(origin[1]), float(origin[2]),
            float(direction[0]), float(direction[1]), float(direction[2]),
            float(max_dist),
            ctypes.byref(hd), ctypes.byref(nx), ctypes.byref(ny), ctypes.byref(nz), ctypes.byref(cat),
        )
        best_hit = bool(hit)
        best_d = float(hd.value) if best_hit else float(max_dist)
        best_n = np.array([nx.value, ny.value, nz.value], dtype=np.float64)
        best_cat = int(cat.value)

        if self.outpost_rotors:
            dlen = float(np.linalg.norm(direction))
            if dlen > 1e-8:
                u_dir = direction / dlen
                for okey, rinfo in self.outpost_rotors.items():
                    ax, ay = float(rinfo["axis"][0]), float(rinfo["axis"][1])
                    # Quick 2D/3D cylinder proximity check before local-frame raycast
                    rx0 = float(origin[0]) - ax
                    ry0 = float(origin[1]) - ay
                    t_closest = float(np.clip(-(rx0 * u_dir[0] + ry0 * u_dir[1]), 0.0, best_d))
                    cx_q = rx0 + t_closest * u_dir[0]
                    cy_q = ry0 + t_closest * u_dir[1]
                    if cx_q * cx_q + cy_q * cy_q > 0.45 * 0.45:
                        continue
                    ang = self.outpost_angles_rad.get(okey, 0.0)
                    c_a, s_a = math.cos(ang), math.sin(ang)
                    # Transform ray into local rotor frame by rotating -ang around Z
                    ox_l = c_a * rx0 + s_a * ry0
                    oy_l = -s_a * rx0 + c_a * ry0
                    dx_l = c_a * u_dir[0] + s_a * u_dir[1]
                    dy_l = -s_a * u_dir[0] + c_a * u_dir[1]
                    rhd = ctypes.c_float(0.0)
                    rnx, rny, rnz = ctypes.c_float(0.0), ctypes.c_float(0.0), ctypes.c_float(1.0)
                    rcat = ctypes.c_int(-1)
                    rhit = self.lib_geom.arena_bvh_raycast(
                        rinfo["bvh"],
                        float(ox_l), float(oy_l), float(origin[2]),
                        float(dx_l), float(dy_l), float(u_dir[2]),
                        float(best_d),
                        ctypes.byref(rhd), ctypes.byref(rnx), ctypes.byref(rny), ctypes.byref(rnz), ctypes.byref(rcat),
                    )
                    if rhit and float(rhd.value) < best_d:
                        best_hit = True
                        best_d = float(rhd.value)
                        # Rotate normal back to world frame (+ang)
                        wnx = c_a * rnx.value - s_a * rny.value
                        wny = s_a * rnx.value + c_a * rny.value
                        best_n = np.array([wnx, wny, rnz.value], dtype=np.float64)
                        best_cat = int(rcat.value)

        return best_hit, (best_d if best_hit else 0.0), best_n, best_cat

    def collide_ellipsoid(self, center: np.ndarray, rx: float, ry: float, rz: float) -> tuple[int, np.ndarray, np.ndarray, int]:
        px, py, pz = ctypes.c_float(0.0), ctypes.c_float(0.0), ctypes.c_float(0.0)
        nx, ny, nz = ctypes.c_float(0.0), ctypes.c_float(0.0), ctypes.c_float(1.0)
        cat = ctypes.c_int(-1)
        hits = self.lib_geom.arena_bvh_collide_ellipsoid(
            self.bvh,
            float(center[0]), float(center[1]), float(center[2]),
            float(rx), float(ry), float(rz),
            ctypes.byref(px), ctypes.byref(py), ctypes.byref(pz),
            ctypes.byref(nx), ctypes.byref(ny), ctypes.byref(nz), ctypes.byref(cat),
        )
        total_hits = int(hits)
        out_push = np.array([px.value, py.value, pz.value], dtype=np.float64)
        out_n = np.array([nx.value, ny.value, nz.value], dtype=np.float64)
        out_cat = int(cat.value)

        if self.outpost_rotors:
            cz = float(center[2])
            if 1.20 - rz <= cz <= 1.70 + rz:
                r_bound = 0.40 + max(rx, ry)
                r_bound2 = r_bound * r_bound
                for okey, rinfo in self.outpost_rotors.items():
                    ax, ay = float(rinfo["axis"][0]), float(rinfo["axis"][1])
                    dx = float(center[0]) - ax
                    dy = float(center[1]) - ay
                    if dx * dx + dy * dy > r_bound2:
                        continue
                    ang = self.outpost_angles_rad.get(okey, 0.0)
                    c_a, s_a = math.cos(ang), math.sin(ang)
                    # Drone ellipsoid is circularly symmetric in XY (rx == ry), so rotating by -ang is exact!
                    lx = c_a * dx + s_a * dy
                    ly = -s_a * dx + c_a * dy
                    rpx, rpy, rpz = ctypes.c_float(0.0), ctypes.c_float(0.0), ctypes.c_float(0.0)
                    rnx, rny, rnz = ctypes.c_float(0.0), ctypes.c_float(0.0), ctypes.c_float(1.0)
                    rcat = ctypes.c_int(-1)
                    rhits = self.lib_geom.arena_bvh_collide_ellipsoid(
                        rinfo["bvh"],
                        float(lx), float(ly), float(cz),
                        float(rx), float(ry), float(rz),
                        ctypes.byref(rpx), ctypes.byref(rpy), ctypes.byref(rpz),
                        ctypes.byref(rnx), ctypes.byref(rny), ctypes.byref(rnz), ctypes.byref(rcat),
                    )
                    if rhits > 0:
                        wpx = c_a * rpx.value - s_a * rpy.value
                        wpy = s_a * rpx.value + c_a * rpy.value
                        wnx = c_a * rnx.value - s_a * rny.value
                        wny = s_a * rnx.value + c_a * rny.value
                        r_push = np.array([wpx, wpy, rpz.value], dtype=np.float64)
                        r_n = np.array([wnx, wny, rnz.value], dtype=np.float64)
                        if total_hits == 0:
                            out_push = r_push
                            out_n = r_n
                            out_cat = int(rcat.value)
                        else:
                            # Combine static + rotor contact, prioritizing rotating armor category
                            r_mag = float(np.linalg.norm(r_push))
                            s_mag = float(np.linalg.norm(out_push))
                            out_push = np.clip(out_push + r_push, -0.10, 0.10)
                            if int(rcat.value) in (CAT_OUTPOST_PLUS_X_ARMOR, CAT_OUTPOST_MINUS_X_ARMOR) or r_mag >= s_mag:
                                out_n = r_n
                                out_cat = int(rcat.value)
                        total_hits += int(rhits)

        return total_hits, out_push, out_n, out_cat

    def detect_vision_nv12(self, nv12: np.ndarray, gyro_norm_rad_s: float = 0.0, t_exp_ms: float = 0.0) -> FullSimVisionOut:
        out = FullSimVisionOut()
        self.lib_ctrl.full_sim_vision_detect_nv12(
            self.vision_ctx, nv12.ctypes.data,
            ctypes.c_float(gyro_norm_rad_s), ctypes.c_double(t_exp_ms),
            ctypes.byref(out),
        )
        return out

    def close(self) -> None:
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
        if getattr(self, "vision_ctx", None):
            self.lib_ctrl.full_sim_vision_destroy(self.vision_ctx)
            self.vision_ctx = None
        if getattr(self, "outpost_rotors", None):
            for rinfo in self.outpost_rotors.values():
                if rinfo.get("bvh"):
                    self.lib_geom.arena_bvh_destroy(rinfo["bvh"])
            self.outpost_rotors.clear()
        if getattr(self, "bvh", None):
            self.lib_geom.arena_bvh_destroy(self.bvh)
            self.bvh = None


@dataclass
class RMUC2027SimConfig:
    preset: str = "cross_arena_pad2_to_base_plus_x"
    add_vertical_boards: bool = True       # True: 135x125mm target board on Base; False: raw CAD Base armor
    armor_hit_width_m: float | None = None   # None -> profile target_width_m (0.135 m)
    armor_hit_height_m: float | None = None  # None -> profile target_height_m (0.125 m)
    seed: int | None = None                # None -> sample fresh true random seed per episode
    seed_locked: bool = False
    enable_distractor_lights: bool | None = None  # None -> follow profile
    profile_path: Path | None = None       # Optional override path to drone-sim-profile.json
    randomize: bool | None = None          # None -> use profile.randomization.enabled
    randomization_strength: float | None = None
    start_soc_override: float | None = None
    spawn_pos: tuple[float, float, float] | None = None
    spawn_euler_deg: tuple[float, float, float] | None = None
    takeoff_altitude_m: float = 0.40
    aim_altitude_m: float = 1.05           # 0 = auto track visual target Z; >=0.30 = explicit armor strike Z
    strike_speed_m_s: float = 1.45         # User-configurable target strike speed (1.0..3.2 m/s)
    cruise_speed_m_s: float = 2.60         # Cross-arena corridor cruise speed (1.2..3.5 m/s)
    mission_profile: str | None = None     # None -> inferred from preset
    route_waypoints: list[list[float]] = field(default_factory=list)
    retreat_speed_m_s: float = 1.40
    min_clearance_agl_m: float = 0.45
    low_battery_volts: float | None = None  # None -> profile default (6.80 V on V2 2S)
    impact_fwd_decel_g: float | None = None  # None -> profile default (2.80 g on V2)
    max_turtle_attempts: int = 3
    target_color: str = "red"
    enable_green_beacon: bool = True       # Base green guide light (~10-20 cm above armor, within ~1 m, moving)
    outpost_rotation_rad_s: float = OUTPOST_ROTATION_RAD_S  # RMUC rule: 0.8*pi rad/s (0.4 rev/s) constant rotation
    outpost_rotation_dir: int = 0          # 0 = random +-1 per match (RMUC rule); +1 = CCW, -1 = CW
    outpost_initial_angle_deg: float | None = None  # None -> random [0, 360) when randomized, else 0.0
    disable_mtf_flow: bool = False         # Fault-injection: disable MTF02P optical flow
    disable_mtf_tof: bool = False          # Fault-injection: disable MTF02P ToF rangefinder
    disable_baro: bool = False             # Fault-injection: disable DPS310 barometer
    human_arm: bool = True
    human_override: bool = True


class RMUC2027Session:
    """Interactive + headless closed-loop RMUC 2027 drone simulation session."""

    def __init__(self, world: RMUC2027World, cfg: RMUC2027SimConfig | None = None) -> None:
        self.world = world
        self.cfg = cfg or RMUC2027SimConfig()
        self.ctrl_handle: Any = None
        self.hw_real: SampledDroneHardware | None = None
        self.battery: LiPoBatteryModel | None = None
        self.reset(self.cfg)

    def _destroy_ctrl(self) -> None:
        if self.ctrl_handle:
            self.world.lib_ctrl.full_sim_ctrl_destroy(self.ctrl_handle)
            self.ctrl_handle = None

    def _resolve_profile_int(self) -> int:
        mp = (self.cfg.mission_profile or "").strip().lower()
        mapping = {
            "local_floor": 0,
            "same_side_pad1": 1,
            "cross_arena_pad2": 2,
            "cross_arena_20m": 3,
        }
        if mp in mapping:
            return mapping[mp]
        preset = self.cfg.preset
        if preset == "cross_arena_20m_to_base_plus_x":
            return 3
        if preset == "cross_arena_pad2_to_base_plus_x":
            return 2
        if preset in ("same_side_pad1_to_base_plus_x", "same_side_pad2_to_base_minus_x", "same_side_pad1_to_outpost_plus_x"):
            return 1
        return 0

    def apply_runtime_params(self) -> None:
        if not self.ctrl_handle:
            return
        low_bat_v = (
            float(self.cfg.low_battery_volts)
            if self.cfg.low_battery_volts is not None
            else (float(self.hw_real.bat_low_land_v) if self.hw_real is not None else 6.80)
        )
        imp_g = (
            float(self.cfg.impact_fwd_decel_g)
            if self.cfg.impact_fwd_decel_g is not None
            else (float(self.hw_real.impact_fwd_default_g) if self.hw_real is not None else 2.80)
        )
        col_int = 1 if str(self.cfg.target_color).lower() == "blue" else 0
        prof_int = self._resolve_profile_int()
        wps_flat = None
        wp_cnt = 0
        if self.cfg.route_waypoints:
            flat: list[float] = []
            for wp in self.cfg.route_waypoints[:8]:
                if len(wp) >= 3:
                    flat.extend([float(wp[0]), float(wp[1]), float(wp[2]), float(wp[3]) if len(wp) >= 4 else 0.75])
                    wp_cnt += 1
            if wp_cnt > 0:
                wps_flat = (ctypes.c_float * len(flat))(*flat)
        strike_v = float(self.cfg.strike_speed_m_s)
        aim_z = float(self.cfg.aim_altitude_m)
        if self.target_type == "outpost" and abs(aim_z - 1.05) < 0.02:
            aim_z = 1.46
        self.world.lib_ctrl.full_sim_ctrl_set_target_mode(
            self.ctrl_handle, 1 if self.target_type == "outpost" else 0
        )
        self.world.lib_ctrl.full_sim_ctrl_set_params(
            self.ctrl_handle,
            prof_int,
            float(self.cfg.takeoff_altitude_m),
            aim_z,
            strike_v,
            float(self.cfg.cruise_speed_m_s),
            float(self.cfg.retreat_speed_m_s),
            float(self.cfg.min_clearance_agl_m),
            low_bat_v,
            imp_g,
            int(self.cfg.max_turtle_attempts),
            col_int,
            wp_cnt,
            wps_flat,
        )
        self.world.lib_ctrl.full_sim_vision_set_color(self.world.vision_ctx, col_int)
        if self.world.renderer is not None and self.hw_real is not None:
            self.world.renderer.set_camera_extrinsics(
                self.hw_real.cam_offset_m,
                self.hw_real.cam_R_bc,
                exposure_scale=self.hw_real.cam_exposure_scale,
                bloom_gain=self.hw_real.cam_bloom_gain,
                target_base=self.target_base,
                target_color=self.cfg.target_color,
            )

    def close(self) -> None:
        self._destroy_ctrl()

    def reset(self, cfg: RMUC2027SimConfig | None = None, reseed: int | None = None) -> None:
        if cfg is not None:
            self.cfg = cfg
        if reseed is not None:
            self.cfg.seed = int(reseed)
        if self.cfg.seed is None:
            self.resolved_seed = int.from_bytes(os.urandom(4), "little") & 0x7FFFFFFF
        else:
            self.resolved_seed = int(self.cfg.seed) & 0x7FFFFFFF
        self._destroy_ctrl()

        profile = load_profile_dict(self.cfg.profile_path) if self.cfg.profile_path else self.world.profile
        self.rng = np.random.default_rng(self.resolved_seed)
        overrides: dict[str, Any] = {}
        if self.cfg.start_soc_override is not None:
            overrides["bat_start_soc"] = float(self.cfg.start_soc_override)
        self.hw_real = sample_drone_hardware(
            profile,
            self.rng,
            randomize=self.cfg.randomize,
            strength_override=self.cfg.randomization_strength,
            overrides=overrides,
        )
        hw = self.hw_real
        hw.summary["seed"] = int(self.resolved_seed)
        self.battery = hw.make_battery()

        self.dt_ctrl = hw.dt_ctrl_s
        self.n_sub = hw.physics_substeps

        preset_info = self.world.meta["presets"].get(
            self.cfg.preset, self.world.meta["presets"][self.world.meta["default_preset"]]
        )
        self.preset_info = preset_info
        self.target_armor_center = np.array(preset_info["target_armor"]["center"], dtype=np.float64)
        self.target_armor_normal = np.array(preset_info["target_armor"]["normal"], dtype=np.float64)
        n_arm_norm = float(np.linalg.norm(self.target_armor_normal))
        if n_arm_norm > 1e-6:
            self.target_armor_normal = self.target_armor_normal / n_arm_norm
        self.target_base = preset_info["target_base"]
        self.target_type = str(preset_info.get("target_type", "base"))
        self.target_outpost = str(preset_info.get("target_outpost", self.target_base))
        self.outpost_meta = self.world.meta.get("outposts", {})

        # RMUC competition Outpost rotation: constant 0.8*pi rad/s, same random direction on both sides
        if int(self.cfg.outpost_rotation_dir) in (-1, 1):
            self.outpost_dir = int(self.cfg.outpost_rotation_dir)
        else:
            self.outpost_dir = int(self.rng.choice([-1, 1]))
        self.outpost_omega_rad_s = float(self.cfg.outpost_rotation_rad_s) * float(self.outpost_dir)
        if self.cfg.outpost_initial_angle_deg is not None:
            self.outpost_theta0_rad = math.radians(float(self.cfg.outpost_initial_angle_deg))
        elif hw.randomized:
            self.outpost_theta0_rad = float(self.rng.uniform(0.0, 2.0 * math.pi))
        else:
            self.outpost_theta0_rad = 0.0
        self.outpost_angle_rad = self.outpost_theta0_rad
        self.world.set_outpost_angles(self.outpost_angle_rad, self.outpost_angle_rad)
        sc_cam = profile.get("sensors", {}).get("camera", {})
        self.armor_hit_width_m = float(
            self.cfg.armor_hit_width_m
            if self.cfg.armor_hit_width_m is not None
            else sc_cam.get("target_width_m", 0.135)
        )
        self.armor_hit_height_m = float(
            self.cfg.armor_hit_height_m
            if self.cfg.armor_hit_height_m is not None
            else sc_cam.get("target_height_m", 0.125)
        )

        # Sample randomized green guide beacon offsets:
        #  - Base mode: ~10-20 cm above Base armor, within ~1 m horizontal radius, slowly moving.
        #  - Outpost mode: mounted directly on the Outpost top green guide lamp window (Z ~ 1.69 m,
        #    matching RMUC match phase where Outpost green guide light is ON while Outpost is alive).
        if self.target_type == "outpost" and "plus_x" in self.outpost_meta and "minus_x" in self.outpost_meta:
            self._green_anchor_plus = np.array(self.outpost_meta["plus_x"]["green_light"], dtype=np.float64)
            self._green_anchor_minus = np.array(self.outpost_meta["minus_x"]["green_light"], dtype=np.float64)

            def _sample_outpost_green(sign_x: float):
                # Slightly proud of the top green window face so visible across the front hemisphere
                dx0 = -sign_x * (0.030 + (float(self.rng.uniform(-0.010, 0.015)) if hw.randomized else 0.0))
                dy0 = float(self.rng.uniform(-0.020, 0.020)) if hw.randomized else 0.0
                dz0 = float(self.rng.uniform(-0.015, 0.020)) if hw.randomized else 0.0
                off = np.array([dx0, dy0, dz0], dtype=np.float64)
                amp = np.zeros(3, dtype=np.float64)
                if hw.randomized:
                    s = float(self.rng.uniform(0.024, 0.036))
                    hsz = (s, s, s)
                else:
                    hsz = (0.030, 0.030, 0.030)
                return off, amp, 0.0, 0.0, hsz

            self._green_plus_cfg = _sample_outpost_green(1.0)
            self._green_minus_cfg = _sample_outpost_green(-1.0)
        else:
            self._green_anchor_plus = np.array(self.world.meta["bases"]["plus_x"]["front_upper_armor"]["center"], dtype=np.float64)
            self._green_anchor_minus = np.array(self.world.meta["bases"]["minus_x"]["front_upper_armor"]["center"], dtype=np.float64)

            def _sample_green_motion(sign_x: float):
                dy0 = float(self.rng.uniform(-0.55, 0.55))
                dz0 = float(self.rng.uniform(0.10, 0.20))
                if abs(dy0) < 0.20:
                    dz0 = max(dz0, 0.145)
                dx0 = -sign_x * float(self.rng.uniform(-0.08, 0.18))
                off = np.array([dx0, dy0, dz0], dtype=np.float64)
                amp = np.array([0.0, float(self.rng.uniform(0.10, 0.24)), float(self.rng.uniform(0.015, 0.035))], dtype=np.float64)
                freq = float(self.rng.uniform(0.35, 0.85))
                phase = float(self.rng.uniform(0.0, 2.0 * math.pi))
                if hw.randomized:
                    sx = float(self.rng.uniform(0.032, 0.085))
                    sy = float(self.rng.uniform(0.032, 0.085))
                    sz = float(self.rng.uniform(0.032, 0.085))
                    hsz = (sx, sy, sz)
                else:
                    hsz = (0.055, 0.055, 0.055)
                return off, amp, freq, phase, hsz

            self._green_plus_cfg = _sample_green_motion(1.0)
            self._green_minus_cfg = _sample_green_motion(-1.0)
        if hw.randomized:
            self._green_rgb = (
                float(self.rng.uniform(0.02, 0.18)),
                float(self.rng.uniform(0.76, 1.00)),
                float(self.rng.uniform(0.04, 0.22)),
            )
        else:
            self._green_rgb = (0.10, 1.0, 0.15)

        # Apply sampled camera physical mounting + exposure + enemy red base side to GPU OpenGL renderer!
        if self.world.renderer is not None:
            self.world.renderer.add_vertical_boards = bool(self.cfg.add_vertical_boards)
            self.world.renderer.enable_green_beacon = bool(self.cfg.enable_green_beacon)
            self.world.renderer.enable_distractor_lights = (
                bool(self.cfg.enable_distractor_lights)
                if self.cfg.enable_distractor_lights is not None
                else bool(hw.cam_distractor_lights)
            )
            self.world.renderer.set_camera_extrinsics(
                hw.cam_offset_m, hw.cam_R_bc,
                exposure_scale=hw.cam_exposure_scale,
                bloom_gain=hw.cam_bloom_gain,
                target_base=self.target_base,
                target_color=self.cfg.target_color,
            )

        spawn_p = self.cfg.spawn_pos if self.cfg.spawn_pos is not None else tuple(preset_info["spawn_pos"])
        if self.cfg.spawn_euler_deg is not None:
            spawn_e = self.cfg.spawn_euler_deg
        else:
            yaw0 = (float(preset_info["spawn_yaw_deg"]) + (hw.launch_yaw_err_deg if hw.randomized else 0.0)) % 360.0
            spawn_e = (0.0, 0.0, yaw0)

        prof_int = self._resolve_profile_int()
        low_bat_v = float(self.cfg.low_battery_volts) if self.cfg.low_battery_volts is not None else float(hw.bat_low_land_v)
        imp_g = float(self.cfg.impact_fwd_decel_g) if self.cfg.impact_fwd_decel_g is not None else float(hw.impact_fwd_default_g)
        self.ctrl_handle = self.world.lib_ctrl.full_sim_ctrl_create(
            prof_int,
            float(self.cfg.strike_speed_m_s),
            float(self.cfg.cruise_speed_m_s),
            low_bat_v,
            imp_g,
            int(max(0, min(6, self.cfg.max_turtle_attempts))),
        )
        if not self.ctrl_handle:
            raise RuntimeError("full_sim_ctrl_create failed")
        self.apply_runtime_params()

        # Rigid body state (Arena Z-up meters, body FLU)
        self.p = np.array(spawn_p, dtype=np.float64)
        # Ensure ground/pad spawns sit cleanly on the actual local surface below (x, y)
        if self.cfg.spawn_pos is None:
            hit_g, d_g, n_g, _ = self.world.raycast(
                np.array([self.p[0], self.p[1], self.p[2] + 0.15], dtype=np.float64),
                np.array([0.0, 0.0, -1.0], dtype=np.float64),
                0.60,
            )
            if hit_g and n_g[2] > 0.70:
                z_surf = (self.p[2] + 0.15) - d_g
                if abs(self.p[2] - (z_surf + hw.half_thick_m)) < 0.20:
                    self.p[2] = z_surf + hw.half_thick_m + 0.001
        self.v = np.zeros(3, dtype=np.float64)
        self.q = euler_to_quat(*spawn_e)
        self.w = np.zeros(3, dtype=np.float64)
        # Check surface clearance below spawn point to detect airborne starts cleanly
        R0 = quat_to_R(self.q)
        hit_dn, d_dn, _, cat_dn = self.world.raycast(
            np.array([self.p[0], self.p[1], self.p[2] + 0.15], dtype=np.float64),
            np.array([0.0, 0.0, -1.0], dtype=np.float64),
            4.0,
        )
        init_agl = max(hw.half_thick_m, d_dn - 0.15) if hit_dn else self.p[2]
        is_airborne_start = init_agl > 0.25

        # Initial MTF02P sensor-to-surface slant distance
        ray_orig_0 = self.p + R0 @ hw.mtf_offset_m
        ray_dir_0 = -(R0 @ hw.mtf_R_bm)[:, 2]
        hit_mtf_0, d_mtf_0, _, cat_mtf_0 = self.world.raycast(ray_orig_0, ray_dir_0, hw.mtf_tof_max_m)

        self.T = (hw.mass_kg * 9.81) if is_airborne_start else 0.0
        self.surface_contact = not is_airborne_start
        self.gust_xy = np.zeros(2, dtype=np.float64)

        self.step_idx = 0
        self.t_s = 0.0
        self.now_ms = 0

        # Betaflight 2026.6.2 state machine
        self.human_arm = 1 if self.cfg.human_arm else 0
        self.human_override = 1 if self.cfg.human_override else 0
        self.camera_stalled = False
        self.bf_flags = 0
        if R0[2, 2] <= 0.70:
            self.bf_flags |= BF_FLAG_ANGLE
        self.fc_armed = 1 if (self.human_arm and self.bf_flags == 0) else 0
        self.fc_crashflip = 0
        self.fc_dwell_until_ms = 0
        self.fc_requested_mode = 0
        self.last_rc_throttle = 1000
        self.next_0x2f31_ms = 0

        # Mahony AHRS post-crash lag & post-impact transient decay
        self.ahrs_err_roll = 0.0
        self.ahrs_err_pitch = 0.0
        self.ahrs_err_tau_s = 1.5
        self.ahrs_quiet_since_ms: int | None = None

        # 2-state Markov burst vision dropout state
        self.cam_burst_until_ms: int = -1

        # Battery polling + 1 kHz pre-LPF IMU + timestamped telemetry delay+jitter buffer
        self.v_reported = self.battery.v_terminal
        self.next_bat_poll_ms = 0
        self.acc_pt1_g = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        self.impact_peak_g = 0.0
        self.impact_peak_ms = -1000
        self.fwd_decel_peak_g = 0.0
        self.fwd_decel_peak_ms = -1000
        # IMU telemetry delay FIFO: (deliver_ms, roll_deg, pitch_deg, yaw_deg, w_imu)
        r0_d, p0_d, y0_d = R_to_euler_deg(R0 @ hw.imu_R_bi)
        self.imu_last_deliver_ms = 0.0
        self.imu_latest_delivered = (r0_d, p0_d, y0_d, np.zeros(3, dtype=np.float64))
        self.imu_prev_delivered_w = np.zeros(3, dtype=np.float64)
        self.imu_queue: deque[tuple[float, float, float, float, np.ndarray]] = deque(
            [(0.0, r0_d, p0_d, y0_d, np.zeros(3, dtype=np.float64))]
        )

        # SC3336 camera pipeline delay FIFO (~3 frames = 42 ms matching real capture_age_ms=42.3ms!)
        cam_delay_len = max(1, hw.cam_pipeline_delay_frames + 1)
        self.cam_vis_queue: deque[tuple[int, int, float, float, float, float, FullSimVisionOut]] = deque(
            [(0, 0, 0.0, 0.0, 30.0, 0.0, FullSimVisionOut()) for _ in range(cam_delay_len)],
            maxlen=cam_delay_len,
        )

        # MTF02P 49 Hz schedule + delayed flow buffer + dark-floor fq=0 burst state
        self.next_mtf_ms = 0.0
        self.last_mtf_ms = -20
        self.flow_history: list[tuple[float, float, float]] = []
        self.flow_dark_until_ms = -1
        self.last_tof_valid = bool(hit_mtf_0)
        self.last_tof_m = max(hw.mtf_tof_min_m, d_mtf_0) if hit_mtf_0 else hw.mtf_tof_max_m
        self.last_valid_tof_m = self.last_tof_m if hit_mtf_0 else max(hw.mtf_tof_min_m, init_agl)
        self.last_tof_cat = cat_mtf_0 if hit_mtf_0 else (cat_dn if hit_dn else -1)
        self.last_flow_quality = hw.mtf_flow_q_bright

        # DPS310 barometer state (noise + drift + propwash suction + ground-effect depression)
        self.baro_offset_m = float(self.rng.uniform(-2.0, 2.0)) if hw.randomized else 0.0
        self.baro_drift_accum_m = 0.0
        self.baro_prev_T = self.T
        self.baro_suction_m = 0.0
        self.baro_alt_lpf = float(self.p[2]) + self.baro_offset_m
        self.baro_prev_alt_lpf = self.baro_alt_lpf
        self.baro_alt_meas = self.baro_alt_lpf
        self.baro_vario_meas = 0.0

        # 4-motor X-quad mixer, saturation, yaw_spin_recovery & 2047 ESC desync state
        self.motors_out = np.full(4, hw.motor_idle, dtype=np.float64)
        self.motor_pin_ms = np.zeros(4, dtype=np.float64)
        self.motor_sat_steps = 0
        self.motor_armed_steps = 0
        self.esc_desync_until_ms = -1
        self.esc_desync_motor = -1
        self.esc_desync_count = 0
        self.yaw_spin_until_ms = -1

        init_cmd_T = (hw.mass_kg * 9.81) if (is_airborne_start and self.fc_armed) else 0.0
        self.cmd_last_deliver_ms = 0.0
        self.cmd_latest_exec = (init_cmd_T, np.zeros(3), 0, 1500, 1500)
        self.cmd_queue: deque[tuple[float, float, np.ndarray, int, int, int]] = deque(
            [(0.0, init_cmd_T, np.zeros(3), 0, 1500, 1500)]
        )

        # Telemetry & event logs
        self.last_out = FullSimStepOut()
        self.last_vis = FullSimVisionOut()
        self.last_rgb: np.ndarray | None = None
        self.states_visited: list[str] = []
        self.events: list[dict[str, Any]] = []
        self.base_hits: list[dict[str, Any]] = []
        self.base_miss_hits: list[dict[str, Any]] = []
        self.obstacle_hits: list[dict[str, Any]] = []
        self.last_hit_event_ms = -1000
        self.trajectory: list[list[float]] = [[float(self.p[0]), float(self.p[1]), float(self.p[2])]]

    def _get_outpost_armors_at(self, okey: str, theta_rad: float) -> list[dict[str, Any]]:
        """Compute exact world-frame center, outward normal, and tangential velocity of all 3 outpost armors."""
        om = self.outpost_meta.get(okey)
        if not om:
            return []
        ax, ay = float(om["axis_xy"][0]), float(om["axis_xy"][1])
        c_t, s_t = math.cos(theta_rad), math.sin(theta_rad)
        out: list[dict[str, Any]] = []
        for arm in om.get("armors", []):
            c0 = arm["center"]
            n0 = arm["normal"]
            lx, ly, lz = float(c0[0]) - ax, float(c0[1]) - ay, float(c0[2])
            wx = ax + c_t * lx - s_t * ly
            wy = ay + s_t * lx + c_t * ly
            wnx = c_t * float(n0[0]) - s_t * float(n0[1])
            wny = s_t * float(n0[0]) + c_t * float(n0[1])
            wnz = float(n0[2])
            nrm = np.array([wnx, wny, wnz], dtype=np.float64)
            nl = float(np.linalg.norm(nrm))
            if nl > 1e-6:
                nrm /= nl
            # Plate tangential velocity: omega x r_xy
            vx = -self.outpost_omega_rad_s * (wy - ay)
            vy = self.outpost_omega_rad_s * (wx - ax)
            out.append({
                "name": str(arm.get("name", "")),
                "center": np.array([wx, wy, lz], dtype=np.float64),
                "normal": nrm,
                "vel": np.array([vx, vy, 0.0], dtype=np.float64),
                "width_m": float(arm.get("width_m", self.armor_hit_width_m)),
                "height_m": float(arm.get("height_m", self.armor_hit_height_m)),
            })
        return out

    def _classify_target_armor_hit(
        self, cat: int, n_hit: np.ndarray, hw: SampledDroneHardware
    ) -> tuple[bool, bool, np.ndarray, tuple[float, float, float], str]:
        """Check whether a collision contact point lands inside a target armor plate (Base or rotating Outpost).

        Returns (is_target_struct, is_armor_hit, contact_pos, (d_n, d_lat, d_z), miss_tag).
        """
        # Surface contact point on the drone's collision ellipsoid along the hit normal
        p_contact = self.p - np.array(
            [hw.half_box_m * n_hit[0], hw.half_box_m * n_hit[1], hw.half_thick_m * n_hit[2]],
            dtype=np.float64,
        )

        if self.target_type == "outpost":
            target_cats = (
                (CAT_OUTPOST_PLUS_X, CAT_OUTPOST_PLUS_X_ARMOR)
                if self.target_outpost == "plus_x"
                else (CAT_OUTPOST_MINUS_X, CAT_OUTPOST_MINUS_X_ARMOR)
            )
            is_target_struct = cat in target_cats
            armors = self._get_outpost_armors_at(self.target_outpost, self.outpost_angle_rad)
            best_dist = 1e9
            best_offs = (0.0, 0.0, 0.0)
            best_hit = False
            best_miss_tag = "非装甲"
            half_w = 0.5 * self.armor_hit_width_m
            half_h = 0.5 * self.armor_hit_height_m

            for arm in armors:
                c_arm = arm["center"]
                n_arm = arm["normal"]
                lat_arm = np.cross(np.array([0.0, 0.0, 1.0], dtype=np.float64), n_arm)
                ln = float(np.linalg.norm(lat_arm))
                if ln > 1e-6:
                    lat_arm /= ln
                up_arm = np.cross(n_arm, lat_arm)
                un = float(np.linalg.norm(up_arm))
                if un > 1e-6:
                    up_arm /= un
                rel = p_contact - c_arm
                d_n = float(np.dot(rel, n_arm))
                d_lat = float(np.dot(rel, lat_arm))
                d_up = float(np.dot(rel, up_arm))
                facing = float(np.dot(n_hit, n_arm))
                dist_k = float(np.linalg.norm(rel))

                in_depth = -0.065 <= d_n <= 0.065
                in_lat = abs(d_lat) <= half_w
                in_up = abs(d_up) <= half_h
                hit_k = bool(is_target_struct and facing > 0.45 and in_depth and in_lat and in_up)

                if hit_k:
                    return True, True, p_contact, (d_n, d_lat, d_up), f"outpost_{arm['name']}"
                if dist_k < best_dist:
                    best_dist = dist_k
                    best_offs = (d_n, d_lat, d_up)
                    miss_parts: list[str] = []
                    if is_target_struct:
                        if cat not in (CAT_OUTPOST_PLUS_X_ARMOR, CAT_OUTPOST_MINUS_X_ARMOR) and (facing <= 0.45 or not in_depth):
                            miss_parts.append("撞立柱/支架")
                        else:
                            if d_up < -half_h:
                                miss_parts.append("偏下")
                            elif d_up > half_h:
                                miss_parts.append("偏上")
                            if abs(d_lat) > half_w:
                                miss_parts.append("偏侧")
                            if facing <= 0.45 or not in_depth:
                                miss_parts.append("非正面装甲")
                    best_miss_tag = "/".join(miss_parts) if miss_parts else "非装甲"

            return is_target_struct, best_hit, p_contact, best_offs, best_miss_tag

        target_cats = (
            (CAT_BASE_PLUS_X, CAT_BASE_PLUS_X_ARMOR)
            if self.target_base == "plus_x"
            else (CAT_BASE_MINUS_X, CAT_BASE_MINUS_X_ARMOR)
        )
        is_target_base = cat in target_cats
        n_arm = self.target_armor_normal
        up_arm = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        lat_arm = np.cross(up_arm, n_arm)
        lat_norm = float(np.linalg.norm(lat_arm))
        if lat_norm > 1e-6:
            lat_arm = lat_arm / lat_norm

        rel = p_contact - self.target_armor_center
        d_n = float(np.dot(rel, n_arm))
        d_lat = float(np.dot(rel, lat_arm))
        d_z = float(rel[2])
        facing = float(np.dot(n_hit, n_arm))

        half_w = 0.5 * self.armor_hit_width_m
        half_h = 0.5 * self.armor_hit_height_m
        # Front armor depth spans CAD sloped face (-0.043..+0.066m) & vertical board (+0.055m)
        in_depth = -0.075 <= d_n <= 0.085
        in_lat = abs(d_lat) <= half_w
        in_z = abs(d_z) <= half_h
        is_armor_hit = bool(is_target_base and facing > 0.55 and in_depth and in_lat and in_z)

        miss_parts_b: list[str] = []
        if not is_armor_hit and is_target_base:
            if d_z < -half_h:
                miss_parts_b.append("偏下")
            elif d_z > half_h:
                miss_parts_b.append("偏上")
            if abs(d_lat) > half_w:
                miss_parts_b.append("偏侧")
            if facing <= 0.55 or not in_depth:
                miss_parts_b.append("非正面装甲")
        if is_armor_hit:
            return is_target_base, True, p_contact, (d_n, d_lat, d_z), "base_front_upper"
        miss_tag = "/".join(miss_parts_b) if miss_parts_b else "非装甲"
        return is_target_base, is_armor_hit, p_contact, (d_n, d_lat, d_z), miss_tag

    def _throttle_u_to_thrust(self, u_raw: float, voltage: float) -> float:
        hw = self.hw_real
        assert hw is not None
        u = float(np.clip(u_raw, 0.0, 1.0))
        f_lo = hw.plant_c1 * hw.lo_u + hw.plant_c2 * hw.lo_u * hw.lo_u
        f_hi = hw.plant_c1 * hw.hi_u + hw.plant_c2 * hw.hi_u * hw.hi_u
        if u < hw.lo_u:
            f_ref = u * (f_lo / hw.lo_u)
        elif u > hw.hi_u:
            f_ref = f_hi + (u - hw.hi_u) * ((hw.tail_full_thrust_n - f_hi) / (1.0 - hw.hi_u))
        else:
            f_ref = hw.plant_c1 * u + hw.plant_c2 * u * u
        # hw.ref_v is pack reference voltage (7.6 V on V2 2S, 3.5 V on V1 1S), matching thrust_map.h
        return float(f_ref * (voltage / hw.ref_v) ** 2 * hw.thrust_scale)

    def _rc_throttle_to_thrust(self, rc_us: int, voltage: float) -> float:
        return self._throttle_u_to_thrust((rc_us - 1000.0) / 1000.0, voltage)

    def inject_crash_invert(self) -> None:
        hw = self.hw_real
        assert hw is not None
        _, _, yaw = R_to_euler_deg(quat_to_R(self.q))
        self.q = euler_to_quat(172.0, -10.0, yaw)
        self.w = np.array([3.2, -1.5, 0.8], dtype=np.float64)
        self.v[2] = min(self.v[2], -1.8)
        self.T = 0.0
        self.bf_flags |= BF_FLAG_CRASH_DETECTED
        self.ahrs_err_roll = hw.imu_ahrs_post_crash_err_deg
        self.ahrs_err_pitch = -0.65 * hw.imu_ahrs_post_crash_err_deg
        self.events.append({"t_s": round(self.t_s, 2), "event": "fault_inject_invert"})

    def inject_low_battery(self) -> None:
        assert self.battery is not None
        self.battery.force_low_soc(0.06)
        self.events.append({"t_s": round(self.t_s, 2), "event": "fault_inject_low_battery_soc6pct"})

    def _estimate_surface_flow_quality(self, hit_cat: int) -> int:
        hw = self.hw_real
        assert hw is not None
        # Dark shadows near central tower base or dark black surfaces reduce optical flow quality
        near_tower_shadow = (abs(self.p[0]) < 2.1 and abs(self.p[1]) < 2.1 and self.p[2] < 1.55)
        if hit_cat in (CAT_TOWER, CAT_BASE_PLUS_X_ARMOR, CAT_BASE_MINUS_X_ARMOR) or near_tower_shadow:
            q_mean = hw.mtf_flow_q_shadow
        else:
            q_mean = hw.mtf_flow_q_bright
        return int(np.clip(round(q_mean + float(self.rng.normal(0.0, 8.0))), 20, 255))

    def step(self) -> dict[str, Any]:
        """Advance simulation by one 70 Hz onboard control period (14.286 ms / 12 physics substeps)."""
        hw = self.hw_real
        bat = self.battery
        assert hw is not None and bat is not None

        self.t_s = self.step_idx * self.dt_ctrl
        self.now_ms = int(round(self.t_s * 1000.0))
        now_ms = self.now_ms

        # Advance Outpost middle 3-armor rotation (RMUC rule: constant 0.8*pi rad/s)
        self.outpost_angle_rad = self.outpost_theta0_rad + self.outpost_omega_rad_s * self.t_s
        self.world.set_outpost_angles(self.outpost_angle_rad, self.outpost_angle_rad)

        R = quat_to_R(self.q)
        cos_tilt_true = float(R[2, 2])
        upright = cos_tilt_true >= 0.82

        # True IMU sample with physical IMU mounting error, gyro bias, BMI270 noise, and telemetry delay+jitter
        R_imu_w = R @ hw.imu_R_bi
        roll_i, pitch_i, yaw_i = R_to_euler_deg(R_imu_w)
        w_imu = hw.imu_R_bi.T @ self.w + hw.imu_gyro_bias_rad_s
        if self.fc_armed:
            w_imu = w_imu + self.rng.normal(0.0, hw.imu_gyro_noise_rad_s)
        imu_jit = float(self.rng.uniform(-hw.imu_jitter_ms, hw.imu_jitter_ms)) if hw.imu_jitter_ms > 0.0 else 0.0
        imu_deliver = max(self.imu_last_deliver_ms + 0.5, float(now_ms) + max(0.0, hw.imu_delay_ms + imu_jit))
        self.imu_last_deliver_ms = imu_deliver
        self.imu_queue.append((imu_deliver, roll_i + self.ahrs_err_roll, pitch_i + self.ahrs_err_pitch, yaw_i, w_imu))
        while self.imu_queue and self.imu_queue[0][0] <= float(now_ms) + 1e-6:
            _, r_d, p_d, y_d, w_d = self.imu_queue.popleft()
            self.imu_prev_delivered_w = self.imu_latest_delivered[3]
            self.imu_latest_delivered = (r_d, p_d, y_d, w_d)
        roll_meas, pitch_meas, yaw_deg, w_meas = self.imu_latest_delivered

        # 1. Betaflight 2026.6.2 Mahony AHRS convergence & arming/interlock state machine
        if not self.fc_armed and float(np.linalg.norm(self.w)) < 0.262:
            if self.ahrs_quiet_since_ms is None:
                self.ahrs_quiet_since_ms = now_ms
            elif now_ms - self.ahrs_quiet_since_ms >= 250:
                decay = math.exp(-self.dt_ctrl / 0.14)
                self.ahrs_err_roll *= decay
                self.ahrs_err_pitch *= decay
        else:
            self.ahrs_quiet_since_ms = None
            if self.fc_armed and cos_tilt_true > 0.55:
                tau_ahrs = max(0.25, self.ahrs_err_tau_s)
                self.ahrs_err_roll *= math.exp(-self.dt_ctrl / tau_ahrs)
                self.ahrs_err_pitch *= math.exp(-self.dt_ctrl / tau_ahrs)

        interlock_ok = 1 if (self.human_arm and self.human_override) else 0
        if not self.human_arm:
            self.fc_requested_mode = 0
            self.fc_crashflip = 0
            self.fc_armed = 0
            self.bf_flags &= ~(BF_FLAG_ARM_SWITCH | BF_FLAG_CRASH_DETECTED | BF_FLAG_CRASHFLIP)
        elif not interlock_ok:
            self.fc_requested_mode = 0
            if self.fc_crashflip:
                self.fc_crashflip = 0
                self.fc_armed = 0
            if not self.fc_armed and upright:
                self.bf_flags &= ~(BF_FLAG_ANGLE | BF_FLAG_ARM_SWITCH | BF_FLAG_CRASH_DETECTED | BF_FLAG_CRASHFLIP)
                self.fc_armed = 1
        else:
            if self.fc_armed:
                if self.fc_requested_mode == 2 or (self.fc_requested_mode == 1 and not self.fc_crashflip):
                    self.fc_armed = 0
                    self.fc_crashflip = 0
                    self.fc_dwell_until_ms = now_ms + 150
                elif self.fc_crashflip and self.fc_requested_mode != 1:
                    self.fc_armed = 0
                    self.fc_crashflip = 0
                    self.fc_dwell_until_ms = now_ms + 150
            else:
                if not upright and self.fc_requested_mode != 1:
                    self.bf_flags |= BF_FLAG_ANGLE
                else:
                    self.bf_flags &= ~BF_FLAG_ANGLE
                if self.last_rc_throttle > 1050:
                    self.bf_flags |= BF_FLAG_THROTTLE
                else:
                    self.bf_flags &= ~BF_FLAG_THROTTLE
                if self.fc_dwell_until_ms == 0 and (self.bf_flags & (BF_FLAG_CRASHFLIP | BF_FLAG_CRASH_DETECTED)):
                    self.fc_dwell_until_ms = now_ms + 150
                if self.fc_dwell_until_ms != 0 and now_ms >= self.fc_dwell_until_ms:
                    self.bf_flags &= ~(BF_FLAG_CRASHFLIP | BF_FLAG_CRASH_DETECTED)
                recoverable_mask = (BF_FLAG_ARM_SWITCH | BF_FLAG_ANGLE | BF_FLAG_THROTTLE |
                                    BF_FLAG_CRASHFLIP | BF_FLAG_CRASH_DETECTED)
                clear_mask = (BF_FLAG_ARM_SWITCH | BF_FLAG_CRASHFLIP | BF_FLAG_CRASH_DETECTED)
                ignore_companion = (self.bf_flags & ~recoverable_mask) == 0
                if self.fc_requested_mode != 2 and (self.fc_dwell_until_ms == 0 or now_ms >= self.fc_dwell_until_ms) and (self.bf_flags & ~clear_mask) == 0:
                    self.bf_flags &= ~BF_FLAG_ARM_SWITCH
                if self.bf_flags != 0 and not ignore_companion:
                    self.bf_flags |= BF_FLAG_ARM_SWITCH
                if self.fc_requested_mode != 2 and (self.fc_dwell_until_ms == 0 or now_ms >= self.fc_dwell_until_ms) and self.bf_flags == 0:
                    self.fc_crashflip = 1 if self.fc_requested_mode == 1 else 0
                    self.fc_armed = 1
                    self.fc_dwell_until_ms = 0

        # 2. GPU SC3336 Camera Rendering -> REAL compiled C vision_detect_nv12() -> Pipeline Delay Queue
        if not self.camera_stalled and self.world.renderer is not None:
            if self.cfg.enable_green_beacon:
                def _eval_green(anchor, gcfg):
                    off, amp, freq, phase, _ = gcfg
                    delta = off + amp * np.array([0.0, math.sin(freq * self.t_s + phase), math.cos(0.7 * freq * self.t_s + phase)])
                    norm = float(np.linalg.norm(delta))
                    if norm > 0.94:
                        delta = delta * (0.94 / norm)
                    return anchor + delta
                self.world.renderer.set_green_beacon_positions(
                    _eval_green(self._green_anchor_plus, self._green_plus_cfg),
                    _eval_green(self._green_anchor_minus, self._green_minus_cfg),
                    plus_half_size=self._green_plus_cfg[4],
                    minus_half_size=self._green_minus_cfg[4],
                    rgb=self._green_rgb,
                )
            w_norm = float(np.linalg.norm(self.w))
            blur_px = 3.2 if w_norm > 4.0 else (1.8 if w_norm > hw.cam_motion_blur_thresh else 0.0)
            rgb, nv12 = self.world.renderer.render_rgb_and_nv12(
                self.p, R,
                add_noise_sigma=hw.cam_noise_sigma,
                motion_blur_px=blur_px,
                rng=self.rng,
            )
            self.last_rgb = rgb
            # Two-state Markov burst vision dropout/stall (70..260 ms) + independent frame drop
            in_burst_drop = now_ms < self.cam_burst_until_ms
            if (not in_burst_drop) and hw.randomized and hw.cam_burst_enter_prob > 0.0:
                if self.rng.random() < hw.cam_burst_enter_prob * hw.randomization_strength:
                    dur_ms = float(self.rng.uniform(hw.cam_burst_min_ms, hw.cam_burst_max_ms))
                    self.cam_burst_until_ms = now_ms + int(round(dur_ms))
                    in_burst_drop = True
            if in_burst_drop or (self.rng.random() < hw.cam_frame_drop_prob):
                vout_now = FullSimVisionOut()
                self.cam_vis_queue.append((0, 0, 0.0, 0.0, 30.0, 0.0, vout_now))
            else:
                vout_now = self.world.detect_vision_nv12(nv12, float(w_norm), float(now_ms))
                if vout_now.valid and vout_now.geometry_valid:
                    self.cam_vis_queue.append((
                        1, 1, float(vout_now.uv[0]), float(vout_now.uv[1]),
                        float(vout_now.range_m), float(vout_now.lamp_length_px), vout_now
                    ))
                else:
                    self.cam_vis_queue.append((1, 0, 0.0, 0.0, 30.0, 0.0, vout_now))
            vis_new_frame, vis_valid, vis_u, vis_v, vis_range, vis_lamp_px, vout_del = self.cam_vis_queue[0]
            self.last_vis = vout_del
        else:
            vis_new_frame, vis_valid, vis_u, vis_v, vis_range, vis_lamp_px = 0, 0, 0.0, 0.0, 30.0, 0.0
            self.last_vis = FullSimVisionOut()

        # 3. Real 3D MTF02P ToF Raycast (with mounting offset/tilt + spikes) + 49 Hz Optical Flow
        range_new = 0
        flow_new = 0
        range_mm = 0
        range_q = 0
        flow_rx = 0.0
        flow_ry = 0.0
        flow_q = 0
        flow_dt_ms = 20
        if now_ms >= self.next_mtf_ms:
            flow_dt_ms = int(np.clip(now_ms - self.last_mtf_ms, 10, 40)) if self.last_mtf_ms >= 0 else 20
            self.last_mtf_ms = now_ms
            jitter = float(self.rng.uniform(-hw.mtf_jitter_ms, hw.mtf_jitter_ms))
            self.next_mtf_ms = now_ms + max(10.0, hw.mtf_period_ms + jitter)

            R_mtf_w = R @ hw.mtf_R_bm
            ray_dir = -R_mtf_w[:, 2]
            ray_orig = self.p + R @ hw.mtf_offset_m
            hit, hit_d, _, hit_cat = self.world.raycast(ray_orig, ray_dir, hw.mtf_tof_max_m)
            if not hit and ray_dir[2] > 0.35:
                ceil_d = (hw.ceiling_z_m - ray_orig[2]) / ray_dir[2]
                if 0.08 < ceil_d < hw.mtf_tof_max_m:
                    hit, hit_d, hit_cat = True, ceil_d, -1

            if hit and (hw.mtf_tof_dropout_below_m <= 0.0 or hit_d >= hw.mtf_tof_dropout_below_m):
                true_slant = max(hw.mtf_tof_min_m, hit_d)
                self.last_tof_valid = True
                self.last_tof_m = true_slant
                self.last_valid_tof_m = true_slant
                self.last_tof_cat = hit_cat
                meas_m = true_slant + float(self.rng.normal(0.0, hw.mtf_tof_noise_m))
                # Realistic occasional ToF spike/outlier (tests vertical_estimator.c outlier rejection)
                if self.rng.random() < hw.mtf_tof_outlier_prob:
                    meas_m = float(self.rng.uniform(0.08, 0.30))
                range_mm = int(round(meas_m * 1000.0))
                range_mm = max(15, min(int(hw.mtf_tof_max_m * 1000), range_mm))
                range_q = 1
                range_new = 1
            else:
                self.last_tof_valid = False
                self.last_tof_m = hw.mtf_tof_max_m
                self.last_tof_cat = -1
                range_mm = 0
                range_q = 0
                range_new = 1

            clr_vert = self.last_tof_m * max(0.35, cos_tilt_true) if range_q > 0 else 0.0
            if cos_tilt_true > 0.65 and clr_vert >= 0.07 and range_q > 0:
                flow_delay_idx = max(1, int(round(hw.mtf_flow_delay_ms / (self.dt_ctrl * 1000.0))))
                if len(self.flow_history) >= flow_delay_idx:
                    fx_d, fy_d, _ = self.flow_history[-flow_delay_idx]
                else:
                    v_mtf_b = R.T @ self.v + np.cross(self.w, hw.mtf_offset_m)
                    v_mtf_m = hw.mtf_R_bm.T @ v_mtf_b
                    w_mtf_m = hw.mtf_R_bm.T @ self.w
                    clr = max(0.08, clr_vert)
                    fx_d = (v_mtf_m[1] / clr + w_mtf_m[0]) * hw.mtf_scale_y
                    fy_d = (-v_mtf_m[0] / clr + w_mtf_m[1]) * hw.mtf_scale_x
                if hw.mtf_flow_quantize:
                    q_step = math.radians(1.0 / hw.mtf_counts_per_deg) / (hw.mtf_period_ms * 1e-3)
                    flow_rx = round((fx_d + float(self.rng.normal(0.0, hw.mtf_flow_noise_rad_s))) / q_step) * q_step
                    flow_ry = round((fy_d + float(self.rng.normal(0.0, hw.mtf_flow_noise_rad_s))) / q_step) * q_step
                else:
                    flow_rx = float(fx_d + self.rng.normal(0.0, hw.mtf_flow_noise_rad_s))
                    flow_ry = float(fy_d + self.rng.normal(0.0, hw.mtf_flow_noise_rad_s))
                flow_q = self._estimate_surface_flow_quality(hit_cat)
                # Center-tower dark shadow / low-texture optical flow dropout (including real V2 dark-floor fq=0 bursts)
                near_tower_dark = (abs(self.p[0]) < 1.85 and abs(self.p[1]) < 1.85 and self.p[2] < 1.35)
                if now_ms < self.flow_dark_until_ms:
                    flow_q = 0
                elif hw.randomized and hw.mtf_flow_dark_dropout_prob > 0.0:
                    p_dark = hw.mtf_flow_dark_dropout_prob * hw.randomization_strength * (2.5 if near_tower_dark else 0.35)
                    if self.rng.random() < p_dark:
                        self.flow_dark_until_ms = now_ms + int(self.rng.uniform(100.0, 320.0))
                        flow_q = 0
                if flow_q > 0 and near_tower_dark and hw.randomized and self.rng.random() < 0.25 * hw.randomization_strength:
                    flow_q = int(self.rng.integers(12, 34))
                self.last_flow_quality = flow_q
                flow_new = 1

        # 4. 40 Hz 0x2F31 v2 mission telemetry (accel + peak-hold + DPS310 baro) + 150 ms battery poll
        if now_ms >= self.next_bat_poll_ms:
            self.v_reported = bat.v_terminal
            self.next_bat_poll_ms = now_ms + hw.bat_poll_ms
        mission_telem_new = 0
        baro_valid_step = 0
        if now_ms >= self.next_0x2f31_ms:
            self.next_0x2f31_ms = now_ms + int(round(max(10.0, hw.baro_period_ms)))
            mission_telem_new = 1
            if hw.baro_enabled and not self.cfg.disable_baro:
                dt_b = max(0.01, hw.baro_period_ms * 1e-3)
                mg = hw.mass_kg * 9.81
                self.baro_drift_accum_m += hw.baro_drift_m_s * dt_b
                dT_dt = max(0.0, (self.T - self.baro_prev_T) / dt_b)
                self.baro_prev_T = self.T
                suction_tgt = 0.0
                propwash_off = 0.0
                ge_baro = 0.0
                if self.fc_armed and self.T > 0.15:
                    propwash_off = hw.baro_hover_propwash_m * min(1.5, self.T / max(0.2, mg))
                    suction_tgt = hw.baro_punch_suction_gain * min(
                        2.5, dT_dt / 4.0 + max(0.0, self.T / max(0.2, mg) - 1.25)
                    )
                    agl_b = (self.last_tof_m * max(0.35, cos_tilt_true)) if (self.last_tof_valid and cos_tilt_true > 0.35) else 2.0
                    ge_baro = hw.baro_ground_effect_offset_m * max(
                        0.0, 1.0 - agl_b / max(0.05, hw.baro_ground_effect_height_m)
                    )
                self.baro_suction_m += min(1.0, dt_b / 0.12) * (suction_tgt - self.baro_suction_m)
                raw_baro = (
                    float(self.p[2]) + self.baro_offset_m + self.baro_drift_accum_m
                    + propwash_off + self.baro_suction_m + ge_baro
                    + float(self.rng.normal(0.0, hw.baro_noise_m))
                )
                self.baro_prev_alt_lpf = self.baro_alt_lpf
                self.baro_alt_lpf += 0.55 * (raw_baro - self.baro_alt_lpf)
                self.baro_alt_meas = self.baro_alt_lpf
                self.baro_vario_meas = float(np.clip((self.baro_alt_lpf - self.baro_prev_alt_lpf) / dt_b, -6.0, 6.0))
                baro_valid_step = 1
        if now_ms - self.impact_peak_ms > 120:
            self.impact_peak_g = 0.0
        if now_ms - self.fwd_decel_peak_ms > 120:
            self.fwd_decel_peak_g = 0.0

        # 5. Call ACTUAL compiled onboard C unified autopilot core (100% shared with real drone)
        out = FullSimStepOut()
        rc = self.world.lib_ctrl.full_sim_ctrl_step(
            self.ctrl_handle, now_ms,
            self.human_arm, self.human_override, self.fc_armed, self.fc_crashflip,
            interlock_ok, mission_telem_new,
            roll_meas, pitch_meas, yaw_deg,
            float(w_meas[0]), float(w_meas[1]), float(w_meas[2]),
            float(self.acc_pt1_g[0]), float(self.acc_pt1_g[1]), float(self.acc_pt1_g[2]),
            float(self.impact_peak_g), float(self.fwd_decel_peak_g), float(self.v_reported),
            0 if self.cfg.disable_mtf_tof else range_new,
            0 if self.cfg.disable_mtf_tof else range_mm,
            0 if self.cfg.disable_mtf_tof else range_q,
            0 if self.cfg.disable_mtf_flow else flow_new,
            0.0 if self.cfg.disable_mtf_flow else flow_rx,
            0.0 if self.cfg.disable_mtf_flow else flow_ry,
            0 if self.cfg.disable_mtf_flow else flow_q,
            flow_dt_ms,
            vis_new_frame, 1 if self.camera_stalled else 0,
            ctypes.byref(self.last_vis),
            baro_valid_step, float(self.baro_alt_meas), float(self.baro_vario_meas),
            1 if hw.rc_direct_ctrl_enabled else 0,
            float(hw.imu_delay_ms), float(hw.imu_gyro_delay_ms),
            float(hw.mtf_flow_delay_ms), float(hw.mtf_calib_yaw_deg),
            ctypes.byref(out),
        )
        if rc != 0:
            raise RuntimeError(f"full_sim_ctrl_step failed at t={self.t_s:.2f}s")
        self.last_out = out

        st_name = out.state_name.decode("utf-8", errors="ignore") or f"STATE_{out.state}"
        if not self.states_visited or self.states_visited[-1] != st_name:
            self.states_visited.append(st_name)
            self.events.append({
                "t_s": round(self.t_s, 2),
                "event": f"state:{st_name}",
                "reason": out.reason.decode("utf-8", errors="ignore"),
            })
        if mission_telem_new and interlock_ok:
            self.fc_requested_mode = out.fc_mode

        if interlock_ok and out.rc_valid and self.fc_armed:
            self.last_rc_throttle = int(out.semantic_rc[3])
            if out.use_raw_sticks:
                T_cmd = 0.0
                w_cmd = np.zeros(3)
                raw_roll = int(out.semantic_rc[0])
                raw_pitch = int(out.semantic_rc[1])
            elif out.direct_ctrl_active:
                T_cmd = self._throttle_u_to_thrust(float(out.direct_throttle), bat.v_terminal)
                w_cmd = np.array([
                    float(out.direct_rates[0]),
                    float(out.direct_rates[1]),
                    float(out.direct_rates[2]),
                ], dtype=np.float64)
                raw_roll = 1500
                raw_pitch = 1500
            else:
                T_cmd = self._rc_throttle_to_thrust(int(out.semantic_rc[3]), bat.v_terminal)
                w_cmd = np.array([
                    out.applied_action[1] * hw.max_rate_rad_s,
                    out.applied_action[2] * hw.max_rate_rad_s,
                    out.applied_action[3] * hw.max_rate_rad_s,
                ], dtype=np.float64)
                raw_roll = 1500
                raw_pitch = 1500
        else:
            self.last_rc_throttle = 1000
            T_cmd = 0.0
            w_cmd = np.zeros(3)
            raw_roll = 1500
            raw_pitch = 1500

        rc_jit = float(self.rng.uniform(-hw.rc_cmd_jitter_ms, hw.rc_cmd_jitter_ms)) if hw.rc_cmd_jitter_ms > 0.0 else 0.0
        cmd_deliver = max(self.cmd_last_deliver_ms + 0.5, float(now_ms) + max(0.0, hw.rc_cmd_delay_ms + rc_jit))
        self.cmd_last_deliver_ms = cmd_deliver
        self.cmd_queue.append((cmd_deliver, T_cmd, w_cmd, self.fc_crashflip, raw_roll, raw_pitch))
        while self.cmd_queue and self.cmd_queue[0][0] <= float(now_ms) + 1e-6:
            _, t_e, w_e, fl_e, fr_e, fp_e = self.cmd_queue.popleft()
            self.cmd_latest_exec = (t_e, w_e, fl_e, fr_e, fp_e)
        T_exec, w_exec, flip_exec, flip_roll_rc, flip_pitch_rc = self.cmd_latest_exec

        # Ornstein-Uhlenbeck wind gusts
        a_gust = math.exp(-self.dt_ctrl / 1.5)
        self.gust_xy = a_gust * self.gust_xy + math.sqrt(max(0.0, 1.0 - a_gust * a_gust)) * hw.gust_std_m_s * self.rng.normal(0.0, 1.0, 2)
        wind_w = np.array([hw.wind_xy_m_s[0] + self.gust_xy[0], hw.wind_xy_m_s[1] + self.gust_xy[1], 0.0], dtype=np.float64)

        # Persistent CG/motor-asymmetry trim bias (matches real v11 +1.8 deg roll bias!)
        cg_pitch_deg = math.degrees(math.atan2(hw.cg_offset_m[0], max(0.04, hw.wheelbase_m))) * 0.45
        cg_roll_deg = -math.degrees(math.atan2(hw.cg_offset_m[1], max(0.04, hw.wheelbase_m))) * 0.45
        bias_a_b = np.array([
            9.81 * math.sin(math.radians(hw.trim_pitch_deg + cg_pitch_deg)),
            -9.81 * math.sin(math.radians(hw.trim_roll_deg + cg_roll_deg)),
            0.0,
        ], dtype=np.float64)

        # 6. High-rate 840 Hz 6-DoF rigid-body dynamics + 3D RMUC2027 BVH collision!
        g_world = np.array([0.0, 0.0, -9.81], dtype=np.float64)
        h = self.dt_ctrl / self.n_sub
        k_T = min(1.0, h / max(1e-4, hw.tau_thrust_s))
        k_w = min(1.0, h / max(1e-4, hw.tau_rate_s))

        # Voltage-capped max physical thrust + 4-motor X-quad mixer saturation,
        # optional yaw_spin_recovery, and 2047 ESC desync model (Bugs #008 & #011).
        max_T_now = hw.max_thrust_n * (bat.v_terminal / hw.ref_v) ** 2 * hw.thrust_scale
        max_T_lim = max_T_now * min(1.0, max(0.5, hw.motor_output_limit)) ** 1.65
        T_exec = min(T_exec, max_T_lim)
        w_eff = w_exec.copy()
        desync_alpha = np.zeros(3, dtype=np.float64)

        if self.fc_armed and not flip_exec and max_T_now > 0.2 and T_exec > 0.05:
            self.motor_armed_steps += 1
            # Invert approximate thrust fraction to motor throttle u in [motor_idle, 1.0]
            u_thr = float(np.clip(math.sqrt(max(0.0, T_exec / max_T_now)), hw.motor_idle, 1.0))
            cg_roll_u = float(np.clip((hw.cg_offset_m[1] / max(0.04, hw.wheelbase_m)) * 2.0, -0.18, 0.18))
            cg_pitch_u = float(np.clip(-(hw.cg_offset_m[0] / max(0.04, hw.wheelbase_m)) * 2.0, -0.18, 0.18))
            e_w = w_exec - self.w
            u_r = float(np.clip(cg_roll_u + 0.075 * e_w[0], -0.45, 0.45))
            u_p = float(np.clip(cg_pitch_u + 0.075 * e_w[1], -0.45, 0.45))
            u_y = float(np.clip(0.055 * e_w[2], -0.30, 0.30))

            # Optional Betaflight yaw_spin_recovery=AUTO reproduction (Bug #011)
            if hw.yaw_spin_recovery_enabled and abs(self.w[2]) > math.radians(520.0):
                self.yaw_spin_until_ms = max(self.yaw_spin_until_ms, now_ms + 25)
            if now_ms < self.yaw_spin_until_ms:
                u_r = 0.0
                u_p = 0.0
                u_y = -math.copysign(0.45, self.w[2] if abs(self.w[2]) > 0.1 else 1.0)
                w_eff[0] = self.w[0]
                w_eff[1] = self.w[1]

            # Betaflight X-quad mixer: M0=RR, M1=FR, M2=RL, M3=FL
            m_raw = np.array([
                u_thr - u_r + u_p + u_y,
                u_thr - u_r - u_p - u_y,
                u_thr + u_r + u_p - u_y,
                u_thr + u_r - u_p + u_y,
            ], dtype=np.float64)
            m_lim = min(1.0, max(0.5, hw.motor_output_limit))
            m_out = np.clip(m_raw, hw.motor_idle, m_lim)
            self.motors_out = m_out

            clipped_hi = np.any(m_raw > m_lim + 1e-3)
            if clipped_hi:
                self.motor_sat_steps += 1
                # Realistic mixer headroom loss when motors clip against motor_output_limit
                u_ach = float(np.mean(m_out))
                if u_thr > 1e-3:
                    T_exec = min(T_exec, max_T_now * (u_ach * u_ach))
                # Achieved roll/pitch/yaw differential ratio
                r_ach = 0.25 * ((m_out[2] + m_out[3]) - (m_out[0] + m_out[1])) - cg_roll_u
                p_ach = 0.25 * ((m_out[0] + m_out[2]) - (m_out[1] + m_out[3])) - cg_pitch_u
                r_req = u_r - cg_roll_u
                p_req = u_p - cg_pitch_u
                if abs(r_req) > 0.02:
                    s_r = float(np.clip(r_ach / r_req, 0.25, 1.0))
                    w_eff[0] = self.w[0] + s_r * (w_eff[0] - self.w[0])
                if abs(p_req) > 0.02:
                    s_p = float(np.clip(p_ach / p_req, 0.25, 1.0))
                    w_eff[1] = self.w[1] + s_p * (w_eff[1] - self.w[1])

            # Track continuous 2047 pin for ESC desync risk (only possible when m_lim >= esc_desync_thresh)
            dt_ms_step = self.dt_ctrl * 1000.0
            for mi in range(4):
                if m_out[mi] >= hw.esc_desync_thresh:
                    self.motor_pin_ms[mi] += dt_ms_step
                    if hw.esc_desync_enabled and self.motor_pin_ms[mi] >= hw.esc_desync_hold_ms and now_ms >= self.esc_desync_until_ms:
                        self.esc_desync_until_ms = now_ms + 280
                        self.esc_desync_motor = mi
                        self.esc_desync_count += 1
                        self.motor_pin_ms[mi] = 0.0
                        self.events.append({
                            "t_s": round(self.t_s, 2),
                            "event": f"ESC_DESYNC (M{mi})",
                            "reason": f"pinned>={hw.esc_desync_hold_ms:.0f}ms",
                        })
                else:
                    self.motor_pin_ms[mi] = max(0.0, self.motor_pin_ms[mi] - 1.5 * dt_ms_step)

            # Active ESC desync: dead corner motor loses thrust & induces severe roll/pitch tumble
            if now_ms < self.esc_desync_until_ms and 0 <= self.esc_desync_motor < 4:
                T_exec *= 0.72
                dead_roll = (-1.0 if self.esc_desync_motor in (2, 3) else 1.0) * 32.0
                dead_pitch = (-1.0 if self.esc_desync_motor in (0, 2) else 1.0) * 32.0
                desync_alpha = np.array([dead_roll, dead_pitch, 0.0], dtype=np.float64)
        else:
            self.motors_out[:] = hw.motor_idle if self.fc_armed else 0.0
            self.motor_pin_ms[:] = 0.0

        for sub_i in range(self.n_sub):
            # Sync rotating outpost rotor angle to exact 840 Hz physics substep timestamp
            t_sub = self.t_s + (sub_i + 1) * h
            self.outpost_angle_rad = self.outpost_theta0_rad + self.outpost_omega_rad_s * t_sub
            self.world.outpost_angles_rad["plus_x"] = self.outpost_angle_rad
            self.world.outpost_angles_rad["minus_x"] = self.outpost_angle_rad
            R = quat_to_R(self.q)
            on_surface = self.surface_contact and (abs(self.v[2]) < 0.30)
            self.surface_contact = False

            if not self.fc_armed or bat.soc <= 0.002:
                self.T = self.T + (0.0 - self.T) * k_T
                if on_surface:
                    g_b = R.T @ np.array([0.0, 0.0, -1.0])
                    # Settle cleanly onto either upright (R_zz > 0) or inverted (R_zz <= 0) rest
                    sign_z = 1.0 if R[2, 2] >= 0.15 else -1.0
                    alpha_settle = np.array([38.0 * sign_z * g_b[1], -38.0 * sign_z * g_b[0], 0.0])
                    self.w = self.w + (alpha_settle - 14.0 * self.w) * h
                else:
                    self.w = self.w * (1.0 - 1.5 * h)
            elif flip_exec:
                self.T = 0.0
                dr = (flip_roll_rc - 1500.0) / 500.0
                dp = (flip_pitch_rc - 1500.0) / 500.0
                if abs(dr) > 0.15 or abs(dp) > 0.15:
                    alpha = np.array([hw.turtle_alpha_rad_s2 * dr, hw.turtle_alpha_rad_s2 * dp, 0.0])
                    self.w = self.w + (alpha - 2.5 * self.w) * h
                    if R[2, 2] < 0.35:
                        self.v[2] += 1.5 * abs(dr + dp) * h
                else:
                    self.w = self.w * (1.0 - 5.0 * h)
            else:
                self.T = self.T + (T_exec - self.T) * k_T
                if on_surface and self.T < hw.mass_kg * 9.81 * 0.78:
                    self.w = self.w + (0.0 - self.w) * min(1.0, 10.0 * h)
                else:
                    self.w = self.w + (w_eff - self.w) * k_w + desync_alpha * h

            agl_ge = (self.last_tof_m * max(0.35, float(R[2, 2]))) if (self.last_tof_valid and R[2, 2] > 0.35) else 10.0
            ge = 1.0 + hw.ground_effect_gain * max(0.0, 1.0 - agl_ge / max(0.05, hw.ground_effect_height_m))
            v_rel_w = self.v - wind_w
            v_b = R.T @ v_rel_w
            a_drag_b = -(hw.drag_c1 * v_b + hw.drag_c2 * np.abs(v_b) * v_b)
            a_thrust_w = (R @ np.array([0.0, 0.0, self.T * ge])) / hw.mass_kg
            a_world = g_world + a_thrust_w + (R @ (a_drag_b + bias_a_b))

            v_before = self.v.copy()
            self.p = self.p + self.v * h + 0.5 * a_world * h * h
            self.v = self.v + a_world * h
            self.q = quat_mul(self.q, quat_exp(self.w, h))
            self.q /= np.linalg.norm(self.q)

            # Arena outer bounds (28m x 16m x ceiling)
            if self.p[0] < -13.92:
                self.p[0] = -13.92; self.v[0] = max(0.0, -0.3 * self.v[0])
            elif self.p[0] > 13.92:
                self.p[0] = 13.92; self.v[0] = min(0.0, -0.3 * self.v[0])
            if self.p[1] < -7.92:
                self.p[1] = -7.92; self.v[1] = max(0.0, -0.3 * self.v[1])
            elif self.p[1] > 7.92:
                self.p[1] = 7.92; self.v[1] = min(0.0, -0.3 * self.v[1])
            if self.p[2] > hw.ceiling_z_m - hw.half_thick_m:
                self.p[2] = hw.ceiling_z_m - hw.half_thick_m
                self.v[2] = min(0.0, -0.25 * self.v[2])

            R_imu_sub = R @ hw.imu_R_bi
            hard_impact_sub = False
            # Real 3D RMUC2027 BVH ellipsoid collision
            nhits, push, n_hit, cat = self.world.collide_ellipsoid(
                self.p, hw.half_box_m, hw.half_box_m, hw.half_thick_m
            )
            if nhits > 0:
                self.p = self.p + push
                if n_hit[2] > 0.65:
                    self.surface_contact = True
                # Account for moving surface tangential velocity on rotating Outpost rotor
                v_surf = np.zeros(3, dtype=np.float64)
                if (
                    abs(self.outpost_omega_rad_s) > 1e-6
                    and cat in (CAT_OUTPOST_PLUS_X, CAT_OUTPOST_MINUS_X, CAT_OUTPOST_PLUS_X_ARMOR, CAT_OUTPOST_MINUS_X_ARMOR)
                    and 1.24 <= self.p[2] <= 1.66
                ):
                    okey_hit = "plus_x" if cat in (CAT_OUTPOST_PLUS_X, CAT_OUTPOST_PLUS_X_ARMOR) else "minus_x"
                    om_hit = self.outpost_meta.get(okey_hit)
                    if om_hit:
                        ax_h, ay_h = float(om_hit["axis_xy"][0]), float(om_hit["axis_xy"][1])
                        p_c = self.p - np.array([hw.half_box_m * n_hit[0], hw.half_box_m * n_hit[1], hw.half_thick_m * n_hit[2]])
                        if math.hypot(p_c[0] - ax_h, p_c[1] - ay_h) > 0.19:
                            v_surf[0] = -self.outpost_omega_rad_s * (p_c[1] - ay_h)
                            v_surf[1] = self.outpost_omega_rad_s * (p_c[0] - ax_h)
                v_rel_hit = self.v - v_surf
                vn = float(np.dot(v_rel_hit, n_hit))
                if vn < 0.0:
                    imp_speed = float(np.linalg.norm(v_rel_hit))
                    is_horiz_hit = (n_hit[2] <= 0.65) and (-vn > 0.35)
                    restitution = 0.36 if is_horiz_hit else (0.05 if -vn < 0.6 else 0.18)
                    self.v = self.v - (1.0 + restitution) * vn * n_hit
                    vt = (self.v - v_surf) - np.dot(self.v - v_surf, n_hit) * n_hit
                    if not is_horiz_hit:
                        self.v -= vt * min(0.95, 18.0 * h)
                        if abs(self.v[2]) < 0.06 and n_hit[2] > 0.7:
                            self.v[2] = 0.0
                    else:
                        # Realistic V2 impact angular rate impulse (4..14.5 rad/s scaled by speed & eccentricity,
                        # matching bb_v2_4.bbl up to +877 deg/s pitch & +-768 deg/s yaw!)
                        spd_scale = float(np.clip(-vn / 1.8, 0.55, 1.55))
                        imp_mag = float(self.rng.uniform(hw.impact_rate_min_rad_s, hw.impact_rate_max_rad_s)) * spd_scale
                        pitch_bias = float(self.rng.choice([-1.0, 1.0], p=[0.35, 0.65])) * imp_mag * 0.65
                        self.w[0] += float(np.clip(self.rng.normal(0.0, imp_mag * 0.45), -14.0, 14.0))
                        self.w[1] += float(np.clip(pitch_bias + self.rng.normal(0.0, imp_mag * 0.32), -16.0, 16.0))
                        self.w[2] += float(np.clip(self.rng.normal(0.0, imp_mag * 0.50), -14.0, 14.0))
                        # Post-impact AHRS transient error (+-12 deg decaying over 0.3..0.8 s)
                        if hw.impact_ahrs_err_deg > 0.0:
                            ahrs_amp = hw.impact_ahrs_err_deg * min(1.2, spd_scale)
                            self.ahrs_err_roll = float(np.clip(self.ahrs_err_roll + self.rng.uniform(-ahrs_amp, ahrs_amp), -20.0, 20.0))
                            self.ahrs_err_pitch = float(np.clip(self.ahrs_err_pitch + self.rng.uniform(-ahrs_amp, ahrs_amp), -20.0, 20.0))
                            self.ahrs_err_tau_s = float(self.rng.uniform(0.30, 0.80))

                    if is_horiz_hit or (-vn > 0.55):
                        hard_impact_sub = True
                        dv = self.v - v_before
                        a_imp_b_g = np.clip((R_imu_sub.T @ (dv / 0.015)) / 9.81, -hw.imu_accel_clip_g, hw.imu_accel_clip_g)
                        self.acc_pt1_g = self.acc_pt1_g + hw.imu_accel_pt1_alpha * (a_imp_b_g - self.acc_pt1_g)
                        lin_b = self.acc_pt1_g - R_imu_sub[2, :]
                        lin_mag = float(np.linalg.norm(lin_b))
                        fwd_dec = max(0.0, float(-lin_b[0]))
                        if lin_mag >= self.impact_peak_g or now_ms - self.impact_peak_ms > 120:
                            self.impact_peak_g = lin_mag
                            self.impact_peak_ms = now_ms
                        if fwd_dec >= self.fwd_decel_peak_g or now_ms - self.fwd_decel_peak_ms > 120:
                            self.fwd_decel_peak_g = fwd_dec
                            self.fwd_decel_peak_ms = now_ms

                    if is_horiz_hit and now_ms - self.last_hit_event_ms > 350:
                        self.last_hit_event_ms = now_ms
                        cname = CAT_NAMES.get(cat, f"cat_{cat}")
                        is_target_base, is_armor_hit, p_contact, (d_n, d_lat, d_z), miss_tag = (
                            self._classify_target_armor_hit(cat, n_hit, hw)
                        )
                        rec = {
                            "t_s": round(self.t_s, 3),
                            "speed_m_s": round(imp_speed, 3),
                            "normal_speed_m_s": round(-vn, 3),
                            "category": cname,
                            "pos": [round(float(x), 3) for x in self.p],
                            "contact_pos": [round(float(x), 3) for x in p_contact],
                            "armor_offset_m": [round(d_n, 3), round(d_lat, 3), round(d_z, 3)],
                            "armor_hit": is_armor_hit,
                            "dist_to_target_m": round(float(np.linalg.norm(p_contact - self.target_armor_center)), 3),
                        }
                        if is_armor_hit:
                            rec["hit_plate"] = miss_tag
                            self.base_hits.append(rec)
                            self.events.append({
                                "t_s": rec["t_s"],
                                "event": "ARMOR_HIT",
                                "speed": rec["speed_m_s"],
                                "reason": f"{miss_tag} dy={d_lat:+.3f}m dz={d_z:+.3f}m" if self.target_type == "outpost" else f"dy={d_lat:+.3f}m dz={d_z:+.3f}m",
                            })
                        elif is_target_base:
                            rec["miss_reason"] = miss_tag
                            self.base_miss_hits.append(rec)
                            self.obstacle_hits.append(rec)
                            ev_prefix = "OUTPOST_MISS" if self.target_type == "outpost" else "BASE_MISS"
                            self.events.append({
                                "t_s": rec["t_s"],
                                "event": f"{ev_prefix} ({miss_tag})",
                                "speed": rec["speed_m_s"],
                                "reason": f"dy={d_lat:+.3f}m dz={d_z:+.3f}m",
                            })
                        else:
                            self.obstacle_hits.append(rec)
                            self.events.append({"t_s": rec["t_s"], "event": f"COLLISION ({cname})", "speed": rec["speed_m_s"]})

            if self.p[2] < hw.half_thick_m:
                self.p[2] = hw.half_thick_m
                self.surface_contact = True
                if self.v[2] < 0.0:
                    self.v[2] = 0.0
                self.v[0] *= 0.90
                self.v[1] *= 0.90

            # Continuous 1 kHz pre-LPF PT1 accelerometer + V2 3-axis prop vibration in mounted IMU frame
            # True specific force includes surface contact normal force: (dv/dt - g_world).
            if not hard_impact_sub:
                spec_w = (self.v - v_before) / h - g_world
                spec_b_g = (R_imu_sub.T @ spec_w) / 9.81
                if self.fc_armed and self.T > 0.15:
                    mg = hw.mass_kg * 9.81
                    vib_scale = hw.imu_prop_vib_g * (0.35 + 0.65 * min(1.35, self.T / max(0.2, 1.2 * mg)))
                    spec_b_g = spec_b_g + np.array([
                        float(self.rng.normal(0.0, hw.imu_prop_vib_xyz_scale[0] * vib_scale)),
                        float(self.rng.normal(0.0, hw.imu_prop_vib_xyz_scale[1] * vib_scale)),
                        float(self.rng.normal(0.0, hw.imu_prop_vib_xyz_scale[2] * vib_scale)),
                    ])
                spec_b_g = np.clip(spec_b_g, -hw.imu_accel_clip_g, hw.imu_accel_clip_g)
                self.acc_pt1_g = self.acc_pt1_g + hw.imu_accel_pt1_alpha * (spec_b_g - self.acc_pt1_g)
                lin_b = self.acc_pt1_g - R_imu_sub[2, :]
                lin_mag = float(np.linalg.norm(lin_b))
                fwd_dec = max(0.0, float(-lin_b[0]))
                if lin_mag >= self.impact_peak_g or now_ms - self.impact_peak_ms > 120:
                    self.impact_peak_g = lin_mag
                    self.impact_peak_ms = now_ms
                if fwd_dec >= self.fwd_decel_peak_g or now_ms - self.fwd_decel_peak_ms > 120:
                    self.fwd_decel_peak_g = fwd_dec
                    self.fwd_decel_peak_ms = now_ms

        # Update delayed MTF02P optical-flow history (including lever-arm & mounting rotation!)
        R_end = quat_to_R(self.q)
        v_mtf_b = R_end.T @ self.v + np.cross(self.w, hw.mtf_offset_m)
        v_mtf_m = hw.mtf_R_bm.T @ v_mtf_b
        w_mtf_m = hw.mtf_R_bm.T @ self.w
        tof_for_flow = self.last_tof_m if self.last_tof_valid else self.last_valid_tof_m
        clr_end = max(0.08, tof_for_flow * max(0.35, float(R_end[2, 2])))
        self.flow_history.append((
            float((v_mtf_m[1] / clr_end + w_mtf_m[0]) * hw.mtf_scale_y),
            float((-v_mtf_m[0] / clr_end + w_mtf_m[1]) * hw.mtf_scale_x),
            self.t_s,
        ))
        if len(self.flow_history) > 12:
            self.flow_history.pop(0)

        # Advance real Coulomb-counting 1S 550mAh battery model!
        bat.step(self.dt_ctrl, self.T, bool(self.fc_armed))

        if self.step_idx % 4 == 0:
            self.trajectory.append([round(float(self.p[0]), 3), round(float(self.p[1]), 3), round(float(self.p[2]), 3)])
            if len(self.trajectory) > 1800:
                self.trajectory = self.trajectory[-1800:]

        self.step_idx += 1
        return self.telemetry_snapshot()

    def telemetry_snapshot(self) -> dict[str, Any]:
        hw = self.hw_real
        bat = self.battery
        assert hw is not None and bat is not None
        R = quat_to_R(self.q)
        roll, pitch, yaw_cw = R_to_euler_deg(R)
        out = self.last_out
        vis = self.last_vis
        st_name = out.state_name.decode("utf-8", errors="ignore") or f"STATE_{out.state}"
        dist_target = float(np.linalg.norm(self.p - self.target_armor_center))
        first_hit_s = round(float(self.base_hits[0]["t_s"]), 3) if self.base_hits else None
        max_consec = 0
        cur_consec = 0
        for idx_h, h_ev in enumerate(self.base_hits):
            if idx_h == 0 or (h_ev["t_s"] - self.base_hits[idx_h - 1]["t_s"]) <= 3.20:
                cur_consec += 1
            else:
                cur_consec = 1
            if cur_consec > max_consec:
                max_consec = cur_consec
        live_consec = cur_consec if (self.base_hits and (self.t_s - self.base_hits[-1]["t_s"]) <= 3.20) else 0
        return {
            "t_s": round(self.t_s, 3),
            "step": self.step_idx,
            "seed": int(self.resolved_seed),
            "seed_locked": bool(self.cfg.seed_locked),
            "preset": self.cfg.preset,
            "target_type": self.target_type,
            "outpost_omega_rad_s": round(float(self.outpost_omega_rad_s), 4),
            "outpost_angle_deg": round(math.degrees(self.outpost_angle_rad) % 360.0, 1),
            "outpost_tracker": {
                "locked": bool(out.outpost_locked),
                "omega_sign": int(out.outpost_omega_sign),
                "fit_rms_m": round(float(out.outpost_fit_rms_m), 4),
                "strike_plate": int(out.outpost_strike_plate),
            },
            "pos": [round(float(x), 3) for x in self.p],
            "vel": [round(float(x), 3) for x in self.v],
            "speed_m_s": round(float(np.linalg.norm(self.v)), 3),
            "euler_deg": [round(roll, 1), round(pitch, 1), round(yaw_cw, 1)],
            "quat_wxyz": [round(float(x), 5) for x in self.q],
            "tof_m": round(float(self.last_tof_m), 3),
            "tof_valid": bool(self.last_tof_valid),
            "tof_surface": CAT_NAMES.get(self.last_tof_cat, "none"),
            "mtf_offset_m": [round(float(x), 4) for x in hw.mtf_offset_m],
            "dist_to_target_m": round(dist_target, 3),
            "target_pos": [round(float(x), 3) for x in self.target_armor_center],
            "target_normal": [round(float(x), 3) for x in self.target_armor_normal],
            "armor_hit_size_m": [round(self.armor_hit_width_m, 4), round(self.armor_hit_height_m, 4)],
            "human_arm": bool(self.human_arm),
            "human_override": bool(self.human_override),
            "fc_armed": bool(self.fc_armed),
            "fc_crashflip": bool(self.fc_crashflip),
            "camera_stalled": bool(self.camera_stalled),
            "voltage_v": round(float(bat.v_terminal), 2),
            "voltage_oc_v": round(float(bat.v_oc), 2),
            "battery": {
                "soc_pct": round(float(bat.soc * 100.0), 1),
                "current_a": round(float(bat.current_a), 2),
                "power_w": round(float(bat.power_w), 1),
                "used_mah": round(float(bat.used_mah), 1),
                "capacity_mah": round(float(bat.capacity_mah), 0),
                "r_int_mohm": round(float(bat.r_int_at_soc(bat.soc) * 1000.0), 1),
                "est_rem_s": round(float(bat.est_remaining_s()), 0),
            },
            "hardware": hw.summary,
            "state": st_name,
            "reason": out.reason.decode("utf-8", errors="ignore"),
            "strike_speed_m_s": round(float(self.cfg.strike_speed_m_s), 2),
            "cruise_speed_m_s": round(float(self.cfg.cruise_speed_m_s), 2),
            "d_standoff_m": round(float(out.d_standoff_m), 3),
            "speed_capped_by_tw": bool(out.speed_capped_by_tw),
            "impact_speed_est_m_s": round(float(out.impact_speed_est_m_s), 3),
            "k_hat": round(float(out.k_hat), 3),
            "sigma_lat_m": round(float(out.sigma_lat_m), 4),
            "sigma_z_m": round(float(out.sigma_z_m), 4),
            "s55_active": bool(out.s55_active),
            "hold_active": bool(out.hold_active),
            "terminal_coast": bool(out.terminal_coast),
            "flow_valid": bool(out.flow_valid),
            "flow_quality": int(self.last_flow_quality),
            "height_est_m": round(float(out.height_m), 3),
            "rc_valid": bool(out.rc_valid),
            "rc": [int(out.semantic_rc[i]) for i in range(4)],
            "impact_peak_g": round(float(self.impact_peak_g), 2),
            "fwd_decel_peak_g": round(float(self.fwd_decel_peak_g), 2),
            "vib_fwd_floor_g": round(float(out.vib_fwd_floor_g), 2),
            "vib_tot_floor_g": round(float(out.vib_tot_floor_g), 2),
            "baro_valid": bool(out.baro_valid),
            "baro_alt_m": round(float(self.baro_alt_meas), 3),
            "baro_z_est_m": round(float(out.baro_z_m), 3),
            "baro_bias_m": round(float(out.baro_bias_m), 3),
            "baro_veto_count": int(out.baro_veto_count),
            "direct_ctrl_active": bool(out.direct_ctrl_active),
            "motors": [round(float(x), 3) for x in self.motors_out],
            "motor_sat_pct": round(100.0 * self.motor_sat_steps / max(1, self.motor_armed_steps), 2),
            "esc_desync_count": int(self.esc_desync_count),
            "ctrl_impacts": int(out.impact_count),
            "base_hits_count": len(self.base_hits) + len(self.base_miss_hits),
            "armor_hits_count": len(self.base_hits),
            "base_miss_hits_count": len(self.base_miss_hits),
            "first_hit_s": first_hit_s,
            "consecutive_hits": live_consec,
            "max_consecutive_hits": max_consec,
            "obstacle_hits_count": len(self.obstacle_hits),
            "turtle_flips": int(out.total_turtle_flips),
            "vision": {
                "valid": bool(vis.valid),
                "geometry_valid": bool(vis.geometry_valid),
                "lamp_pair": int(vis.lamp_pair),
                "cx": round(float(vis.cx), 1),
                "cy": round(float(vis.cy), 1),
                "lamp_px": round(float(vis.lamp_length_px), 1),
                "uv": [round(float(vis.uv[0]), 3), round(float(vis.uv[1]), 3)],
                "range_m": round(float(vis.range_m), 2),
                "green_valid": bool(vis.green_valid),
                "green_px": [round(float(vis.green_px[0]), 1), round(float(vis.green_px[1]), 1)],
                "green_area_px": round(float(vis.green_area_px), 1),
            },
            "mtf_flow_disabled": bool(self.cfg.disable_mtf_flow),
            "mtf_tof_disabled": bool(self.cfg.disable_mtf_tof),
            "base_hits": self.base_hits[-10:],
            "base_miss_hits": self.base_miss_hits[-10:],
            "events": self.events[-18:],
        }

    def render_annotated_fpv_bgr(self) -> np.ndarray:
        """Return native-resolution BGR image with real onboard/vision.c overlays & HUD."""
        bat = self.battery
        assert bat is not None
        if self.last_rgb is None:
            w = self.world.renderer.width if self.world.renderer is not None else 800
            h = self.world.renderer.height if self.world.renderer is not None else 424
            bgr = np.zeros((h, w, 3), dtype=np.uint8)
            cv2.putText(bgr, "NO CAMERA FRAME", (max(20, w // 2 - 120), h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (80, 80, 255), 2)
            return bgr
        bgr = cv2.cvtColor(self.last_rgb, cv2.COLOR_RGB2BGR)
        vis = self.last_vis
        if self.camera_stalled:
            cv2.putText(bgr, "CAMERA STALLED (FAULT)", (140, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 60, 255), 2)
        else:
            if vis.green_valid:
                gx0, gy0, gx1, gy1 = (int(round(vis.green_box[i])) for i in range(4))
                cv2.rectangle(bgr, (gx0, gy0), (gx1, gy1), (40, 255, 80), 2)
                cv2.drawMarker(bgr, (int(round(vis.green_px[0])), int(round(vis.green_px[1]))), (40, 255, 80), cv2.MARKER_DIAMOND, 10, 2)
            if vis.valid:
                if vis.lamp_pair == 1:
                    for li in range(2):
                        pts = np.array(
                            [[vis.lamp_quads[li * 8 + k * 2], vis.lamp_quads[li * 8 + k * 2 + 1]] for k in range(4)],
                            dtype=np.int32,
                        )
                        cv2.polylines(bgr, [pts], True, (255, 255, 0), 2)
                    bpts = np.array([[vis.board_quad[k * 2], vis.board_quad[k * 2 + 1]] for k in range(4)], dtype=np.int32)
                    cv2.polylines(bgr, [bpts], True, (0, 0, 255), 2)
                elif vis.lamp_pair == 2:
                    for li in range(2):
                        cv2.circle(bgr, (int(round(vis.lamp_centers[li * 2])), int(round(vis.lamp_centers[li * 2 + 1]))), 5, (255, 255, 0), 2)
                cv2.circle(bgr, (int(round(vis.cx)), int(round(vis.cy))), 6, (0, 255, 80), 2)
                cv2.drawMarker(bgr, (int(round(vis.cx)), int(round(vis.cy))), (0, 255, 80), cv2.MARKER_CROSS, 14, 1)

        if self.hw_real is not None and abs(self.hw_real.cam_sensor_roll_deg - 180.0) < 1.0:
            bgr = cv2.rotate(bgr, cv2.ROTATE_180)

        st = self.last_out.state_name.decode("utf-8", errors="ignore") or f"S{self.last_out.state}"
        pair_tag = {0: "NO_TARGET", 1: "LAMP_PAIR", 2: "POINT_PAIR"}.get(int(vis.lamp_pair), "?")
        vis_tag = f"{pair_tag} r={vis.range_m:.2f}m uv=({vis.uv[0]:+.2f},{vis.uv[1]:+.2f})" if vis.valid else "NO_TARGET"
        cv2.rectangle(bgr, (0, 0), (bgr.shape[1], 48), (12, 16, 22), -1)
        cv2.putText(
            bgr,
            f"t={self.t_s:5.1f}s {st} | {bat.v_terminal:.2f}V {bat.current_a:.1f}A ({bat.soc*100:.0f}%)",
            (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (235, 240, 245), 1, cv2.LINE_AA,
        )
        col_v = (60, 255, 130) if vis.valid else (130, 145, 165)
        cv2.putText(
            bgr,
            f"C-Vision: {vis_tag} | ArmorHits={len(self.base_hits)} Miss={len(self.base_miss_hits)}",
            (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.46, col_v, 1, cv2.LINE_AA,
        )
        return bgr

    def run_headless(self, duration_s: float = 25.0) -> dict[str, Any]:
        n_steps = int(round(duration_s / self.dt_ctrl))
        t0 = time.time()
        for _ in range(n_steps):
            self.step()
            st_cur = self.last_out.state_name.decode("utf-8", errors="ignore")
            if st_cur in ("AP_LANDED_DONE", "AP_FAULT_DISARM", "MISSION_LANDED_DONE", "MISSION_FAULT_DISARM"):
                break
        wall_s = time.time() - t0
        snap = self.telemetry_snapshot()
        snap["wall_s"] = round(wall_s, 2)
        snap["sim_fps"] = round(self.step_idx / max(1e-6, wall_s), 1)
        snap["states_visited"] = list(self.states_visited)
        snap["all_base_hits"] = list(self.base_hits)
        snap["all_base_miss_hits"] = list(self.base_miss_hits)
        snap["all_obstacle_hits"] = list(self.obstacle_hits)
        return snap
