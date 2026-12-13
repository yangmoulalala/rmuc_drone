"""Real-drone SSH, live camera preview, V4L2 tuning, calibration, and config backend.

Mounted into tools/webui.py under /api/real/* so the user can
connect to the RV1103 board, view the live SC3336 camera stream, adjust sensor
and onboard mission parameters, and run interactive chessboard camera calibration
directly from the Web UI.
"""
from __future__ import annotations

import base64
from collections import deque
import hashlib
import io
import json
import math
import re
import shlex
import threading
import time
import uuid
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import paramiko

from tools.live_preview import (
    PreviewState,
    first_frame_failure,
    make_jpeg,
    nv12_to_rgb,
    parse_header,
    read_exact,
    remote_running,
    shadow_pause_allowed,
)

ROOT = Path(__file__).resolve().parents[1]
HW_CFG_PATH = ROOT / "cfg" / "hardware-current.json"
SIM_PROFILE_PATH = ROOT / "cfg" / "drone-sim-profile.json"
WORK_CALIB_DIR = ROOT / "work" / "calibration"

DEFAULT_V4L2_SUBDEV = "/dev/v4l-subdev2"
DEFAULT_RAW10_CTRLS = {"exposure": 70, "vertical_blanking": 56, "analogue_gain": 284}
DEFAULT_NV12_CTRLS = {"exposure": 408, "vertical_blanking": 336, "analogue_gain": 543}

DEFAULT_RUNTIME_PARAMS: dict[str, Any] = {
    "hold_altitude": 0.0,       # 0 = auto; >0 = hover altitude after losing target (m)
    "takeoff_altitude": 0.40,   # m
    "aim_altitude": 1.06,       # 0 = auto track visual target Z; 0.30..3.0 = explicit armor strike height (m)
    "approach_speed": 2.00,     # m/s (legacy alias for strike_speed_m_s)
    "strike_speed_m_s": 2.00,   # m/s (user-configurable strike speed, 1.0..3.2 m/s)
    "cruise_speed_m_s": 2.60,   # m/s (cross-arena corridor cruise speed, 1.2..3.5 m/s)
    "mission_profile": "cross_arena_pad2",  # local_floor | same_side_pad1 | cross_arena_pad2 | cross_arena_20m
    "route_waypoints": "",      # optional "x1,y1,z1,tol1;x2,y2,z2,tol2" override
    "search_yaw_rate": 120.0,   # deg/s (0 = hover without yaw sweep)
    "retreat_dist": 1.05,       # m
    "retreat_speed": 1.40,      # m/s
    "low_battery": 2.80,        # V (1S under-load hover-equivalent cutoff)
    "impact_g": 1.00,           # g
    "max_turtle": 3,            # 0..6
    "use_s55_approach": False,  # bool (default False per unified rearchitecture)
    "route_mode": "auto",       # "auto" | "corridor" | "floor"
    "flight_test_level": "full",  # full | level1_hover | level2_standoff | level3_single
    "restrike_style": "conservative",  # conservative | pendulum
    "target_color": "red",      # "red" or "blue"
}

_RUNTIME_FLOAT_BOUNDS: dict[str, tuple[float, float]] = {
    "hold_altitude": (0.0, 3.0),
    "takeoff_altitude": (0.25, 3.0),
    "aim_altitude": (0.0, 3.0),
    "approach_speed": (0.8, 3.5),
    "strike_speed_m_s": (1.0, 3.2),
    "cruise_speed_m_s": (1.2, 3.5),
    "search_yaw_rate": (0.0, 160.0),
    "retreat_dist": (0.5, 3.5),
    "retreat_speed": (0.3, 2.2),
    "low_battery": (2.4, 4.2),
    "impact_g": (0.8, 8.0),
}


def parse_v4l2_ctrls(text: str) -> dict[str, int]:
    """Parse `v4l2-ctl --get-ctrl=...` output into {name: int_value}."""
    out: dict[str, int] = {}
    for line in text.splitlines():
        m = re.match(r"^\s*([a-zA-Z0-9_]+)\s*:\s*(-?\d+)", line)
        if m:
            out[m.group(1)] = int(m.group(2))
    return out


def parse_policy_status(text: str) -> dict[str, Any]:
    """Parse `/oem/drone/status_policy.sh` or `/tmp/drone-policy.status` output."""
    info: dict[str, Any] = {
        "supervisor_running": False,
        "supervisor_pid": None,
        "fields": {},
        "raw": text.strip(),
    }
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("running pid="):
            info["supervisor_running"] = True
            try:
                info["supervisor_pid"] = int(s.split("=", 1)[1])
            except ValueError:
                pass
        elif "=" in s and not s.startswith("==="):
            k, v = s.split("=", 1)
            info["fields"][k.strip()] = v.strip()
    return info


def _parse_bool_flag(v: Any, default: bool = False) -> bool:
    if v is None:
        return default
    if isinstance(v, bool):
        return v
    if isinstance(v, str):
        return v.strip().lower() in ("1", "true", "yes", "on")
    return bool(v)


def normalize_runtime_params(raw: dict[str, Any]) -> dict[str, Any]:
    """Validate and clamp common runtime parameters."""
    out = dict(DEFAULT_RUNTIME_PARAMS)
    for k, (lo, hi) in _RUNTIME_FLOAT_BOUNDS.items():
        if k in raw and raw[k] is not None and str(raw[k]).strip() != "":
            v = float(raw[k])
            if not math.isfinite(v):
                raise ValueError(f"参数 {k} 非法")
            if k == "hold_altitude":
                v = 0.0 if v <= 0.0 else max(0.25, min(hi, v))
            elif k == "aim_altitude":
                v = 0.0 if v <= 0.0 else max(0.30, min(hi, v))
            else:
                v = max(lo, min(hi, v))
            out[k] = round(v, 3)
    if "max_turtle" in raw and raw["max_turtle"] is not None and str(raw["max_turtle"]).strip() != "":
        out["max_turtle"] = max(0, min(6, int(round(float(raw["max_turtle"])))))
    if "use_s55_approach" in raw and raw["use_s55_approach"] is not None:
        out["use_s55_approach"] = _parse_bool_flag(raw["use_s55_approach"], False)
    if "route_mode" in raw and raw["route_mode"] is not None:
        rm = str(raw["route_mode"]).strip().lower()
        if rm in ("floor", "2"):
            out["route_mode"] = "floor"
        elif rm in ("corridor", "1"):
            out["route_mode"] = "corridor"
        else:
            out["route_mode"] = "auto"
    if "mission_profile" in raw and raw["mission_profile"] is not None:
        mp = str(raw["mission_profile"]).strip().lower()
        if mp in ("local_floor", "floor", "0"):
            out["mission_profile"] = "local_floor"
        elif mp in ("same_side_pad1", "pad1", "1"):
            out["mission_profile"] = "same_side_pad1"
        elif mp in ("cross_arena_20m", "20m", "3"):
            out["mission_profile"] = "cross_arena_20m"
        else:
            out["mission_profile"] = "cross_arena_pad2"
    if "strike_speed_m_s" not in raw and "approach_speed" in raw:
        out["strike_speed_m_s"] = round(max(1.0, min(3.2, float(out["approach_speed"]))), 3)
    if "route_waypoints" in raw and raw["route_waypoints"] is not None:
        rw = raw["route_waypoints"]
        if isinstance(rw, list):
            parts = []
            for wp in rw[:8]:
                if isinstance(wp, (list, tuple)) and len(wp) >= 3:
                    tol = float(wp[3]) if len(wp) >= 4 else 0.75
                    parts.append(f"{float(wp[0]):.2f},{float(wp[1]):.2f},{float(wp[2]):.2f},{tol:.2f}")
            out["route_waypoints"] = ";".join(parts)
        else:
            out["route_waypoints"] = str(rw).strip()
    if "target_color" in raw and raw["target_color"] is not None:
        tc = str(raw["target_color"]).strip().lower()
        out["target_color"] = "blue" if tc in ("blue", "1") else "red"
    if "flight_test_level" in raw and raw["flight_test_level"] is not None:
        fl = str(raw["flight_test_level"]).strip().lower()
        if fl in ("level1_hover", "level1", "1"):
            out["flight_test_level"] = "level1_hover"
        elif fl in ("level2_standoff", "level2", "2"):
            out["flight_test_level"] = "level2_standoff"
        elif fl in ("level3_single", "level3", "3"):
            out["flight_test_level"] = "level3_single"
        else:
            out["flight_test_level"] = "full"
    if "restrike_style" in raw and raw["restrike_style"] is not None:
        rs = str(raw["restrike_style"]).strip().lower()
        out["restrike_style"] = "pendulum" if rs in ("pendulum", "1") else "conservative"
    return out


def parse_board_runtime_params(text: str) -> tuple[bool, dict[str, Any]]:
    """Parse `/oem/drone/runtime_params` into (mission_enabled, runtime_params)."""
    raw: dict[str, Any] = {}
    for line in text.splitlines():
        s = line.strip()
        if not s or s.startswith("#") or "=" not in s:
            continue
        k, v = s.split("=", 1)
        raw[k.strip()] = v.strip()
    mission_enabled = _parse_bool_flag(raw.get("mission_enabled"), False)
    try:
        return mission_enabled, normalize_runtime_params(raw)
    except Exception:
        return mission_enabled, dict(DEFAULT_RUNTIME_PARAMS)


def parse_runtime_params_file(text: str) -> dict[str, Any]:
    """Parse `/oem/drone/runtime_params` key=value lines with defaults."""
    _, params = parse_board_runtime_params(text)
    return params


def format_runtime_params_file(params: dict[str, Any], mission_enabled: bool = False) -> str:
    """Format validated runtime parameters and mission switch as POSIX sh-friendly key=value lines."""
    norm = normalize_runtime_params(params)
    lines = [
        f"mission_enabled={1 if mission_enabled else 0}",
        f"hold_altitude={norm['hold_altitude']:.2f}",
        f"takeoff_altitude={norm['takeoff_altitude']:.2f}",
        f"aim_altitude={norm['aim_altitude']:.2f}",
        f"approach_speed={norm['approach_speed']:.2f}",
        f"strike_speed_m_s={norm['strike_speed_m_s']:.2f}",
        f"cruise_speed_m_s={norm['cruise_speed_m_s']:.2f}",
        f"mission_profile={norm['mission_profile']}",
        f"route_waypoints={norm['route_waypoints']}",
        f"search_yaw_rate={norm['search_yaw_rate']:.1f}",
        f"retreat_dist={norm['retreat_dist']:.2f}",
        f"retreat_speed={norm['retreat_speed']:.2f}",
        f"low_battery={norm['low_battery']:.2f}",
        f"impact_g={norm['impact_g']:.2f}",
        f"max_turtle={int(norm['max_turtle'])}",
        f"use_s55_approach={1 if norm['use_s55_approach'] else 0}",
        f"route_mode={norm['route_mode']}",
        f"flight_test_level={norm['flight_test_level']}",
        f"restrike_style={norm['restrike_style']}",
        f"target_color={norm['target_color']}",
    ]
    return "\n".join(lines) + "\n"


def format_camera_model_v1(
    mode: str,
    width: int,
    height: int,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    distortion: list[float],
    stage: str = "bench",
) -> str:
    """Format the 14-field DRONE_CAMERA_V1 file expected by onboard/camera_model.c."""
    d = list(distortion) + [0.0] * max(0, 5 - len(distortion))
    return (
        f"DRONE_CAMERA_V1 {mode} {int(width)} {int(height)} {stage} "
        f"{fx:.9f} {fy:.9f} {cx:.9f} {cy:.9f} "
        f"{d[0]:.9f} {d[1]:.9f} {d[2]:.9f} {d[3]:.9f} {d[4]:.9f}\n"
    )


def validate_camera_model_monotonic(
    width: int,
    height: int,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    distortion: list[float],
) -> tuple[bool, str]:
    """Mirror onboard/camera_model.c camera_model_validate() monotonicity check."""
    if width < 2 or height < 2:
        return False, "invalid image dimensions"
    if not all(math.isfinite(v) for v in (fx, fy, cx, cy, *distortion[:5])):
        return False, "non-finite camera parameters"
    if not (width * 0.15 < fx < width * 5.0 and height * 0.15 < fy < height * 5.0):
        return False, "focal length out of valid bounds"
    if not (0.0 <= cx < width and 0.0 <= cy < height):
        return False, "principal point outside image"

    d0, d1, d2, d3, d4 = (list(distortion) + [0.0] * 5)[:5]

    def project(x: float, y: float):
        r2 = x * x + y * y
        r4 = r2 * r2
        radial = 1.0 + d0 * r2 + d1 * r4 + d4 * r4 * r2
        grad = d0 + 2.0 * d1 * r2 + 3.0 * d4 * r4
        px_ = x * radial + 2.0 * d2 * x * y + d3 * (r2 + 2.0 * x * x)
        py_ = y * radial + d2 * (r2 + 2.0 * y * y) + 2.0 * d3 * x * y
        j0 = radial + 2.0 * x * x * grad + 2.0 * d2 * y + 6.0 * d3 * x
        j1 = 2.0 * x * y * grad + 2.0 * d2 * x + 2.0 * d3 * y
        j2 = radial + 2.0 * y * y * grad + 6.0 * d2 * y + 2.0 * d3 * x
        return px_, py_, j0, j1, j2

    for gy in range(13):
        for gx in range(17):
            px = (width - 1) * gx / 16.0
            py = (height - 1) * gy / 12.0
            xd = (px - cx) / fx
            yd = (py - cy) / fy
            x, y = xd, yd
            converged = False
            for _ in range(24):
                p0, p1, j0, j1, j2 = project(x, y)
                ex, ey = p0 - xd, p1 - yd
                err = ex * ex + ey * ey
                det = j0 * j2 - j1 * j1
                if not (math.isfinite(err) and math.isfinite(det)) or det <= 1e-8 or j0 <= 0.0 or j2 <= 0.0:
                    return False, f"folded distortion Jacobian at ({gx}/16, {gy}/12)"
                if err < 1e-14:
                    converged = True
                    break
                sx = (j2 * ex - j1 * ey) / det
                sy = (j0 * ey - j1 * ex) / det
                scale = 1.0
                stepped = False
                for _ in range(12):
                    nx, ny = x - scale * sx, y - scale * sy
                    np0, np1, _, _, _ = project(nx, ny)
                    ne = (np0 - xd) ** 2 + (np1 - yd) ** 2
                    if math.isfinite(ne) and (nx * nx + ny * ny) < 16.0 and ne < err:
                        x, y = nx, ny
                        stepped = True
                        break
                    scale *= 0.5
                if not stepped:
                    return False, f"unproject line search failed at ({gx}/16, {gy}/12)"
            if not converged:
                return False, f"unproject did not converge at ({gx}/16, {gy}/12)"
    return True, "ok"


def detect_chessboard_corners(
    gray: np.ndarray,
    cols: int,
    rows: int,
    fast_only: bool = False,
) -> tuple[bool, np.ndarray | None]:
    """Detect chessboard inner corners; stretches dark frames for detection only."""
    pattern = (int(cols), int(rows))
    candidates = [gray]
    p99 = float(np.percentile(gray, 99))
    if 5.0 < p99 < 160.0:
        stretched = np.clip(gray.astype(np.float32) * (220.0 / p99), 0, 255).astype(np.uint8)
        candidates.append(stretched)
        if not fast_only:
            clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8)).apply(stretched)
            candidates.append(clahe)

    sb_flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    std_flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3 if fast_only else 1e-4)

    for img in candidates:
        if not fast_only:
            try:
                ok, corners = cv2.findChessboardCornersSB(img, pattern, flags=sb_flags)
                if ok and corners is not None:
                    return True, corners.reshape(-1, 1, 2).astype(np.float32)
            except cv2.error:
                pass
        ok, corners = cv2.findChessboardCorners(img, pattern, flags=std_flags)
        if ok and corners is not None:
            refined = cv2.cornerSubPix(gray, corners, (5, 5) if fast_only else (7, 7), (-1, -1), criteria)
            return True, refined.reshape(-1, 1, 2).astype(np.float32)
    return False, None


def render_chessboard_overlay_jpeg(
    base_jpeg: bytes,
    raw_frame: bytes,
    meta: dict[str, Any],
    cols: int,
    rows: int,
) -> tuple[bytes, np.ndarray | None]:
    """Detect chessboard on raw NV12 frame and render detected corners onto the live JPEG."""
    w = int(meta.get("width", 800))
    h = int(meta.get("height", 424))
    rgb = nv12_to_rgb(raw_frame, w, h)
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    ok, corners = detect_chessboard_corners(gray, cols, rows, fast_only=True)

    arr = np.frombuffer(base_jpeg, dtype=np.uint8)
    bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if bgr is None:
        return base_jpeg, corners if ok else None

    rot = int(meta.get("display_rotation_deg", 0))
    if ok and corners is not None:
        draw_corners = corners.copy()
        if rot == 180:
            draw_corners[:, 0, 0] = (w - 1) - draw_corners[:, 0, 0]
            draw_corners[:, 0, 1] = (h - 1) - draw_corners[:, 0, 1]
        cv2.drawChessboardCorners(bgr, (int(cols), int(rows)), draw_corners, True)
        tag = f"CHESSBOARD {cols}x{rows} OK"
        bg_col = (22, 128, 52)
    else:
        tag = f"CHESSBOARD {cols}x{rows} ..."
        bg_col = (15, 95, 160)

    (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
    x0 = max(6, bgr.shape[1] - tw - 18)
    cv2.rectangle(bgr, (x0, 6), (bgr.shape[1] - 6, th + 18), bg_col, -1)
    cv2.putText(bgr, tag, (x0 + 6, th + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA)

    enc_ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
    return (buf.tobytes() if enc_ok else base_jpeg), (corners if ok else None)


def solve_chessboard_calibration(
    samples: list[dict[str, Any]],
    cols: int,
    rows: int,
    square_mm: float,
    fix_k3: bool = True,
    mode: str = "raw10",
) -> dict[str, Any]:
    """Solve camera intrinsics + Brown-Conrady distortion from collected samples."""
    if len(samples) < 5:
        raise ValueError(f"至少需要 5 张棋盘格样本（当前 {len(samples)} 张）")
    width = int(samples[0]["width"])
    height = int(samples[0]["height"])
    for s in samples:
        if int(s["width"]) != width or int(s["height"]) != height:
            raise ValueError("所有标定样本必须具有相同分辨率，请清空后重新采集")

    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * (float(square_mm) / 1000.0)

    obj_points = [objp for _ in samples]
    img_points = [s["corners"] for s in samples]

    flags = cv2.CALIB_FIX_K3 if fix_k3 else 0
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, (width, height), None, None, flags=flags
    )

    fx = float(K[0, 0])
    fy = float(K[1, 1])
    cx = float(K[0, 2])
    cy = float(K[1, 2])
    d_flat = [float(v) for v in dist.ravel()[:5]]
    while len(d_flat) < 5:
        d_flat.append(0.0)
    if fix_k3:
        d_flat[4] = 0.0

    per_view_err: list[float] = []
    for i in range(len(samples)):
        proj, _ = cv2.projectPoints(obj_points[i], rvecs[i], tvecs[i], K, dist)
        diff = img_points[i].reshape(-1, 2).astype(np.float64) - proj.reshape(-1, 2).astype(np.float64)
        err = float(np.sqrt(np.mean(np.sum(diff * diff, axis=1))))
        per_view_err.append(round(err, 4))

    valid, valid_msg = validate_camera_model_monotonic(width, height, fx, fy, cx, cy, d_flat)
    hfov_deg = 2.0 * math.degrees(math.atan(width / (2.0 * fx)))
    vfov_deg = 2.0 * math.degrees(math.atan(height / (2.0 * fy)))
    model_text = format_camera_model_v1(mode, width, height, fx, fy, cx, cy, d_flat)
    sha256 = hashlib.sha256(model_text.encode("ascii")).hexdigest()

    return {
        "width": width,
        "height": height,
        "mode": mode,
        "sample_count": len(samples),
        "cols": int(cols),
        "rows": int(rows),
        "square_mm": float(square_mm),
        "fix_k3": bool(fix_k3),
        "rms_px": round(float(rms), 4),
        "per_view_err_px": per_view_err,
        "fx": round(fx, 6),
        "fy": round(fy, 6),
        "cx": round(cx, 6),
        "cy": round(cy, 6),
        "distortion": [round(v, 9) for v in d_flat],
        "hfov_deg": round(hfov_deg, 2),
        "vfov_deg": round(vfov_deg, 2),
        "monotonic_valid": valid,
        "monotonic_msg": valid_msg,
        "model_text": model_text.strip(),
        "sha256": sha256,
    }


# ── MTF02P Optical Flow Calibration Helpers & Solver ─────────────────────────

MTF_ALIGNMENT_NAMES: dict[int, str] = {
    0: "CW0 (默认正向)",
    1: "CW0 (0°)",
    2: "CW90 (顺时针90°)",
    3: "CW180 (顺时针180°)",
    4: "CW270 (顺时针270°)",
    5: "CW0_FLIP (镜像0°)",
    6: "CW90_FLIP (镜像90°)",
    7: "CW180_FLIP (镜像180°)",
    8: "CW270_FLIP (镜像270°, MTF02P默认)",
}

DEFAULT_MTF_CALIB: dict[str, Any] = {
    "alignment": 8,
    "rotation_deg": 0.0,
    "flow_scale": 4.0,
    "flow_delay_ms": 29.0,
}

FLOW_FLAG_MTF_OPEN = 1 << 0
FLOW_FLAG_MTF_VALID = 1 << 1
FLOW_FLAG_RANGE_VALID = 1 << 2
FLOW_FLAG_ATT_VALID = 1 << 3
FLOW_FLAG_IMU_VALID = 1 << 4


def parse_mtf_calib_file(text: str) -> dict[str, Any]:
    """Parse `/oem/drone/mtf_calib` key=value lines with defaults."""
    out = dict(DEFAULT_MTF_CALIB)
    out["exists"] = bool(text.strip())
    out["raw"] = text.strip()
    for line in text.splitlines():
        s = line.strip()
        if not s or s.startswith("#") or "=" not in s:
            continue
        k, v = s.split("=", 1)
        k, v = k.strip(), v.strip()
        try:
            if k == "mtf_alignment":
                a = int(v)
                if 0 <= a <= 8:
                    out["alignment"] = a
            elif k == "mtf_rotation_deg":
                r = float(v)
                if math.isfinite(r) and abs(r) <= 360.0:
                    out["rotation_deg"] = round(r, 3)
            elif k == "mtf_flow_scale":
                sc = float(v)
                if math.isfinite(sc) and 0.01 < sc <= 10000.0:
                    out["flow_scale"] = round(sc, 5)
            elif k == "mtf_flow_delay_ms":
                dl = float(v)
                if math.isfinite(dl) and 0.0 <= dl <= 100.0:
                    out["flow_delay_ms"] = round(dl, 2)
        except ValueError:
            continue
    return out


def format_mtf_calib_file(
    alignment: int,
    rotation_deg: float,
    flow_scale: float,
    flow_delay_ms: float,
) -> str:
    """Format `/oem/drone/mtf_calib` key=value lines read by onboard/camera_config.sh."""
    a = int(alignment)
    if a < 0 or a > 8:
        raise ValueError(f"mtf_alignment 超出范围 (0..8): {a}")
    rot = float(rotation_deg)
    if not math.isfinite(rot) or abs(rot) > 360.0:
        raise ValueError(f"mtf_rotation_deg 非法: {rot}")
    sc = float(flow_scale)
    if not math.isfinite(sc) or not (0.05 <= sc <= 1000.0):
        raise ValueError(f"mtf_flow_scale 超出合理范围: {sc}")
    dl = float(flow_delay_ms)
    if not math.isfinite(dl) or not (0.0 <= dl <= 100.0):
        raise ValueError(f"mtf_flow_delay_ms 超出范围 (0..100 ms): {dl}")
    return (
        "# MTF02P optical flow calibration\n"
        f"mtf_alignment={a}\n"
        f"mtf_rotation_deg={rot:.3f}\n"
        f"mtf_flow_scale={sc:.5f}\n"
        f"mtf_flow_delay_ms={dl:.2f}\n"
    )


def apply_mtf_alignment(fx: np.ndarray | float, fy: np.ndarray | float, alignment: int):
    """Apply INAV applySensorAlignment enum (0..8) identically to onboard/position_hold.c."""
    a = int(alignment)
    if a in (0, 1):
        return fx, fy
    if a == 2:
        return fy, -fx
    if a == 3:
        return -fx, -fy
    if a == 4:
        return -fy, fx
    if a == 5:
        return -fx, fy
    if a == 6:
        return fy, fx
    if a == 7:
        return fx, -fy
    if a == 8:
        return -fy, -fx
    raise ValueError(f"invalid alignment {alignment}")


def _gyro_antiderivative(gyro_t: np.ndarray, gyro_xy: np.ndarray):
    """Build exact piecewise-linear antiderivative matching position_hold.c flow_gyro()."""
    dt = np.diff(gyro_t)
    seg = 0.5 * (gyro_xy[:-1] + gyro_xy[1:]) * dt[:, None]
    cum = np.zeros_like(gyro_xy)
    cum[1:] = np.cumsum(seg, axis=0)

    def eval_F(t_arr: np.ndarray) -> np.ndarray:
        idx = np.clip(np.searchsorted(gyro_t, t_arr, side="right") - 1, 0, len(gyro_t) - 2)
        t0 = gyro_t[idx]
        dt_seg = np.maximum(1e-9, gyro_t[idx + 1] - t0)
        frac = (t_arr - t0) / dt_seg
        w0 = gyro_xy[idx]
        w1 = gyro_xy[idx + 1]
        gt = w0 + frac[:, None] * (w1 - w0)
        return cum[idx] + 0.5 * (w0 + gt) * (t_arr - t0)[:, None]

    return eval_F


def integrate_gyro_windows(
    gyro_t: np.ndarray,
    gyro_xy: np.ndarray,
    flow_rx_ms: np.ndarray,
    flow_dt_ms: np.ndarray,
    delay_ms: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Vectorized trapezoidal gyro integration over [rx - delay - dt, rx - delay].

    Returns (gyro_avg (N,2), covered_mask (N,)).
    """
    n = len(flow_rx_ms)
    out = np.zeros((n, 2), dtype=np.float64)
    if len(gyro_t) < 2 or n == 0:
        return out, np.zeros(n, dtype=bool)
    end = flow_rx_ms - float(delay_ms)
    interval = np.maximum(1e-3, flow_dt_ms)
    start = end - interval
    covered = (start >= gyro_t[0]) & (end <= gyro_t[-1]) & (flow_dt_ms >= 1.0) & (flow_dt_ms <= 100.0)
    if not np.any(covered):
        return out, covered
    eval_F = _gyro_antiderivative(gyro_t, gyro_xy)
    out[covered] = (eval_F(end[covered]) - eval_F(start[covered])) / interval[covered, None]
    return out, covered


def extract_flow_and_gyro(raw_samples: list[dict[str, Any]]) -> dict[str, Any]:
    """Deduplicate raw 70 Hz stream samples into gyro timeline and unique MTF packets."""
    gyro_t: list[float] = []
    gyro_xy: list[list[float]] = []
    last_gt = -1.0

    pkt_rx_ms: list[float] = []
    pkt_dt_s: list[float] = []
    pkt_fx: list[int] = []
    pkt_fy: list[int] = []
    pkt_fq: list[int] = []
    pkt_dist_mm: list[int] = []
    pkt_rq: list[int] = []
    pkt_clr_m: list[float] = []
    pkt_range_ok: list[bool] = []
    last_rx_us = 0

    for s in raw_samples:
        flags = int(s["flags"])
        gt = float(s["gyro_ms"])
        if (flags & FLOW_FLAG_IMU_VALID) and gt > last_gt and gt > 0.0:
            last_gt = gt
            gyro_t.append(gt)
            gyro_xy.append([float(s["gx"]), float(s["gy"])])

        rx_us = int(s["flow_rx_us"])
        dt_us = int(s["flow_delta_us"])
        if rx_us > last_rx_us and 1000 <= dt_us <= 100000:
            last_rx_us = rx_us
            dist_mm = int(s["dist_mm"])
            rq = int(s["rq"])
            att_ok = bool(flags & FLOW_FLAG_ATT_VALID)
            if att_ok:
                vcos = math.cos(math.radians(float(s["roll"]))) * math.cos(math.radians(float(s["pitch"])))
            else:
                vcos = 1.0
            range_ok = (rq > 0) and (80 <= dist_mm <= 6000) and (vcos > 0.55)
            clr_m = dist_mm * 0.001 * max(0.35, vcos) if dist_mm > 0 else 0.0
            pkt_rx_ms.append(rx_us * 0.001)
            pkt_dt_s.append(dt_us * 1e-6)
            pkt_fx.append(int(s["fx"]))
            pkt_fy.append(int(s["fy"]))
            pkt_fq.append(int(s["fq"]))
            pkt_dist_mm.append(dist_mm)
            pkt_rq.append(rq)
            pkt_clr_m.append(clr_m)
            pkt_range_ok.append(range_ok)

    return {
        "gyro_t": np.asarray(gyro_t, dtype=np.float64),
        "gyro_xy": np.asarray(gyro_xy, dtype=np.float64).reshape(-1, 2),
        "rx_ms": np.asarray(pkt_rx_ms, dtype=np.float64),
        "dt_s": np.asarray(pkt_dt_s, dtype=np.float64),
        "fx": np.asarray(pkt_fx, dtype=np.float64),
        "fy": np.asarray(pkt_fy, dtype=np.float64),
        "fq": np.asarray(pkt_fq, dtype=np.int32),
        "dist_mm": np.asarray(pkt_dist_mm, dtype=np.int32),
        "rq": np.asarray(pkt_rq, dtype=np.int32),
        "clr_m": np.asarray(pkt_clr_m, dtype=np.float64),
        "range_ok": np.asarray(pkt_range_ok, dtype=bool),
    }


def _solve_2d_procrustes(src: np.ndarray, dst: np.ndarray, fix_rot_zero: bool) -> tuple[float, float, float]:
    """Solve min ||alpha * R(theta) * src - dst||_2 with alpha > 0.

    Returns (alpha, theta_rad, rms).
    """
    denom = float(np.sum(src[:, 0] ** 2 + src[:, 1] ** 2))
    if denom <= 1e-12:
        return 0.25, 0.0, float("inf")
    A = float(np.sum(src[:, 0] * dst[:, 0] + src[:, 1] * dst[:, 1]))
    B = float(np.sum(src[:, 0] * dst[:, 1] - src[:, 1] * dst[:, 0]))
    if fix_rot_zero:
        theta = 0.0
        alpha = max(1e-4, A / denom)
    else:
        theta = math.atan2(B, A)
        alpha = max(1e-4, math.hypot(A, B) / denom)
    c, s = math.cos(theta), math.sin(theta)
    pred_x = alpha * (c * src[:, 0] - s * src[:, 1])
    pred_y = alpha * (s * src[:, 0] + c * src[:, 1])
    err = np.sum((pred_x - dst[:, 0]) ** 2 + (pred_y - dst[:, 1]) ** 2)
    rms = math.sqrt(float(err) / len(src))
    return alpha, theta, rms


def _eval_rotation_rms(
    unit_sx: np.ndarray,
    unit_sy: np.ndarray,
    gyro_avg: np.ndarray,
    scale: float,
    rot_deg: float,
) -> tuple[float, float]:
    rad = math.radians(rot_deg)
    c, s = math.cos(rad), math.sin(rad)
    alpha = 1.0 / scale
    fx = alpha * (c * unit_sx - s * unit_sy)
    fy = alpha * (s * unit_sx + c * unit_sy)
    err2 = (fx - gyro_avg[:, 0]) ** 2 + (fy - gyro_avg[:, 1]) ** 2
    rms = math.sqrt(float(np.mean(err2)))
    g_centered = gyro_avg - np.mean(gyro_avg, axis=0, keepdims=True)
    tot2 = float(np.sum(g_centered ** 2))
    r2 = 1.0 - float(np.sum(err2)) / tot2 if tot2 > 1e-12 else 0.0
    return rms, r2


def _eval_translation_segment(
    seg: dict[str, Any],
    alignment: int,
    rot_deg: float,
    scale: float,
    delay_ms: float,
    min_quality: int,
) -> dict[str, Any]:
    data = seg["data"]
    mask = (data["fq"] >= min_quality) & data["range_ok"]
    if not np.any(mask):
        return {"ok": False, "reason": "无有效高质/测距样本"}
    rx_ms = data["rx_ms"][mask]
    dt_s = data["dt_s"][mask]
    clr_m = data["clr_m"][mask]
    fx = data["fx"][mask]
    fy = data["fy"][mask]

    if len(data["gyro_t"]) >= 2:
        g_avg, cov = integrate_gyro_windows(data["gyro_t"], data["gyro_xy"], rx_ms, dt_s * 1000.0, delay_ms)
        if np.any(cov):
            rx_ms, dt_s, clr_m, fx, fy, g_avg = (
                rx_ms[cov], dt_s[cov], clr_m[cov], fx[cov], fy[cov], g_avg[cov]
            )
        else:
            g_avg = np.zeros((len(rx_ms), 2), dtype=np.float64)
    else:
        g_avg = np.zeros((len(rx_ms), 2), dtype=np.float64)

    deg_to_rad = math.pi / 180.0
    factor = deg_to_rad / (scale * dt_s)
    rx = fx * factor
    ry = fy * factor
    sx, sy = apply_mtf_alignment(rx, ry, alignment)
    rad = math.radians(rot_deg)
    c, s = math.cos(rad), math.sin(rad)
    flow_x = c * sx - s * sy
    flow_y = s * sx + c * sy
    vf = -(flow_y - g_avg[:, 1]) * clr_m
    vl = (flow_x - g_avg[:, 0]) * clr_m
    dx = float(np.sum(vf * dt_s))
    dy = float(np.sum(vl * dt_s))
    meas_m = math.hypot(dx, dy)
    gt_m = float(seg["distance_cm"]) / 100.0
    err_cm = (meas_m - gt_m) * 100.0
    err_pct = (meas_m - gt_m) / gt_m * 100.0 if gt_m > 1e-6 else 0.0
    return {
        "ok": True,
        "count": int(len(rx_ms)),
        "gt_cm": round(float(seg["distance_cm"]), 2),
        "direction": seg["direction"],
        "meas_cm": round(meas_m * 100.0, 2),
        "dx_cm": round(dx * 100.0, 2),
        "dy_cm": round(dy * 100.0, 2),
        "err_cm": round(err_cm, 2),
        "err_pct": round(err_pct, 2),
        "mean_h_m": round(float(np.mean(clr_m)), 3),
        "mean_q": round(float(np.mean(data["fq"][mask])), 1),
    }


def solve_flow_calibration(
    segments: list[dict[str, Any]],
    base_cfg: dict[str, Any] | None = None,
    lock_alignment: int | None = None,
    optimize_delay: bool = True,
    fix_rotation_zero: bool = False,
    min_quality: int = 65,
) -> dict[str, Any]:
    """Calibrate MTF02P (alignment, rotation_deg, flow_scale, flow_delay_ms) from bench segments."""
    cfg = dict(DEFAULT_MTF_CALIB)
    if base_cfg:
        cfg.update(base_cfg)
    base_align = int(cfg["alignment"])
    base_rot = float(cfg["rotation_deg"])
    base_scale = float(cfg["flow_scale"])
    base_delay = float(cfg["flow_delay_ms"])

    rot_segs = [s for s in segments if s["kind"] == "rotation"]
    trans_segs = [s for s in segments if s["kind"] == "translation"]
    static_segs = [s for s in segments if s["kind"] == "static"]
    if not rot_segs and not trans_segs:
        raise ValueError("至少需要 1 段「悬空旋转」或「已知距离平移」标定片段（静态校验段不能单独求解比例与轴向）")

    if lock_alignment is not None:
        a = int(lock_alignment)
        if not (0 <= a <= 8):
            raise ValueError("锁定轴向必须为 0..8")
        cand_aligns = [a]
    else:
        cand_aligns = [1, 2, 3, 4, 5, 6, 7, 8]

    deg_to_rad = math.pi / 180.0
    notes: list[str] = []

    solved_align = base_align
    solved_rot = 0.0 if fix_rotation_zero else base_rot
    solved_scale = base_scale
    solved_delay = base_delay

    rot_rms_before: float | None = None
    rot_rms_after: float | None = None
    rot_r2_after: float | None = None
    rot_packet_count = 0

    # ── Stage 1: Rotation segments -> alignment + delay_ms + rotation_deg (+ scale estimate) ──
    if rot_segs:
        all_rx: list[np.ndarray] = []
        all_dt: list[np.ndarray] = []
        all_ux: list[np.ndarray] = []
        all_uy: list[np.ndarray] = []
        seg_gyro_t: list[np.ndarray] = []
        seg_gyro_xy: list[np.ndarray] = []
        seg_slice_idx: list[int] = []

        for seg in rot_segs:
            d = seg["data"]
            mask = d["fq"] >= min_quality
            if len(d["gyro_t"]) < 2 or int(np.sum(mask)) < 5:
                continue
            rx = d["rx_ms"][mask]
            dt = d["dt_s"][mask]
            ux = d["fx"][mask] * deg_to_rad / dt
            uy = d["fy"][mask] * deg_to_rad / dt
            seg_gyro_t.append(d["gyro_t"])
            seg_gyro_xy.append(d["gyro_xy"])
            seg_slice_idx.append(len(all_rx))
            all_rx.append(rx)
            all_dt.append(dt)
            all_ux.append(ux)
            all_uy.append(uy)

        if not all_rx:
            raise ValueError("旋转标定片段缺少有效光流或飞控陀螺数据（请确认连接飞控且 flow_quality >= 65）")

        delay_grid = np.arange(0.0, 82.0, 2.0) if optimize_delay else np.array([base_delay], dtype=np.float64)

        def eval_at_delay(delay_val: float):
            g_list = []
            ux_list = []
            uy_list = []
            for idx in range(len(all_rx)):
                g_avg, cov = integrate_gyro_windows(
                    seg_gyro_t[idx], seg_gyro_xy[idx], all_rx[idx], all_dt[idx] * 1000.0, float(delay_val)
                )
                if np.any(cov):
                    g_list.append(g_avg[cov])
                    ux_list.append(all_ux[idx][cov])
                    uy_list.append(all_uy[idx][cov])
            if not g_list:
                return None
            G = np.vstack(g_list)
            UX = np.concatenate(ux_list)
            UY = np.concatenate(uy_list)
            if len(G) < 12:
                return None
            return G, UX, UY

        best_score = None  # tuple(rms_round, abs_theta_deg, align, delay, alpha, theta_deg, G, UX, UY)
        for dl in delay_grid:
            packed = eval_at_delay(float(dl))
            if packed is None:
                continue
            G, UX, UY = packed
            gyro_rms = float(np.sqrt(np.mean(np.sum(G ** 2, axis=1))))
            if gyro_rms < 0.08:
                continue
            for al in cand_aligns:
                sx, sy = apply_mtf_alignment(UX, UY, al)
                S = np.column_stack((sx, sy))
                alpha, theta_rad, rms = _solve_2d_procrustes(S, G, fix_rotation_zero)
                theta_deg = math.degrees(theta_rad)
                # Prefer minimum RMS; among equivalent 90° alignments (same parity),
                # pick the one keeping residual rotation angle smallest (<=45 deg).
                key = (round(rms, 5), abs(theta_deg))
                if best_score is None or key < best_score[:2]:
                    best_score = (*key, al, float(dl), alpha, theta_deg, rms, G, UX, UY)

        if best_score is None:
            raise ValueError("旋转标定片段运动幅度过小或陀螺时间窗未覆盖，请手持飞机明显俯仰/横滚摆动 6~12 秒")

        _, _, best_al, best_dl_coarse, _, _, _, _, _, _ = best_score

        if optimize_delay:
            fine_grid = np.arange(max(0.0, best_dl_coarse - 3.0), min(100.0, best_dl_coarse + 3.1), 0.5)
            best_fine = None
            for dl in fine_grid:
                packed = eval_at_delay(float(dl))
                if packed is None:
                    continue
                G, UX, UY = packed
                sx, sy = apply_mtf_alignment(UX, UY, best_al)
                S = np.column_stack((sx, sy))
                alpha, theta_rad, rms = _solve_2d_procrustes(S, G, fix_rotation_zero)
                theta_deg = math.degrees(theta_rad)
                if best_fine is None or rms < best_fine[0]:
                    best_fine = (rms, float(dl), alpha, theta_deg, G, UX, UY)
            if best_fine is not None:
                _, best_dl_coarse, alpha, theta_deg, G, UX, UY = best_fine
            else:
                _, _, best_al, best_dl_coarse, alpha, theta_deg, _, G, UX, UY = best_score
        else:
            _, _, best_al, best_dl_coarse, alpha, theta_deg, _, G, UX, UY = best_score

        solved_align = int(best_al)
        solved_delay = round(float(best_dl_coarse), 2)
        solved_rot = 0.0 if fix_rotation_zero else round(float(theta_deg), 3)
        solved_scale = round(1.0 / max(1e-4, float(alpha)), 5)
        rot_packet_count = int(len(G))

        # Baseline vs solved metrics on rotation dataset
        packed_base = eval_at_delay(base_delay)
        if packed_base is not None:
            Gb, UXb, UYb = packed_base
            sxb, syb = apply_mtf_alignment(UXb, UYb, base_align)
            rot_rms_before, _ = _eval_rotation_rms(sxb, syb, Gb, base_scale, base_rot)
        sx_a, sy_a = apply_mtf_alignment(UX, UY, solved_align)
        rot_rms_after, rot_r2_after = _eval_rotation_rms(sx_a, sy_a, G, solved_scale, solved_rot)
        if not trans_segs:
            notes.append("仅使用旋转片段求解：scale 可能受手持摆动旋转中心力臂的轻微影响，建议追加一段 100cm 直尺平移以锁定精确 scale。")

    # ── Stage 2: Translation segments -> exact flow_scale (+ alignment/rot if no rot_segs) ──
    if trans_segs:
        dir_vecs = {
            "fwd": np.array([1.0, 0.0], dtype=np.float64),
            "back": np.array([-1.0, 0.0], dtype=np.float64),
            "left": np.array([0.0, 1.0], dtype=np.float64),
            "right": np.array([0.0, -1.0], dtype=np.float64),
        }

        def build_trans_terms(align_val: int):
            terms = []
            for seg in trans_segs:
                d = seg["data"]
                mask = (d["fq"] >= min_quality) & d["range_ok"]
                if int(np.sum(mask)) < 3:
                    continue
                rx_ms = d["rx_ms"][mask]
                dt_s = d["dt_s"][mask]
                clr_m = d["clr_m"][mask]
                fx = d["fx"][mask]
                fy = d["fy"][mask]
                if len(d["gyro_t"]) >= 2:
                    g_avg, cov = integrate_gyro_windows(d["gyro_t"], d["gyro_xy"], rx_ms, dt_s * 1000.0, solved_delay)
                    if not np.any(cov):
                        continue
                    rx_ms, dt_s, clr_m, fx, fy, g_avg = (
                        rx_ms[cov], dt_s[cov], clr_m[cov], fx[cov], fy[cov], g_avg[cov]
                    )
                else:
                    g_avg = np.zeros((len(rx_ms), 2), dtype=np.float64)
                    notes.append("平移片段缺少飞控陀螺数据，按零角速度处理（请确保平移过程保持机身水平不旋转）。")

                ux = fx * deg_to_rad
                uy = fy * deg_to_rad
                sx, sy = apply_mtf_alignment(ux, uy, align_val)
                # Body vector contribution at scale=1: sum(h_k * [-sy_k, sx_k])
                s_vec = np.array([
                    float(np.sum(clr_m * (-sy))),
                    float(np.sum(clr_m * sx)),
                ], dtype=np.float64)
                g_vec = np.array([
                    float(np.sum(clr_m * (-g_avg[:, 1]) * dt_s)),
                    float(np.sum(clr_m * g_avg[:, 0] * dt_s)),
                ], dtype=np.float64)
                gt_m = float(seg["distance_cm"]) / 100.0
                direction = str(seg.get("direction", "any"))
                terms.append((s_vec, g_vec, gt_m, direction))
            return terms

        dir_terms = [t for t in build_trans_terms(solved_align) if t[3] in dir_vecs]

        # If no rotation segments were given and directional translation exists, identify best alignment
        if not rot_segs and dir_terms and lock_alignment is None:
            best_t_score = None
            # Prefer parity of base_align when only 1D axis is observed
            base_parity = 0 if base_align <= 4 else 1
            for al in cand_aligns:
                terms = [t for t in build_trans_terms(al) if t[3] in dir_vecs]
                if not terms:
                    continue
                src = np.vstack([t[0] for t in terms])
                dst = np.vstack([t[2] * dir_vecs[t[3]] + t[1] for t in terms])
                alpha, theta_rad, rms = _solve_2d_procrustes(src, dst, fix_rotation_zero)
                theta_deg = math.degrees(theta_rad)
                parity = 0 if al <= 4 else 1
                key = (round(rms, 4), 0 if parity == base_parity else 1, abs(theta_deg))
                if best_t_score is None or key < best_t_score[:3]:
                    best_t_score = (*key, al, alpha, theta_deg)
            if best_t_score is not None:
                _, _, _, solved_align, alpha_t, theta_t_deg = best_t_score
                if not fix_rotation_zero:
                    solved_rot = round(float(theta_t_deg), 3)
                solved_scale = round(1.0 / max(1e-4, float(alpha_t)), 5)
                notes.append("无旋转片段时仅靠单轴平移无法区分镜像轴向(FLIP)，已优先沿用当前轴向镜像奇偶性；建议追加一段旋转标定。")

        terms = build_trans_terms(solved_align)
        if not terms:
            raise ValueError("平移标定片段缺少有效光流或 ToF 测距样本（需满足 flow_quality >= 65 且 80 <= distance_mm <= 6000）")

        dir_terms = [t for t in terms if t[3] in dir_vecs]
        if dir_terms:
            src = np.vstack([t[0] for t in dir_terms])
            dst = np.vstack([t[2] * dir_vecs[t[3]] + t[1] for t in dir_terms])
            if not rot_segs and not fix_rotation_zero:
                alpha_t, theta_rad, _ = _solve_2d_procrustes(src, dst, False)
                solved_rot = round(math.degrees(theta_rad), 3)
            else:
                rad = math.radians(solved_rot)
                c, s = math.cos(rad), math.sin(rad)
                rot_src = np.column_stack((c * src[:, 0] - s * src[:, 1], s * src[:, 0] + c * src[:, 1]))
                denom = float(np.sum(rot_src ** 2))
                if denom <= 1e-9:
                    raise ValueError("平移片段光流位移过小，无法求解 scale")
                alpha_t = max(1e-4, float(np.sum(rot_src * dst)) / denom)
            solved_scale = round(1.0 / alpha_t, 5)
        else:
            # Scalar distance-only ("any" direction): solve alpha > 0 minimizing sum((||alpha * R * s - g|| - D)^2)
            rad = math.radians(solved_rot)
            c, s = math.cos(rad), math.sin(rad)
            rot_s_list = []
            g_list = []
            d_list = []
            for s_vec, g_vec, gt_m, _ in terms:
                rs = np.array([c * s_vec[0] - s * s_vec[1], s * s_vec[0] + c * s_vec[1]], dtype=np.float64)
                if np.linalg.norm(rs) > 1e-6:
                    rot_s_list.append(rs)
                    g_list.append(g_vec)
                    d_list.append(gt_m)
            if not rot_s_list:
                raise ValueError("平移片段光流位移过小，无法求解 scale")
            if len(rot_s_list) == 1:
                rs, gv, D = rot_s_list[0], g_list[0], d_list[0]
                a2 = float(np.dot(rs, rs))
                sg = float(np.dot(rs, gv))
                disc = sg * sg + a2 * (D * D - float(np.dot(gv, gv)))
                alpha_t = (sg + math.sqrt(max(1e-12, disc))) / a2
            else:
                def loss_fn(a: float) -> float:
                    return sum(
                        (float(np.linalg.norm(a * rs - gv)) - D) ** 2
                        for rs, gv, D in zip(rot_s_list, g_list, d_list)
                    )
                grid = np.linspace(0.02, 2.0, 400)
                best_a = float(grid[int(np.argmin([loss_fn(float(x)) for x in grid]))])
                lo, hi = max(1e-4, best_a - 0.02), best_a + 0.02
                phi = (math.sqrt(5.0) - 1.0) / 2.0
                for _ in range(32):
                    m1 = hi - phi * (hi - lo)
                    m2 = lo + phi * (hi - lo)
                    if loss_fn(m1) < loss_fn(m2):
                        hi = m2
                    else:
                        lo = m1
                alpha_t = 0.5 * (lo + hi)
            solved_scale = round(1.0 / max(1e-4, alpha_t), 5)

    # Clamp solved parameters to safe bounds
    solved_rot = ((solved_rot + 180.0) % 360.0) - 180.0
    if not (0.1 <= solved_scale <= 100.0):
        raise ValueError(f"求解得到的 flow_scale={solved_scale:.3f} 超出合理物理范围 (0.1..100)，请检查样本质量或真值距离")

    # ── Evaluate each segment before & after ──
    trans_evals: list[dict[str, Any]] = []
    for seg in trans_segs:
        ev_before = _eval_translation_segment(seg, base_align, base_rot, base_scale, base_delay, min_quality)
        ev_after = _eval_translation_segment(seg, solved_align, solved_rot, solved_scale, solved_delay, min_quality)
        trans_evals.append({
            "id": seg["id"],
            "label": seg["label"],
            "before": ev_before,
            "after": ev_after,
        })

    static_evals: list[dict[str, Any]] = []
    for seg in static_segs:
        d = seg["data"]
        mask = (d["fq"] >= min_quality) & d["range_ok"]
        if np.any(mask):
            rx_ms = d["rx_ms"][mask]
            dt_s = d["dt_s"][mask]
            clr_m = d["clr_m"][mask]
            if len(d["gyro_t"]) >= 2:
                g_avg, cov = integrate_gyro_windows(d["gyro_t"], d["gyro_xy"], rx_ms, dt_s * 1000.0, solved_delay)
                if np.any(cov):
                    rx_ms, dt_s, clr_m = rx_ms[cov], dt_s[cov], clr_m[cov]
                    fx, fy = d["fx"][mask][cov], d["fy"][mask][cov]
                    g_avg = g_avg[cov]
                else:
                    fx, fy = d["fx"][mask], d["fy"][mask]
                    g_avg = np.zeros((len(rx_ms), 2), dtype=np.float64)
            else:
                fx, fy = d["fx"][mask], d["fy"][mask]
                g_avg = np.zeros((len(rx_ms), 2), dtype=np.float64)
            factor = deg_to_rad / (solved_scale * dt_s)
            sx, sy = apply_mtf_alignment(fx * factor, fy * factor, solved_align)
            rad = math.radians(solved_rot)
            c, s = math.cos(rad), math.sin(rad)
            vf = -((s * sx + c * sy) - g_avg[:, 1]) * clr_m
            vl = ((c * sx - s * sy) - g_avg[:, 0]) * clr_m
            vel_rms = math.sqrt(float(np.mean(vf ** 2 + vl ** 2)))
            drift_cm = math.hypot(float(np.sum(vf * dt_s)), float(np.sum(vl * dt_s))) * 100.0
            static_evals.append({
                "id": seg["id"],
                "label": seg["label"],
                "vel_rms_m_s": round(vel_rms, 4),
                "bias_fwd_m_s": round(float(np.mean(vf)), 4),
                "bias_left_m_s": round(float(np.mean(vl)), 4),
                "drift_cm": round(drift_cm, 2),
                "tof_std_mm": round(float(np.std(d["dist_mm"][mask])), 1),
                "mean_q": round(float(np.mean(d["fq"][mask])), 1),
            })

    calib_text = format_mtf_calib_file(solved_align, solved_rot, solved_scale, solved_delay)
    return {
        "alignment": int(solved_align),
        "alignment_name": MTF_ALIGNMENT_NAMES.get(int(solved_align), str(solved_align)),
        "rotation_deg": round(float(solved_rot), 3),
        "flow_scale": round(float(solved_scale), 5),
        "flow_delay_ms": round(float(solved_delay), 2),
        "base": {
            "alignment": base_align,
            "rotation_deg": round(base_rot, 3),
            "flow_scale": round(base_scale, 5),
            "flow_delay_ms": round(base_delay, 2),
        },
        "rot_packet_count": rot_packet_count,
        "rot_rms_before_rad_s": round(rot_rms_before, 4) if rot_rms_before is not None else None,
        "rot_rms_after_rad_s": round(rot_rms_after, 4) if rot_rms_after is not None else None,
        "rot_r2_after": round(rot_r2_after, 4) if rot_r2_after is not None else None,
        "translation_evals": trans_evals,
        "static_evals": static_evals,
        "notes": notes,
        "calib_text": calib_text.strip(),
        "sha256": hashlib.sha256(calib_text.encode("ascii")).hexdigest(),
    }


def _ssh_exec_bounded(
    client: paramiko.SSHClient,
    cmd: str,
    timeout: float = 6.0,
    max_out: int = 65536,
    max_err: int = 16384,
) -> tuple[int, str, str]:
    """Execute an SSH command with bounded channel open, I/O, and exit-status wait."""
    _, stdout, stderr = client.exec_command(cmd, timeout=timeout)
    chan = stdout.channel
    chan.settimeout(timeout)
    out_buf = bytearray()
    err_buf = bytearray()
    deadline = time.monotonic() + timeout
    try:
        while True:
            did_io = False
            while chan.recv_ready():
                chunk = chan.recv(4096)
                if not chunk:
                    break
                if len(out_buf) < max_out:
                    out_buf.extend(chunk[: max_out - len(out_buf)])
                did_io = True
            while chan.recv_stderr_ready():
                chunk = chan.recv_stderr(4096)
                if not chunk:
                    break
                if len(err_buf) < max_err:
                    err_buf.extend(chunk[: max_err - len(err_buf)])
                did_io = True
            if chan.exit_status_ready() and not chan.recv_ready() and not chan.recv_stderr_ready():
                code = chan.recv_exit_status()
                if code == -1:
                    raise RuntimeError("SSH 通道已关闭（连接已断开或被重置）")
                return code, out_buf.decode("utf-8", errors="replace"), err_buf.decode("utf-8", errors="replace")
            if time.monotonic() >= deadline:
                raise TimeoutError(f"远端命令执行超时 ({timeout:.1f}s)")
            if not did_io:
                time.sleep(0.01)
    finally:
        try:
            chan.close()
        except Exception:
            pass


def _compute_detection_quality(
    meta: dict[str, Any],
    history: deque[tuple[bool, bool, float, float, float]],
) -> dict[str, Any]:
    """Compute vision detection quality focusing on flicker/dropouts and position jitter."""
    valid = bool(meta.get("valid"))
    lamp_pair = bool(meta.get("lamp_pair"))
    point_only = bool(meta.get("point_only"))
    debug = meta.get("debug") if isinstance(meta.get("debug"), dict) else {}
    geom_valid = bool(debug.get("geometry_valid")) or bool(meta.get("board_quad"))
    contrast = float(meta.get("contrast") or 0.0)
    yellow = float(meta.get("yellow") or 0.0)
    fill = float(meta.get("fill") or 0.0)
    area = int(meta.get("area") or 0)

    det_q = debug.get("det_q")
    if isinstance(det_q, list) and len(det_q) >= 6:
        # True onboard per-camera-frame statistics from RV1103 drone_shadow
        source = "onboard"
        streak = int(det_q[0])
        trailing_miss = int(det_q[1])
        flicker_drops = int(det_q[2])
        pos_jitter_px = float(det_q[3])
        len_jitter_px = float(det_q[4])
        n = int(det_q[5])
    else:
        # Fallback to preview-stream history (e.g. Shadow mode or older board binary)
        source = "preview"
        items = list(history)
        n = len(items)

        trailing_miss = 0
        for item in reversed(items):
            if not item[0]:
                trailing_miss += 1
            else:
                break

        streak = 0
        for item in reversed(items):
            if item[0]:
                streak += 1
            else:
                break

        flicker_drops = 0
        i = 0
        while i < n:
            if not items[i][0]:
                j = i
                while j < n and not items[j][0]:
                    j += 1
                run_len = j - i
                if i > 0 and j < n and run_len <= 4:
                    flicker_drops += 1
                i = j
            else:
                i += 1

        pos_diffs: list[float] = []
        len_diffs: list[float] = []
        for k in range(1, n):
            v0, _, cx0, cy0, l0 = items[k - 1]
            v1, _, cx1, cy1, l1 = items[k]
            if v0 and v1:
                pos_diffs.append(math.hypot(cx1 - cx0, cy1 - cy0))
                if l0 > 0.0 and l1 > 0.0:
                    len_diffs.append(abs(l1 - l0))
        pos_jitter_px = (sum(pos_diffs) / len(pos_diffs)) if pos_diffs else 0.0
        len_jitter_px = (sum(len_diffs) / len(len_diffs)) if len_diffs else 0.0

    # If target is currently absent (or gone for >= 5 frames), report 无目标 immediately
    if not valid and trailing_miss >= 5:
        score = 0
        level, label = "none", "无目标"
    elif not valid:
        # Brief 1..4 frame dropout while target was recently present -> flag as flickering!
        score = max(10, 35 - trailing_miss * 6)
        level, label = "weak", "掉帧"
    else:
        if lamp_pair:
            base = 55.0 if geom_valid else 48.0
        elif point_only:
            base = 32.0
        else:
            base = 25.0
        contrast_pts = min(max(contrast, 0.0) / 60.0, 1.0) * 25.0
        geom_pts = (10.0 if geom_valid else 0.0) + min(max(fill, 0.0) / 0.5, 1.0) * 10.0
        # Penalize flicker dropouts and high frame-to-frame jitter
        flicker_penalty = min(flicker_drops * 12.0, 45.0)
        jitter_penalty = min(max(pos_jitter_px - 2.0, 0.0) * 2.5, 25.0)
        score = int(round(max(1.0, min(100.0, base + contrast_pts + geom_pts - flicker_penalty - jitter_penalty))))
        if score >= 75 and flicker_drops == 0:
            level, label = "excellent", "稳定"
        elif score >= 45:
            level, label = "good", "轻抖" if flicker_drops > 0 or pos_jitter_px > 4.0 else "良"
        else:
            level, label = "weak", "闪烁" if flicker_drops >= 2 else "弱"

    return {
        "source": source,
        "score": score,
        "level": level,
        "label": label,
        "streak": streak,
        "flicker_drops": flicker_drops,
        "pos_jitter_px": round(pos_jitter_px, 1),
        "len_jitter_px": round(len_jitter_px, 1),
        "window_frames": n,
        "contrast": round(contrast, 1),
        "yellow": round(yellow, 2),
        "fill": round(fill, 2),
        "area": area,
        "geometry_valid": geom_valid,
    }


class RealDroneManager:
    """Manages SSH connection, live MJPEG preview, V4L2 tuning, config, and calibration."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._conn_gen = 0
        self._ssh: paramiko.SSHClient | None = None
        self._stream_stdout: Any = None
        self._reader_thread: threading.Thread | None = None
        self._preview_state: PreviewState | None = None
        self._det_history: deque[tuple[bool, bool, float, float, float]] = deque(maxlen=30)

        self.connected = False
        self.host = "172.32.0.93"
        self.user = "root"
        self.password = "luckfox"
        self.stream_mode = "viewer"  # "viewer" or "shadow"
        self.every = 6
        self.display_rotation_deg = 0
        self.policy_was_running = False
        self.remote_pid = ""
        self.last_error = ""
        self.logs: list[dict[str, str]] = []

        # Cached board configuration snapshot
        self.board_status: dict[str, Any] = {}
        self.v4l2_ctrls: dict[str, int] = {}
        self.board_config: dict[str, Any] = {}

        # Interactive calibration session & live overlay
        self.calib_cols = 9
        self.calib_rows = 7
        self.calib_square_mm = 20.0
        self.calib_fix_k3 = True
        self.calib_overlay = False
        self.calib_live_detected = False
        self._last_live_corners: np.ndarray | None = None
        self._last_live_seq = -1
        self.calib_samples: list[dict[str, Any]] = []
        self.calib_result: dict[str, Any] | None = None

        # High-rate MTF02P + FC gyro optical-flow calibration session
        self._flow_stdout: Any = None
        self._flow_thread: threading.Thread | None = None
        self._flow_remote_pid = ""
        self._flow_running = False
        self.flow_stream_error = ""
        self.flow_cfg: dict[str, Any] = dict(DEFAULT_MTF_CALIB)
        self._flow_last_rx_us = 0
        self._flow_last_gt_ms = -1.0
        self._flow_live_gyro: deque[tuple[float, float, float]] = deque(maxlen=60)
        self._flow_wave: deque[dict[str, Any]] = deque(maxlen=140)
        self._flow_t0_us: int | None = None
        self.flow_live: dict[str, Any] = {
            "running": False,
            "samples": 0,
            "packets": 0,
            "mtf_open": False,
            "mtf_valid": False,
            "range_valid": False,
            "imu_valid": False,
            "flow_x": 0,
            "flow_y": 0,
            "flow_quality": 0,
            "distance_mm": 0,
            "range_quality": 0,
            "flow_rate_body": [0.0, 0.0],
            "gyro_avg": [0.0, 0.0],
            "vel_body": [0.0, 0.0],
            "disp_fwd_m": 0.0,
            "disp_left_m": 0.0,
            "disp_path_m": 0.0,
            "roll_deg": 0.0,
            "pitch_deg": 0.0,
            "yaw_deg": 0.0,
        }
        self.flow_recording = False
        self.flow_rec_kind = "rotation"
        self.flow_rec_distance_cm = 100.0
        self.flow_rec_direction = "any"
        self.flow_rec_started_t = 0.0
        self._flow_rec_samples: list[dict[str, Any]] = []
        self.flow_segments: list[dict[str, Any]] = []
        self.flow_result: dict[str, Any] | None = None

    def _log(self, msg: str, level: str = "info") -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        with self._lock:
            self.logs.append({"t": ts, "level": level, "msg": msg})
            if len(self.logs) > 80:
                self.logs = self.logs[-80:]

    def _exec_ctrl(self, cmd: str, timeout: float = 6.0) -> tuple[int, str, str]:
        with self._lock:
            client = self._ssh
            if client is None or not self.connected:
                raise RuntimeError("未连接真机，请先点击连接")
            transport = client.get_transport()
            if transport is None or not transport.is_active():
                self.connected = False
                raise RuntimeError("SSH 连接已断开，请重新连接")
        try:
            return _ssh_exec_bounded(client, cmd, timeout=timeout)
        except Exception as exc:
            transport = client.get_transport()
            if transport is None or not transport.is_active():
                with self._lock:
                    if self._ssh is client:
                        self.connected = False
            if "Timeout opening channel" in str(exc):
                raise RuntimeError(
                    f"SSH 通道打开超时 (Timeout opening channel)：板端可能正忙或 USB 连接拥塞，请稍候或点击「断开连接」后重连"
                ) from exc
            raise

    def connect(
        self,
        host: str = "172.32.0.93",
        user: str = "root",
        password: str = "luckfox",
        mode: str = "viewer",
        every: int = 6,
        rotation: int = 0,
    ) -> dict[str, Any]:
        if mode not in ("viewer", "shadow"):
            raise ValueError("mode 仅支持 viewer 或 shadow")
        every = max(1, min(100, int(every)))
        rotation = 180 if int(rotation) == 180 else 0

        self.disconnect()
        with self._lock:
            self._conn_gen += 1
            my_gen = self._conn_gen

        ssh = paramiko.SSHClient()
        ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())

        try:
            self._log(f"正在连接真机 {user}@{host} ({mode})...")
            ssh.connect(
                host, username=user, password=password,
                timeout=8, banner_timeout=8, auth_timeout=8,
                allow_agent=False, look_for_keys=False,
            )
            transport = ssh.get_transport()
            if transport is not None:
                transport.set_keepalive(10)
        except Exception as exc:
            msg = str(exc)
            if "timed out" in msg.lower() or isinstance(exc, TimeoutError):
                msg = (
                    f"SSH 连接 {host}:22 超时。请检查：1) 板端是否已上电并通过 USB 连接；"
                    f"2) Windows USB RNDIS 网卡 IPv4 是否已设为 172.32.0.100 / 255.255.255.0。"
                )
            self.last_error = msg
            self._log(f"连接失败: {msg}", "error")
            try:
                ssh.close()
            except Exception:
                pass
            raise RuntimeError(msg) from exc

        with self._lock:
            if self._conn_gen != my_gen:
                try:
                    ssh.close()
                except Exception:
                    pass
                return self.get_status()
            self._ssh = ssh
            self.host = host
            self.user = user
            self.password = password
            self.stream_mode = mode
            self.every = every
            self.display_rotation_deg = rotation
            self.connected = True
            self.last_error = ""

        try:
            self.refresh_board_info()
        except Exception as exc:
            self._log(f"读取板端信息警告: {exc}", "warn")

        stream_ok = False
        try:
            self._start_stream(mode=mode, every=every, rotation=rotation)
            self._log(f"真机已连接，原生分辨率视频流已启动 ({mode}, every={every})", "ok")
            stream_ok = True
        except Exception as exc:
            # Keep SSH connected so the user can inspect status, start policy, or switch mode
            full_msg = str(exc)
            short_msg = full_msg.splitlines()[0] if full_msg else "视频流启动失败"
            if len(short_msg) > 120:
                short_msg = short_msg[:117] + "..."
            self.last_error = short_msg
            self._log(f"SSH 已连接，但视频流启动失败: {short_msg}", "warn")
        if stream_ok:
            try:
                self._start_flow_stream()
            except Exception as exc:
                self.flow_stream_error = str(exc)
        return self.get_status()

    def _start_stream(self, mode: str, every: int, rotation: int) -> None:
        self._stop_stream()
        with self._lock:
            ssh = self._ssh
            if ssh is None:
                raise RuntimeError("SSH 连接未建立")

        remote_pid = "/run/drone-preview-" + uuid.uuid4().hex + ".pid"
        policy_was_running = False

        if mode == "viewer":
            if not remote_running(ssh):
                _, pid_out_s, _ = _ssh_exec_bounded(ssh, "pidof drone_shadow 2>/dev/null || true", timeout=4.0)
                if not pid_out_s.strip():
                    self._log("检测到板端常驻策略未运行，正在自动启动策略服务...", "info")
                    start_code, _, st_err_s = _ssh_exec_bounded(ssh, "/oem/drone/start_policy.sh", timeout=15.0)
                    if start_code != 0:
                        raise RuntimeError(f"板端策略服务未运行且自动启动失败: {st_err_s.strip() or start_code}")
                    try:
                        self.refresh_board_info()
                    except Exception:
                        pass
            # Policy already decimates shm frames by --viewer-every 4 (~18.75 Hz).
            viewer_step = max(1, (every + 2) // 4)
            # Always stream native camera resolution (`full`) without downsampling.
            command = (
                f"echo $$ > {remote_pid}; "
                f"exec /oem/drone/viewer_stream /tmp/drone-viewer.shm {viewer_step} full"
            )
        else:
            policy_was_running = remote_running(ssh)
            if policy_was_running:
                _, current_s, _ = _ssh_exec_bounded(
                    ssh,
                    'printf "runtime_owners="; pidof drone_shadow || printf "\\n"; '
                    "cat /tmp/drone-policy.status 2>/dev/null; "
                    "tail -n 8 /tmp/drone-policy.log 2>/dev/null",
                    timeout=5.0,
                )
                if not shadow_pause_allowed(current_s):
                    raise RuntimeError(
                        "Shadow 独占模式要求飞机处于未解锁(disarmed)且接管关闭状态；飞行观察请使用 Viewer 共享模式"
                    )
                stop_code, _, _ = _ssh_exec_bounded(ssh, "/oem/drone/stop_policy.sh", timeout=10.0)
                if stop_code != 0:
                    raise RuntimeError("停止常驻策略服务失败")
            command = f"/oem/drone/run_preview.sh {every} {remote_pid}"

        state = PreviewState(rotation)
        with self._lock:
            self._det_history.clear()
        _, stdout, _ = ssh.exec_command(command, timeout=8.0)
        stdout.channel.settimeout(12)

        def _reader() -> None:
            try:
                while state.running:
                    line = bytearray()
                    while not line.endswith(b"\n"):
                        chunk = stdout.channel.recv(1)
                        if not chunk:
                            raise OSError("板端摄像头视频流已关闭")
                        line.extend(chunk)
                        if len(line) > 4096:
                            raise ValueError("帧头超长")
                    if not line.startswith(b"FRAME "):
                        continue
                    meta = parse_header(line)
                    frame = read_exact(stdout.channel, meta["frame_bytes"])
                    if frame is None:
                        raise OSError("摄像头帧数据不完整")
                    with state.condition:
                        meta["display_rotation_deg"] = state.display_rotation_deg
                    jpeg = make_jpeg(frame, meta)
                    with self._lock:
                        do_overlay = self.calib_overlay
                        cols, rows = self.calib_cols, self.calib_rows
                    if do_overlay:
                        jpeg, corners = render_chessboard_overlay_jpeg(jpeg, frame, meta, cols, rows)
                        with self._lock:
                            self.calib_live_detected = corners is not None
                            self._last_live_corners = corners
                            self._last_live_seq = state.sequence + 1
                    else:
                        with self._lock:
                            self.calib_live_detected = False
                            self._last_live_corners = None
                    state.publish(jpeg, frame, meta)
                    with self._lock:
                        self._det_history.append((
                            bool(meta.get("valid")),
                            bool(meta.get("lamp_pair")),
                            float(meta.get("cx") or 0.0),
                            float(meta.get("cy") or 0.0),
                            float(meta.get("lamp_length") or 0.0),
                        ))
            except Exception as exc:
                state.error = str(exc)
                with self._lock:
                    self.last_error = str(exc)
            finally:
                state.close()

        reader = threading.Thread(target=_reader, daemon=True)
        reader.start()

        with state.condition:
            state.condition.wait_for(lambda: state.jpeg is not None or not state.running, timeout=12.0)

        if state.jpeg is None:
            msg = first_frame_failure(ssh, stdout.channel, mode, state.error)
            state.close()
            try:
                stdout.channel.close()
            except Exception:
                pass
            try:
                _ssh_exec_bounded(ssh, f"rm -f {remote_pid}", timeout=2.5)
            except Exception:
                pass
            if policy_was_running:
                try:
                    _ssh_exec_bounded(ssh, "/oem/drone/start_policy.sh", timeout=6.0)
                except Exception:
                    pass
            # Extract concise first-line error for status bar; keep details clean
            summary = next((ln.strip() for ln in msg.splitlines() if ln.strip() and not ln.strip().startswith("{")), msg)
            if "Board policy log:" in msg:
                summary = msg.split("Board policy log:", 1)[0].replace("\n", " ").strip()
            raise RuntimeError(summary or "未收到摄像头首帧，请检查策略服务或切换 Shadow 模式")

        with self._lock:
            if self._ssh is not ssh or not self.connected:
                state.close()
                try:
                    stdout.channel.close()
                except Exception:
                    pass
                return
            self._preview_state = state
            self._stream_stdout = stdout
            self._reader_thread = reader
            self.remote_pid = remote_pid
            self.policy_was_running = policy_was_running
            self.stream_mode = mode
            self.every = every
            self.display_rotation_deg = rotation
            self.last_error = ""

    def _stop_stream(self, remote_cleanup: bool = True) -> None:
        self._stop_flow_stream(remote_cleanup=remote_cleanup)
        with self._lock:
            state = self._preview_state
            stdout = self._stream_stdout
            ssh = self._ssh
            remote_pid = self.remote_pid
            mode = self.stream_mode
            policy_was_running = self.policy_was_running
            self._preview_state = None
            self._stream_stdout = None
            self._reader_thread = None
            self.remote_pid = ""
            self.policy_was_running = False
            self.calib_live_detected = False
            self._last_live_corners = None

        if state is not None:
            try:
                state.close()
            except Exception:
                pass
        if stdout is not None:
            try:
                stdout.channel.close()
            except Exception:
                pass
        if remote_cleanup and ssh is not None:
            try:
                transport = ssh.get_transport()
                if transport is not None and transport.is_active():
                    if remote_pid:
                        cmd = f"if [ -f {remote_pid} ]; then kill -TERM $(cat {remote_pid}) 2>/dev/null || true; fi; "
                        if mode == "viewer":
                            cmd += f"rm -f {remote_pid}"
                        else:
                            cmd += f"i=0; while [ -f {remote_pid} ] && [ $i -lt 30 ]; do i=$((i + 1)); sleep 0.1; done"
                        _ssh_exec_bounded(ssh, cmd, timeout=4.0)
                    if policy_was_running:
                        _ssh_exec_bounded(ssh, "/oem/drone/start_policy.sh", timeout=6.0)
            except Exception as exc:
                self._log(f"清理远端视频流异常: {exc}", "warn")

    def disconnect(self) -> dict[str, Any]:
        with self._lock:
            self._conn_gen += 1
            ssh = self._ssh
            was_connected = self.connected
            state = self._preview_state
            stdout = self._stream_stdout
            remote_pid = self.remote_pid
            mode = self.stream_mode
            policy_was_running = self.policy_was_running
            flow_stdout = self._flow_stdout
            flow_pid = self._flow_remote_pid

            self._ssh = None
            self.connected = False
            self._preview_state = None
            self._stream_stdout = None
            self._reader_thread = None
            self.remote_pid = ""
            self.policy_was_running = False
            self.calib_live_detected = False
            self._last_live_corners = None
            self._flow_running = False
            self._flow_stdout = None
            self._flow_thread = None
            self._flow_remote_pid = ""
            self.flow_live["running"] = False

        # Close local channels & state immediately so reader/MJPEG threads unblock at once
        if state is not None:
            try:
                state.close()
            except Exception:
                pass
        for ch_owner in (stdout, flow_stdout):
            if ch_owner is not None:
                try:
                    ch_owner.channel.close()
                except Exception:
                    pass

        if ssh is not None:
            def _bg_cleanup() -> None:
                try:
                    transport = ssh.get_transport()
                    if transport is not None and transport.is_active():
                        if flow_pid:
                            try:
                                _ssh_exec_bounded(
                                    ssh,
                                    f"if [ -f {flow_pid} ]; then kill -TERM $(cat {flow_pid}) 2>/dev/null || true; rm -f {flow_pid}; fi",
                                    timeout=1.5,
                                )
                            except Exception:
                                pass
                        if remote_pid:
                            try:
                                cmd = f"if [ -f {remote_pid} ]; then kill -TERM $(cat {remote_pid}) 2>/dev/null || true; fi; "
                                if mode == "viewer":
                                    cmd += f"rm -f {remote_pid}"
                                else:
                                    cmd += f"i=0; while [ -f {remote_pid} ] && [ $i -lt 15 ]; do i=$((i + 1)); sleep 0.1; done"
                                _ssh_exec_bounded(ssh, cmd, timeout=2.0)
                            except Exception:
                                pass
                        if policy_was_running:
                            try:
                                _ssh_exec_bounded(ssh, "/oem/drone/start_policy.sh", timeout=3.0)
                            except Exception:
                                pass
                except Exception:
                    pass
                finally:
                    try:
                        ssh.close()
                    except Exception:
                        pass

            cleanup_t = threading.Thread(target=_bg_cleanup, daemon=True)
            cleanup_t.start()
            # Wait briefly for clean remote teardown; never block if SSH transport is wedged
            cleanup_t.join(timeout=1.0)

        if was_connected:
            self._log("已断开真机连接")
        return self.get_status()

    def toggle_rotation(self) -> int:
        with self._lock:
            self.display_rotation_deg = 180 - self.display_rotation_deg
            if self._preview_state is not None:
                with self._preview_state.condition:
                    self._preview_state.display_rotation_deg = self.display_rotation_deg
            return self.display_rotation_deg

    def refresh_board_info(self) -> dict[str, Any]:
        """Read board status, V4L2 sensor controls, and /oem/drone config files."""
        _, st_out, _ = self._exec_ctrl("/oem/drone/status_policy.sh 2>/dev/null || true")
        board_status = parse_policy_status(st_out)

        _, v4l_out, _ = self._exec_ctrl(
            f"v4l2-ctl -d {DEFAULT_V4L2_SUBDEV} "
            "--get-ctrl=exposure,analogue_gain,vertical_blanking,test_pattern 2>/dev/null || true"
        )
        v4l2_ctrls = parse_v4l2_ctrls(v4l_out)

        _, cfg_out, _ = self._exec_ctrl(
            "echo '---CAM_MODE---'; cat /oem/drone/camera_mode 2>/dev/null || echo raw10; "
            "echo '---RUNTIME_PARAMS---'; cat /oem/drone/runtime_params 2>/dev/null || true; "
            "echo '---MODEL_800---'; cat /oem/drone/camera_model_raw10_800x424 2>/dev/null || true; "
            "echo '---MODEL_NV12---'; cat /oem/drone/camera_model_nv12_800x424 2>/dev/null || true; "
            "echo '---MTF_CALIB---'; cat /oem/drone/mtf_calib 2>/dev/null || true"
        )
        sections: dict[str, str] = {}
        cur = ""
        for line in cfg_out.splitlines():
            if line.startswith("---") and line.endswith("---"):
                cur = line.strip("-")
                sections[cur] = ""
            elif cur:
                sections[cur] += (line + "\n")

        cam_mode = (sections.get("CAM_MODE", "raw10").strip() or "raw10")
        mission_enabled, runtime_params = parse_board_runtime_params(sections.get("RUNTIME_PARAMS", ""))
        model_raw10 = sections.get("MODEL_800", "").strip()
        model_nv12 = sections.get("MODEL_NV12", "").strip()
        mtf_calib = parse_mtf_calib_file(sections.get("MTF_CALIB", ""))

        board_config = {
            "camera_mode": cam_mode,
            "mission_enabled": mission_enabled,
            "runtime_params": runtime_params,
            "camera_model_raw10_800x424": model_raw10,
            "camera_model_nv12_800x424": model_nv12,
            "mtf_calib": mtf_calib,
        }

        with self._lock:
            self.board_status = board_status
            self.v4l2_ctrls = v4l2_ctrls
            self.board_config = board_config
            if not self._flow_running:
                self.flow_cfg = {
                    "alignment": mtf_calib["alignment"],
                    "rotation_deg": mtf_calib["rotation_deg"],
                    "flow_scale": mtf_calib["flow_scale"],
                    "flow_delay_ms": mtf_calib["flow_delay_ms"],
                }
        return {
            "board_status": board_status,
            "v4l2_ctrls": v4l2_ctrls,
            "board_config": board_config,
        }

    def set_v4l2_ctrls(self, params: dict[str, Any]) -> dict[str, int]:
        """Apply SC3336 V4L2 subdev controls live without touching /dev/video0."""
        allowed = {
            "exposure": (1, 4000),
            "analogue_gain": (32, 4096),
            "vertical_blanking": (16, 4000),
            "test_pattern": (0, 4),
        }
        assignments: list[str] = []
        for k, (lo, hi) in allowed.items():
            if k in params and params[k] is not None:
                v = max(lo, min(hi, int(params[k])))
                assignments.append(f"{k}={v}")
        if not assignments:
            raise ValueError("未提供有效的相机 V4L2 参数")
        ctrl_str = ",".join(assignments)
        code, _, err = self._exec_ctrl(
            f"v4l2-ctl -d {DEFAULT_V4L2_SUBDEV} --set-ctrl={shlex.quote(ctrl_str)}"
        )
        if code != 0:
            raise RuntimeError(f"设置相机参数失败: {err.strip() or code}")
        _, v4l_out, _ = self._exec_ctrl(
            f"v4l2-ctl -d {DEFAULT_V4L2_SUBDEV} "
            "--get-ctrl=exposure,analogue_gain,vertical_blanking,test_pattern 2>/dev/null || true"
        )
        ctrls = parse_v4l2_ctrls(v4l_out)
        with self._lock:
            self.v4l2_ctrls = ctrls
        self._log(f"已应用 SC3336 参数: {ctrl_str}", "ok")
        return ctrls

    def update_board_config(self, cfg: dict[str, Any]) -> dict[str, Any]:
        """Update /oem/drone/camera_mode and unified /oem/drone/runtime_params (including mission_enabled)."""
        cmds: list[str] = []
        if "camera_mode" in cfg:
            mode = str(cfg["camera_mode"]).strip()
            if mode not in ("raw10", "nv12"):
                raise ValueError("camera_mode 必须为 raw10 或 nv12")
            cmds.append(
                f"printf '%s\\n' {shlex.quote(mode)} > /oem/drone/camera_mode.tmp && "
                "mv /oem/drone/camera_mode.tmp /oem/drone/camera_mode"
            )

        if isinstance(cfg.get("runtime_params"), dict) or "mission_enabled" in cfg:
            cur_bc = self.board_config or {}
            rp_in = cfg.get("runtime_params") if isinstance(cfg.get("runtime_params"), dict) else cur_bc.get("runtime_params") or {}
            mission_enabled = _parse_bool_flag(
                cfg["mission_enabled"] if "mission_enabled" in cfg else cur_bc.get("mission_enabled"),
                False,
            )
            rp_text = format_runtime_params_file(rp_in, mission_enabled=mission_enabled)
            cmds.append(
                f"printf '%s' {shlex.quote(rp_text)} > /oem/drone/runtime_params.tmp && "
                "mv /oem/drone/runtime_params.tmp /oem/drone/runtime_params && "
                "rm -f /oem/drone/mission_mode"
            )

        if not cmds:
            raise ValueError("没有需要更新的板端配置项")

        code, _, err = self._exec_ctrl(" && ".join(cmds) + " && sync")
        if code != 0:
            raise RuntimeError(f"写入板端配置失败: {err.strip() or code}")
        self._log("已更新板端常用运行参数 (/oem/drone)", "ok")
        if cfg.get("restart_policy"):
            self.policy_service_action("restart")
        return self.refresh_board_info()

    def policy_service_action(self, action: str) -> dict[str, Any]:
        """Safely start, stop, or restart the onboard policy supervisor."""
        if action not in ("start", "stop", "restart"):
            raise ValueError("action 仅支持 start / stop / restart")
        if action in ("stop", "restart"):
            # Safety guard: refuse stopping active armed/override flight
            _, st_raw, _ = self._exec_ctrl(
                'printf "runtime_owners="; pidof drone_shadow || printf "\\n"; '
                "cat /tmp/drone-policy.status 2>/dev/null; "
                "tail -n 8 /tmp/drone-policy.log 2>/dev/null"
            )
            if not shadow_pause_allowed(st_raw):
                raise RuntimeError("安全拦截：检测到飞机已解锁或处于接管状态，禁止远程停止/重启策略服务")
        if action == "stop":
            if self.stream_mode == "viewer":
                self._stop_stream()
            code, out, err = self._exec_ctrl("/oem/drone/stop_policy.sh", timeout=15)
        elif action == "start":
            code, out, err = self._exec_ctrl("/oem/drone/start_policy.sh", timeout=15)
        else:
            if self.stream_mode == "viewer":
                self._stop_stream()
            code, out, err = self._exec_ctrl(
                "/oem/drone/stop_policy.sh && /oem/drone/start_policy.sh", timeout=20
            )
        if code != 0:
            raise RuntimeError(f"服务操作 {action} 失败: {err.strip() or out.strip() or code}")
        self._log(f"机载策略服务 {action} 成功: {out.strip()}", "ok")
        if action in ("start", "restart") and self.stream_mode == "viewer":
            if not self.connected or self._ssh is None:
                return self.get_status()
            try:
                self._start_stream(mode="viewer", every=self.every, rotation=self.display_rotation_deg)
                self._start_flow_stream()
            except Exception as exc:
                if not self.connected or self._ssh is None:
                    return self.get_status()
                self.last_error = str(exc).splitlines()[0][:120]
                self._log(f"策略已启动，但视频/光流重连失败: {self.last_error}", "warn")
        return self.refresh_board_info()

    # ── Camera Calibration Workflow ──────────────────────────────────────────

    def set_calib_config(
        self,
        cols: int | None = None,
        rows: int | None = None,
        square_mm: float | None = None,
        fix_k3: bool | None = None,
        overlay: bool | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            if cols is not None:
                self.calib_cols = max(3, min(20, int(cols)))
            if rows is not None:
                self.calib_rows = max(3, min(20, int(rows)))
            if square_mm is not None:
                self.calib_square_mm = max(2.0, min(500.0, float(square_mm)))
            if fix_k3 is not None:
                self.calib_fix_k3 = bool(fix_k3)
            if overlay is not None:
                self.calib_overlay = bool(overlay)
                if not self.calib_overlay:
                    self.calib_live_detected = False
                    self._last_live_corners = None
        return self.get_calib_state()

    def capture_calib_sample(
        self,
        cols: int | None = None,
        rows: int | None = None,
        square_mm: float | None = None,
        fix_k3: bool | None = None,
    ) -> dict[str, Any]:
        self.set_calib_config(cols=cols, rows=rows, square_mm=square_mm, fix_k3=fix_k3)
        with self._lock:
            c, r = self.calib_cols, self.calib_rows
            state = self._preview_state

        if state is None or not state.running:
            raise RuntimeError("当前无实时视频流，请先连接真机")
        with state.condition:
            raw = state.raw_frame
            meta = dict(state.meta) if state.meta else None
            seq = state.sequence
        if not raw or not meta:
            raise RuntimeError("尚未收到摄像头图像帧")

        w = int(meta["width"])
        h = int(meta["height"])
        rgb = nv12_to_rgb(raw, w, h)

        with self._lock:
            cached = self._last_live_corners if self._last_live_seq == seq else None
        if cached is not None and len(cached) == c * r:
            corners = cached.copy()
        else:
            gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
            ok, corners = detect_chessboard_corners(gray, c, r, fast_only=False)
            if not ok or corners is None:
                raise RuntimeError(f"未检测到 {c}×{r} 棋盘格内角点，请调整棋盘格位置/光照或核对行列数")

        # Render compact preview thumbnail with drawn chessboard corners
        vis = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        cv2.drawChessboardCorners(vis, (c, r), corners, True)
        thumb = cv2.resize(vis, (200, int(200 * h / w)), interpolation=cv2.INTER_AREA)
        _, jpg = cv2.imencode(".jpg", thumb, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
        thumb_b64 = "data:image/jpeg;base64," + base64.b64encode(jpg.tobytes()).decode("ascii")

        xs = corners[:, 0, 0]
        ys = corners[:, 0, 1]
        sample = {
            "id": uuid.uuid4().hex[:8],
            "width": w,
            "height": h,
            "corners": corners,
            "raw_nv12": raw,
            "thumb_b64": thumb_b64,
            "bbox_norm": [
                round(float(xs.min()) / w, 3),
                round(float(ys.min()) / h, 3),
                round(float(xs.max()) / w, 3),
                round(float(ys.max()) / h, 3),
            ],
            "captured_at": datetime.now().strftime("%H:%M:%S"),
        }
        with self._lock:
            self.calib_samples.append(sample)
            self.calib_result = None
            idx = len(self.calib_samples)
        self._log(f"标定样本 #{idx} 采集成功 ({w}×{h}, {c}×{r} 角点)", "ok")
        return self.get_calib_state()

    def delete_calib_sample(self, sample_id: str) -> dict[str, Any]:
        with self._lock:
            self.calib_samples = [s for s in self.calib_samples if s["id"] != sample_id]
            self.calib_result = None
        return self.get_calib_state()

    def clear_calib_samples(self) -> dict[str, Any]:
        with self._lock:
            self.calib_samples.clear()
            self.calib_result = None
        self._log("已清空棋盘格标定样本")
        return self.get_calib_state()

    def solve_calibration(
        self,
        cols: int | None = None,
        rows: int | None = None,
        square_mm: float | None = None,
        fix_k3: bool | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            if cols is not None:
                self.calib_cols = int(cols)
            if rows is not None:
                self.calib_rows = int(rows)
            if square_mm is not None:
                self.calib_square_mm = float(square_mm)
            if fix_k3 is not None:
                self.calib_fix_k3 = bool(fix_k3)
            samples = list(self.calib_samples)
            mode = self.board_config.get("camera_mode", "raw10")
            c, r, sq, fk3 = self.calib_cols, self.calib_rows, self.calib_square_mm, self.calib_fix_k3

        result = solve_chessboard_calibration(samples, c, r, sq, fix_k3=fk3, mode=mode)
        with self._lock:
            self.calib_result = result
        self._log(
            f"标定求解完成: RMS={result['rms_px']}px, fx={result['fx']:.1f}, fy={result['fy']:.1f}, "
            f"FOV={result['hfov_deg']}°×{result['vfov_deg']}°, 单调性={'通过' if result['monotonic_valid'] else '失败'}",
            "ok" if result["monotonic_valid"] else "warn",
        )
        return self.get_calib_state()

    def deploy_calibration(self, sync_local_hw: bool = False, restart_policy: bool = False) -> dict[str, Any]:
        with self._lock:
            result = dict(self.calib_result) if self.calib_result else None
            samples = list(self.calib_samples)
        if result is None:
            raise RuntimeError("请先采集样本并点击「计算标定」")
        if not result.get("monotonic_valid"):
            raise RuntimeError(f"标定模型未通过单调性校验 ({result.get('monotonic_msg')})，禁止部署到板端")

        mode = result["mode"]
        w, h = result["width"], result["height"]
        model_name = f"camera_model_{mode}_{w}x{h}"
        remote_path = f"/oem/drone/{model_name}"
        model_text = result["model_text"] + "\n"

        # Save local calibration archive in work/calibration/<timestamp>/
        ts = datetime.now().strftime("%Y%m%d-%H%M%S")
        out_dir = WORK_CALIB_DIR / f"webui-{mode}-{w}x{h}-{ts}"
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / model_name).write_text(model_text, encoding="utf-8")
        (out_dir / "calibration_result.json").write_text(
            json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        for i, s in enumerate(samples):
            (out_dir / f"sample_{i:02d}_{s['id']}.nv12").write_bytes(s["raw_nv12"])

        # Deploy atomically to board with backup
        b64 = base64.b64encode(model_text.encode("ascii")).decode("ascii")
        cmd = (
            f"if [ -f {remote_path} ]; then cp {remote_path} {remote_path}.bak.{ts}; fi && "
            f"echo {shlex.quote(b64)} | base64 -d > {remote_path}.tmp && "
            f"mv {remote_path}.tmp {remote_path} && "
            f"cat {remote_path}"
        )
        code, out, err = self._exec_ctrl(cmd)
        if code != 0:
            raise RuntimeError(f"写入板端模型失败: {err.strip() or code}")

        synced_hw = False
        if sync_local_hw and HW_CFG_PATH.is_file():
            hw = json.loads(HW_CFG_PATH.read_text(encoding="utf-8"))
            cam = hw.setdefault("cam", {})
            cam["width"] = w
            cam["height"] = h
            cam["proc_width"] = w
            cam["fx"] = result["fx"]
            cam["fy"] = result["fy"]
            cam["cx"] = result["cx"]
            cam["cy"] = result["cy"]
            cam["distortion"] = result["distortion"]
            cam["hfov_deg"] = result["hfov_deg"]
            HW_CFG_PATH.write_text(json.dumps(hw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            synced_hw = True
        if sync_local_hw and SIM_PROFILE_PATH.is_file():
            prof = json.loads(SIM_PROFILE_PATH.read_text(encoding="utf-8"))
            sc = prof.setdefault("sensors", {}).setdefault("camera", {})
            sc["width"] = w
            sc["height"] = h
            sc["fx"] = result["fx"]
            sc["fy"] = result["fy"]
            sc["cx"] = result["cx"]
            sc["cy"] = result["cy"]
            sc["distortion"] = result["distortion"]
            SIM_PROFILE_PATH.write_text(json.dumps(prof, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

        self._log(f"标定模型已写入板端 {remote_path}，存档至 {out_dir.relative_to(ROOT)}", "ok")
        if synced_hw:
            self._log("已同步更新本地 cfg/hardware-current.json", "ok")
        if restart_policy:
            self.policy_service_action("restart")
        self.refresh_board_info()
        return {
            "ok": True,
            "remote_path": remote_path,
            "local_archive": str(out_dir.relative_to(ROOT)),
            "synced_local_hw": synced_hw,
            "deployed_content": out.strip(),
        }

    def get_calib_state(self) -> dict[str, Any]:
        with self._lock:
            samples_view = [
                {
                    "id": s["id"],
                    "width": s["width"],
                    "height": s["height"],
                    "thumb_b64": s["thumb_b64"],
                    "bbox_norm": s["bbox_norm"],
                    "captured_at": s["captured_at"],
                }
                for s in self.calib_samples
            ]
            return {
                "cols": self.calib_cols,
                "rows": self.calib_rows,
                "square_mm": self.calib_square_mm,
                "fix_k3": self.calib_fix_k3,
                "overlay": self.calib_overlay,
                "live_detected": self.calib_live_detected,
                "samples": samples_view,
                "result": self.calib_result,
            }

    # ── MTF02P Optical Flow High-Rate Stream & Calibration Workflow ─────────

    def _stop_flow_stream(self, remote_cleanup: bool = True) -> None:
        with self._lock:
            stdout = self._flow_stdout
            ssh = self._ssh
            pid_file = self._flow_remote_pid
            self._flow_running = False
            self._flow_stdout = None
            self._flow_thread = None
            self._flow_remote_pid = ""
            self.flow_live["running"] = False

        if stdout is not None:
            try:
                stdout.channel.close()
            except Exception:
                pass
        if remote_cleanup and ssh is not None and pid_file:
            try:
                transport = ssh.get_transport()
                if transport is not None and transport.is_active():
                    _ssh_exec_bounded(
                        ssh,
                        f"if [ -f {pid_file} ]; then kill -TERM $(cat {pid_file}) 2>/dev/null || true; rm -f {pid_file}; fi",
                        timeout=2.5,
                    )
            except Exception:
                pass

    def _start_flow_stream(self) -> None:
        self._stop_flow_stream()
        with self._lock:
            ssh = self._ssh
            if ssh is None or not self.connected:
                raise RuntimeError("未连接真机")
            self._flow_last_rx_us = 0
            self._flow_last_gt_ms = -1.0
            self._flow_live_gyro.clear()
            self._flow_wave.clear()
            self._flow_t0_us = None
            self.flow_stream_error = ""
            self.flow_live["samples"] = 0
            self.flow_live["packets"] = 0

        flow_pid = "/run/drone-flow-" + uuid.uuid4().hex + ".pid"
        cmd = f"echo $$ > {flow_pid}; exec /oem/drone/viewer_stream --flow /tmp/drone-flow.shm"
        _, stdout, stderr = ssh.exec_command(cmd, timeout=6.0)
        stdout.channel.settimeout(8)

        first_ready = threading.Event()
        err_holder: list[str] = []

        def _flow_reader() -> None:
            buf = ""
            try:
                while self._flow_running:
                    chunk = stdout.channel.recv(4096)
                    if not chunk:
                        break
                    buf += chunk.decode("utf-8", errors="replace")
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        line = line.strip()
                        if not line:
                            continue
                        if line.startswith("FLOW_CFG "):
                            cfg = dict(self.flow_cfg)
                            for tok in line.split()[1:]:
                                if "=" in tok:
                                    k, v = tok.split("=", 1)
                                    if k == "align":
                                        cfg["alignment"] = int(v)
                                    elif k == "scale":
                                        cfg["flow_scale"] = float(v)
                                    elif k == "rot":
                                        cfg["rotation_deg"] = float(v)
                                    elif k == "delay":
                                        cfg["flow_delay_ms"] = float(v)
                            with self._lock:
                                self.flow_cfg = cfg
                                self.flow_live["running"] = True
                            first_ready.set()
                        elif line.startswith("FLOW "):
                            parts = line.split()
                            if len(parts) < 19:
                                continue
                            sample = {
                                "seq": int(parts[1]),
                                "t_us": int(parts[2]),
                                "flow_rx_us": int(parts[3]),
                                "flow_delta_us": int(parts[4]),
                                "range_rx_ms": int(parts[5]),
                                "gyro_ms": float(parts[6]),
                                "fx": int(parts[7]),
                                "fy": int(parts[8]),
                                "dist_mm": int(parts[9]),
                                "fq": int(parts[10]),
                                "rq": int(parts[11]),
                                "flags": int(parts[12]),
                                "gx": float(parts[13]),
                                "gy": float(parts[14]),
                                "gz": float(parts[15]),
                                "roll": float(parts[16]),
                                "pitch": float(parts[17]),
                                "yaw": float(parts[18]),
                            }
                            self._ingest_flow_sample(sample)
                            first_ready.set()
            except Exception as exc:
                err_holder.append(str(exc))
            finally:
                try:
                    rem_err = stderr.read(4096).decode("utf-8", errors="replace").strip()
                except Exception:
                    rem_err = ""
                with self._lock:
                    self._flow_running = False
                    self.flow_live["running"] = False
                    if err_holder or rem_err:
                        msg = rem_err or err_holder[0]
                        if "usage" in msg.lower() or "unrecognized" in msg.lower() or "no flow calibration" in msg.lower() or not first_ready.is_set():
                            self.flow_stream_error = (
                                f"板端高频光流流不可用 ({msg})；若尚未更新板端程序，请先编译并部署 onboard/build/arm/ 的 drone_shadow 与 viewer_stream"
                            )
                        else:
                            self.flow_stream_error = msg
                try:
                    transport = ssh.get_transport()
                    if transport is not None and transport.is_active():
                        _ssh_exec_bounded(ssh, f"rm -f {flow_pid}", timeout=2.0)
                except Exception:
                    pass
                first_ready.set()

        with self._lock:
            self._flow_running = True
            self._flow_stdout = stdout
            self._flow_remote_pid = flow_pid
            t = threading.Thread(target=_flow_reader, daemon=True)
            self._flow_thread = t
            t.start()

        first_ready.wait(timeout=3.5)
        with self._lock:
            if not self._flow_running and self.flow_stream_error:
                raise RuntimeError(self.flow_stream_error)

    def _ingest_flow_sample(self, s: dict[str, Any]) -> None:
        with self._lock:
            if self._flow_t0_us is None:
                self._flow_t0_us = s["t_us"]
            self.flow_live["running"] = True
            self.flow_live["samples"] += 1
            flags = s["flags"]
            self.flow_live["mtf_open"] = bool(flags & FLOW_FLAG_MTF_OPEN)
            self.flow_live["mtf_valid"] = bool(flags & FLOW_FLAG_MTF_VALID)
            self.flow_live["range_valid"] = bool(flags & FLOW_FLAG_RANGE_VALID)
            self.flow_live["imu_valid"] = bool(flags & FLOW_FLAG_IMU_VALID)
            self.flow_live["flow_x"] = s["fx"]
            self.flow_live["flow_y"] = s["fy"]
            self.flow_live["flow_quality"] = s["fq"]
            self.flow_live["distance_mm"] = s["dist_mm"]
            self.flow_live["range_quality"] = s["rq"]
            self.flow_live["roll_deg"] = s["roll"]
            self.flow_live["pitch_deg"] = s["pitch"]
            self.flow_live["yaw_deg"] = s["yaw"]

            if (flags & FLOW_FLAG_IMU_VALID) and s["gyro_ms"] > self._flow_last_gt_ms and s["gyro_ms"] > 0.0:
                self._flow_last_gt_ms = s["gyro_ms"]
                self._flow_live_gyro.append((s["gyro_ms"], s["gx"], s["gy"]))

            if self.flow_recording:
                self._flow_rec_samples.append(s)

            rx_us = s["flow_rx_us"]
            dt_us = s["flow_delta_us"]
            if rx_us > self._flow_last_rx_us and 1000 <= dt_us <= 100000:
                self._flow_last_rx_us = rx_us
                self.flow_live["packets"] += 1
                cfg = self.flow_cfg
                scale = max(0.05, float(cfg.get("flow_scale", 4.0)))
                align = int(cfg.get("alignment", 8))
                rot_rad = math.radians(float(cfg.get("rotation_deg", 0.0)))
                delay_ms = float(cfg.get("flow_delay_ms", 29.0))
                dt_s = dt_us * 1e-6
                factor = (math.pi / 180.0) / (scale * dt_s)
                ux, uy = apply_mtf_alignment(s["fx"] * factor, s["fy"] * factor, align)
                c, sn = math.cos(rot_rad), math.sin(rot_rad)
                flow_bx = float(c * ux - sn * uy)
                flow_by = float(sn * ux + c * uy)

                gx_avg, gy_avg = s["gx"], s["gy"]
                if len(self._flow_live_gyro) >= 2:
                    arr = np.asarray(self._flow_live_gyro, dtype=np.float64)
                    g_out, cov = integrate_gyro_windows(
                        arr[:, 0], arr[:, 1:3],
                        np.array([rx_us * 0.001]), np.array([dt_us * 0.001]), delay_ms
                    )
                    if cov[0]:
                        gx_avg, gy_avg = float(g_out[0, 0]), float(g_out[0, 1])

                vcos = math.cos(math.radians(s["roll"])) * math.cos(math.radians(s["pitch"])) if (flags & FLOW_FLAG_ATT_VALID) else 1.0
                clr_m = s["dist_mm"] * 0.001 * max(0.35, vcos) if (s["dist_mm"] > 0 and s["rq"] > 0) else 0.0
                vf = -(flow_by - gy_avg) * clr_m
                vl = (flow_bx - gx_avg) * clr_m

                self.flow_live["flow_rate_body"] = [round(flow_bx, 4), round(flow_by, 4)]
                self.flow_live["gyro_avg"] = [round(gx_avg, 4), round(gy_avg, 4)]
                self.flow_live["vel_body"] = [round(vf, 4), round(vl, 4)]

                if s["fq"] >= 65 and clr_m >= 0.08:
                    self.flow_live["disp_fwd_m"] = round(self.flow_live["disp_fwd_m"] + vf * dt_s, 4)
                    self.flow_live["disp_left_m"] = round(self.flow_live["disp_left_m"] + vl * dt_s, 4)
                    self.flow_live["disp_path_m"] = round(self.flow_live["disp_path_m"] + math.hypot(vf, vl) * dt_s, 4)

                t_rel = round((s["t_us"] - self._flow_t0_us) * 1e-6, 3)
                self._flow_wave.append({
                    "t": t_rel,
                    "fx": round(flow_bx, 3),
                    "fy": round(flow_by, 3),
                    "gx": round(gx_avg, 3),
                    "gy": round(gy_avg, 3),
                    "fq": int(s["fq"]),
                })

    def start_flow_stream(self) -> dict[str, Any]:
        self._start_flow_stream()
        self._log("已连接板端高频光流/陀螺校准流 (/tmp/drone-flow.shm)", "ok")
        return self.get_flow_state()

    def reset_flow_odometry(self) -> dict[str, Any]:
        with self._lock:
            self.flow_live["disp_fwd_m"] = 0.0
            self.flow_live["disp_left_m"] = 0.0
            self.flow_live["disp_path_m"] = 0.0
        return self.get_flow_state()

    def start_flow_recording(
        self,
        kind: str = "rotation",
        distance_cm: float = 100.0,
        direction: str = "any",
    ) -> dict[str, Any]:
        if kind not in ("rotation", "translation", "static"):
            raise ValueError("标定片段类型仅支持 rotation / translation / static")
        if direction not in ("any", "fwd", "back", "left", "right"):
            raise ValueError("平移方向仅支持 any / fwd / back / left / right")
        dist = float(distance_cm)
        if kind == "translation" and not (5.0 <= dist <= 2000.0):
            raise ValueError("平移真值距离须在 5 ~ 2000 cm 之间")

        with self._lock:
            if not self.connected:
                raise RuntimeError("请先连接真机")
            running = self._flow_running
        if not running:
            self._start_flow_stream()

        with self._lock:
            self._flow_rec_samples = []
            self.flow_rec_kind = kind
            self.flow_rec_distance_cm = round(dist, 2)
            self.flow_rec_direction = direction
            self.flow_rec_started_t = time.monotonic()
            self.flow_recording = True
            self.flow_live["disp_fwd_m"] = 0.0
            self.flow_live["disp_left_m"] = 0.0
            self.flow_live["disp_path_m"] = 0.0
        kind_cn = {"rotation": "悬空旋转", "translation": f"平移 {dist:.0f}cm ({direction})", "static": "静态噪底"}.get(kind, kind)
        self._log(f"开始采集光流标定片段: {kind_cn}")
        return self.get_flow_state()

    def stop_flow_recording(self) -> dict[str, Any]:
        with self._lock:
            if not self.flow_recording:
                raise RuntimeError("当前未在录制光流标定片段")
            self.flow_recording = False
            raw = list(self._flow_rec_samples)
            self._flow_rec_samples = []
            kind = self.flow_rec_kind
            dist_cm = self.flow_rec_distance_cm
            direction = self.flow_rec_direction
            dur_s = max(0.0, time.monotonic() - self.flow_rec_started_t)

        if len(raw) < 10:
            raise RuntimeError(f"采集样本过少 ({len(raw)} 条)，请检查板端高频光流流是否正常后再试")

        data = extract_flow_and_gyro(raw)
        n_pkt = len(data["rx_ms"])
        if n_pkt < 8:
            raise RuntimeError(f"有效 MTF02P 光流包过少 ({n_pkt} 个)，请确认 UART3 MTF02P 接线与供电正常")

        mean_q = float(np.mean(data["fq"])) if n_pkt else 0.0
        valid_r = data["clr_m"][data["range_ok"]]
        mean_h = float(np.mean(valid_r)) if len(valid_r) else 0.0
        dir_cn = {"any": "任意方向", "fwd": "+X前", "back": "-X后", "left": "+Y左", "right": "-Y右"}.get(direction, direction)
        if kind == "rotation":
            label = f"悬空旋转 ({dur_s:.1f}s)"
        elif kind == "translation":
            label = f"平移 {dist_cm:.0f}cm [{dir_cn}]"
        else:
            label = f"静态校验 ({dur_s:.1f}s)"

        seg = {
            "id": uuid.uuid4().hex[:8],
            "kind": kind,
            "label": label,
            "distance_cm": dist_cm,
            "direction": direction,
            "duration_s": round(dur_s, 2),
            "packet_count": n_pkt,
            "gyro_count": int(len(data["gyro_t"])),
            "mean_quality": round(mean_q, 1),
            "mean_height_m": round(mean_h, 3),
            "captured_at": datetime.now().strftime("%H:%M:%S"),
            "data": data,
            "raw_samples": raw,
        }
        with self._lock:
            self.flow_segments.append(seg)
            self.flow_result = None
            idx = len(self.flow_segments)
        self._log(
            f"光流片段 #{idx} 已保存: {label}, {n_pkt} 光流包, 均质 {mean_q:.0f}, 均高 {mean_h:.2f}m",
            "ok" if mean_q >= 65 else "warn",
        )
        return self.get_flow_state()

    def delete_flow_segment(self, seg_id: str) -> dict[str, Any]:
        with self._lock:
            self.flow_segments = [s for s in self.flow_segments if s["id"] != seg_id]
            self.flow_result = None
        return self.get_flow_state()

    def clear_flow_segments(self) -> dict[str, Any]:
        with self._lock:
            self.flow_segments.clear()
            self.flow_result = None
            self.flow_recording = False
            self._flow_rec_samples.clear()
        self._log("已清空光流标定片段")
        return self.get_flow_state()

    def solve_flow_calib(
        self,
        lock_alignment: int | None = None,
        optimize_delay: bool = True,
        fix_rotation_zero: bool = False,
        min_quality: int = 65,
    ) -> dict[str, Any]:
        with self._lock:
            segs = list(self.flow_segments)
            base_cfg = dict(self.flow_cfg)
        result = solve_flow_calibration(
            segs,
            base_cfg=base_cfg,
            lock_alignment=lock_alignment,
            optimize_delay=optimize_delay,
            fix_rotation_zero=fix_rotation_zero,
            min_quality=min_quality,
        )
        with self._lock:
            self.flow_result = result
        self._log(
            f"光流标定求解完成: align={result['alignment']}, rot={result['rotation_deg']:+.2f}°, "
            f"scale={result['flow_scale']:.4f}, delay={result['flow_delay_ms']:.1f}ms",
            "ok",
        )
        return self.get_flow_state()

    def deploy_flow_calib(self, sync_local_profile: bool = True, restart_policy: bool = False) -> dict[str, Any]:
        with self._lock:
            result = dict(self.flow_result) if self.flow_result else None
            segs = list(self.flow_segments)
        if result is None:
            raise RuntimeError("请先采集光流片段并点击「计算光流标定」")

        remote_path = "/oem/drone/mtf_calib"
        calib_text = result["calib_text"] + "\n"
        ts = datetime.now().strftime("%Y%m%d-%H%M%S")
        out_dir = WORK_CALIB_DIR / f"flow-{ts}"
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "mtf_calib").write_text(calib_text, encoding="utf-8")
        (out_dir / "flow_calibration_result.json").write_text(
            json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        for i, seg in enumerate(segs):
            (out_dir / f"segment_{i:02d}_{seg['kind']}_{seg['id']}.json").write_text(
                json.dumps(seg["raw_samples"], ensure_ascii=False), encoding="utf-8"
            )

        b64 = base64.b64encode(calib_text.encode("ascii")).decode("ascii")
        cmd = (
            f"if [ -f {remote_path} ]; then cp {remote_path} {remote_path}.bak.{ts}; fi && "
            f"echo {shlex.quote(b64)} | base64 -d > {remote_path}.tmp && "
            f"mv {remote_path}.tmp {remote_path} && "
            f"cat {remote_path}"
        )
        code, out, err = self._exec_ctrl(cmd)
        if code != 0:
            raise RuntimeError(f"写入板端光流标定失败: {err.strip() or code}")

        synced_profile = False
        if sync_local_profile and SIM_PROFILE_PATH.is_file():
            prof = json.loads(SIM_PROFILE_PATH.read_text(encoding="utf-8"))
            mt_mtf = prof.setdefault("mounting", {}).setdefault("mtf02p", {})
            mt_mtf["alignment"] = int(result["alignment"])
            mt_mtf["yaw_deg"] = float(result["rotation_deg"])
            sn_mtf = prof.setdefault("sensors", {}).setdefault("mtf02p", {})
            sn_mtf["flow_counts_per_deg"] = float(result["flow_scale"])
            sn_mtf["flow_delay_ms"] = float(result["flow_delay_ms"])
            SIM_PROFILE_PATH.write_text(json.dumps(prof, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            synced_profile = True

        with self._lock:
            self.flow_cfg = {
                "alignment": int(result["alignment"]),
                "rotation_deg": float(result["rotation_deg"]),
                "flow_scale": float(result["flow_scale"]),
                "flow_delay_ms": float(result["flow_delay_ms"]),
            }

        self._log(f"光流标定已写入板端 {remote_path}，存档至 {out_dir.relative_to(ROOT)}", "ok")
        if synced_profile:
            self._log("已同步更新本地 cfg/drone-sim-profile.json", "ok")
        if restart_policy:
            self.policy_service_action("restart")
        self.refresh_board_info()
        return {
            "ok": True,
            "remote_path": remote_path,
            "local_archive": str(out_dir.relative_to(ROOT)),
            "synced_local_profile": synced_profile,
            "deployed_content": out.strip(),
        }

    def get_flow_state(self) -> dict[str, Any]:
        with self._lock:
            segs_view = [
                {
                    "id": s["id"],
                    "kind": s["kind"],
                    "label": s["label"],
                    "distance_cm": s["distance_cm"],
                    "direction": s["direction"],
                    "duration_s": s["duration_s"],
                    "packet_count": s["packet_count"],
                    "gyro_count": s["gyro_count"],
                    "mean_quality": s["mean_quality"],
                    "mean_height_m": s["mean_height_m"],
                    "captured_at": s["captured_at"],
                }
                for s in self.flow_segments
            ]
            rec_dur = round(time.monotonic() - self.flow_rec_started_t, 1) if self.flow_recording else 0.0
            return {
                "stream_running": bool(self._flow_running),
                "stream_error": self.flow_stream_error,
                "cfg": dict(self.flow_cfg),
                "live": dict(self.flow_live),
                "wave": list(self._flow_wave),
                "recording": self.flow_recording,
                "rec_kind": self.flow_rec_kind,
                "rec_samples": len(self._flow_rec_samples),
                "rec_duration_s": rec_dur,
                "segments": segs_view,
                "result": self.flow_result,
                "board_mtf_calib": self.board_config.get("mtf_calib"),
            }

    # ── Status & Stream Accessors ────────────────────────────────────────────

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            state = self._preview_state
            stream_info: dict[str, Any] = {
                "running": False,
                "frames": 0,
                "age_s": None,
                "width": None,
                "height": None,
                "error": self.last_error,
                "mode": self.stream_mode,
                "every": self.every,
                "display_rotation_deg": self.display_rotation_deg,
                "meta": None,
                "debug": {},
                "detection_quality": None,
            }
            if state is not None:
                with state.condition:
                    meta = dict(state.meta) if state.meta else None
                    stream_info["running"] = bool(state.running)
                    stream_info["frames"] = int(state.sequence)
                    stream_info["age_s"] = (
                        round(time.monotonic() - state.last_frame, 2) if state.last_frame > 0 else None
                    )
                    if state.error:
                        stream_info["error"] = state.error
                    if meta:
                        stream_info["width"] = meta.get("width")
                        stream_info["height"] = meta.get("height")
                        stream_info["debug"] = meta.get("debug", {})
                        stream_info["meta"] = {
                            k: v for k, v in meta.items() if k != "debug"
                        }
                        stream_info["detection_quality"] = _compute_detection_quality(
                            meta, self._det_history
                        )
            return {
                "connected": self.connected,
                "host": self.host,
                "user": self.user,
                "stream": stream_info,
                "board_status": self.board_status,
                "v4l2_ctrls": self.v4l2_ctrls,
                "board_config": self.board_config,
                "calib": {
                    "sample_count": len(self.calib_samples),
                    "has_result": self.calib_result is not None,
                    "overlay": self.calib_overlay,
                    "live_detected": self.calib_live_detected,
                },
                "flow_calib": {
                    "stream_running": bool(self._flow_running),
                    "recording": self.flow_recording,
                    "segment_count": len(self.flow_segments),
                    "has_result": self.flow_result is not None,
                    "cfg": dict(self.flow_cfg),
                    "live": dict(self.flow_live),
                },
                "logs": list(self.logs[-30:]),
            }

    def get_latest_jpeg(self) -> tuple[int, bytes | None]:
        with self._lock:
            state = self._preview_state
        if state is None:
            return 0, None
        with state.condition:
            return state.sequence, state.jpeg

    def get_preview_state(self) -> PreviewState | None:
        with self._lock:
            return self._preview_state
