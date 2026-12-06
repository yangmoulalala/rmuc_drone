"""Real-drone SSH, live camera preview, V4L2 tuning, calibration, and config backend.

Mounted into tools/webui.py under /api/real/* so the user can
connect to the RV1103 board, view the live SC3336 camera stream, adjust sensor
and onboard mission parameters, and run interactive chessboard camera calibration
directly from the Web UI.
"""
from __future__ import annotations

import base64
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
WORK_CALIB_DIR = ROOT / "work" / "calibration"

DEFAULT_V4L2_SUBDEV = "/dev/v4l-subdev2"
DEFAULT_RAW10_CTRLS = {"exposure": 70, "vertical_blanking": 56, "analogue_gain": 284}
DEFAULT_NV12_CTRLS = {"exposure": 408, "vertical_blanking": 336, "analogue_gain": 543}

DEFAULT_RUNTIME_PARAMS: dict[str, Any] = {
    "hold_altitude": 0.0,       # 0 = auto; >0 = hover altitude after losing target (m)
    "takeoff_altitude": 0.92,   # m
    "approach_speed": 2.65,     # m/s
    "search_yaw_rate": 120.0,   # deg/s (0 = hover without yaw sweep)
    "retreat_dist": 0.82,       # m
    "retreat_speed": 1.65,      # m/s
    "low_battery": 3.25,        # V
    "impact_g": 2.00,           # g
    "max_turtle": 3,            # 0..6
    "use_s55_approach": False,  # bool
    "target_color": "red",      # "red" or "blue"
}

_RUNTIME_FLOAT_BOUNDS: dict[str, tuple[float, float]] = {
    "hold_altitude": (0.0, 3.0),
    "takeoff_altitude": (0.35, 3.0),
    "approach_speed": (0.8, 3.5),
    "search_yaw_rate": (0.0, 160.0),
    "retreat_dist": (0.5, 3.5),
    "retreat_speed": (0.3, 2.2),
    "low_battery": (2.8, 4.2),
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


def parse_mission_mode_file(exists: bool, text: str) -> dict[str, Any]:
    """Parse `/oem/drone/mission_mode` file contents."""
    speed: float | None = None
    low_bat: float | None = None
    tokens = text.strip().split()
    if len(tokens) >= 1:
        try:
            speed = float(tokens[0])
        except ValueError:
            pass
    if len(tokens) >= 2:
        try:
            low_bat = float(tokens[1])
        except ValueError:
            pass
    return {"enabled": exists, "speed": speed, "low_battery": low_bat}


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
            else:
                v = max(lo, min(hi, v))
            out[k] = round(v, 3)
    if "max_turtle" in raw and raw["max_turtle"] is not None and str(raw["max_turtle"]).strip() != "":
        out["max_turtle"] = max(0, min(6, int(round(float(raw["max_turtle"])))))
    if "use_s55_approach" in raw and raw["use_s55_approach"] is not None:
        v = raw["use_s55_approach"]
        if isinstance(v, str):
            out["use_s55_approach"] = v.strip().lower() in ("1", "true", "yes", "on")
        else:
            out["use_s55_approach"] = bool(v)
    if "target_color" in raw and raw["target_color"] is not None:
        tc = str(raw["target_color"]).strip().lower()
        out["target_color"] = "blue" if tc in ("blue", "1") else "red"
    return out


def parse_runtime_params_file(text: str, mission_info: dict[str, Any] | None = None) -> dict[str, Any]:
    """Parse `/oem/drone/runtime_params` key=value lines with defaults."""
    raw: dict[str, Any] = {}
    if mission_info:
        if mission_info.get("speed") is not None:
            raw["approach_speed"] = mission_info["speed"]
        if mission_info.get("low_battery") is not None:
            raw["low_battery"] = mission_info["low_battery"]
    for line in text.splitlines():
        s = line.strip()
        if not s or s.startswith("#") or "=" not in s:
            continue
        k, v = s.split("=", 1)
        raw[k.strip()] = v.strip()
    try:
        return normalize_runtime_params(raw)
    except Exception:
        return dict(DEFAULT_RUNTIME_PARAMS)


def format_runtime_params_file(params: dict[str, Any]) -> str:
    """Format validated runtime parameters as POSIX sh-friendly key=value lines."""
    norm = normalize_runtime_params(params)
    lines = [
        f"hold_altitude={norm['hold_altitude']:.2f}",
        f"takeoff_altitude={norm['takeoff_altitude']:.2f}",
        f"approach_speed={norm['approach_speed']:.2f}",
        f"search_yaw_rate={norm['search_yaw_rate']:.1f}",
        f"retreat_dist={norm['retreat_dist']:.2f}",
        f"retreat_speed={norm['retreat_speed']:.2f}",
        f"low_battery={norm['low_battery']:.2f}",
        f"impact_g={norm['impact_g']:.2f}",
        f"max_turtle={int(norm['max_turtle'])}",
        f"use_s55_approach={1 if norm['use_s55_approach'] else 0}",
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
                    return True, corners.astype(np.float32)
            except cv2.error:
                pass
        ok, corners = cv2.findChessboardCorners(img, pattern, flags=std_flags)
        if ok and corners is not None:
            refined = cv2.cornerSubPix(gray, corners, (5, 5) if fast_only else (7, 7), (-1, -1), criteria)
            return True, refined.astype(np.float32)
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


class RealDroneManager:
    """Manages SSH connection, live MJPEG preview, V4L2 tuning, config, and calibration."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._ssh: paramiko.SSHClient | None = None
        self._stream_stdout: Any = None
        self._reader_thread: threading.Thread | None = None
        self._preview_state: PreviewState | None = None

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
            _, stdout, stderr = client.exec_command(cmd, timeout=timeout)
        out = stdout.read(65536).decode("utf-8", errors="replace")
        err = stderr.read(16384).decode("utf-8", errors="replace")
        code = stdout.channel.recv_exit_status()
        return code, out, err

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

        try:
            self._start_stream(mode=mode, every=every, rotation=rotation)
            self._log(f"真机已连接，原生分辨率视频流已启动 ({mode}, every={every})", "ok")
        except Exception as exc:
            # Keep SSH connected so the user can inspect status, start policy, or switch mode
            self.last_error = str(exc)
            self._log(f"SSH 已连接，但视频流启动失败: {exc}", "warn")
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
            # Always stream native camera resolution (`full`) without downsampling.
            command = (
                f"echo $$ > {remote_pid}; "
                f"exec /oem/drone/viewer_stream /tmp/drone-viewer.shm {every} full"
            )
        else:
            policy_was_running = remote_running(ssh)
            if policy_was_running:
                _, current, _ = ssh.exec_command(
                    'printf "runtime_owners="; pidof drone_shadow || printf "\\n"; '
                    "cat /tmp/drone-policy.status 2>/dev/null; "
                    "tail -n 8 /tmp/drone-policy.log 2>/dev/null",
                    timeout=5,
                )
                if not shadow_pause_allowed(current.read(16384).decode(errors="replace")):
                    raise RuntimeError(
                        "Shadow 独占模式要求飞机处于未解锁(disarmed)且接管关闭状态；飞行观察请使用 Viewer 共享模式"
                    )
                if ssh.exec_command("/oem/drone/stop_policy.sh")[1].channel.recv_exit_status():
                    raise RuntimeError("停止常驻策略服务失败")
            command = f"/oem/drone/run_preview.sh {every} {remote_pid}"

        state = PreviewState(rotation)
        _, stdout, _ = ssh.exec_command(command)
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
            if policy_was_running:
                try:
                    ssh.exec_command("/oem/drone/start_policy.sh")[1].channel.recv_exit_status()
                except Exception:
                    pass
            raise RuntimeError(msg)

        with self._lock:
            self._preview_state = state
            self._stream_stdout = stdout
            self._reader_thread = reader
            self.remote_pid = remote_pid
            self.policy_was_running = policy_was_running
            self.stream_mode = mode
            self.every = every
            self.display_rotation_deg = rotation
            self.last_error = ""

    def _stop_stream(self) -> None:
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
            state.close()
        if ssh is not None:
            try:
                transport = ssh.get_transport()
                if transport is not None and transport.is_active():
                    if remote_pid:
                        cmd = f"if [ -f {remote_pid} ]; then kill -TERM $(cat {remote_pid}) 2>/dev/null || true; fi; "
                        if mode == "viewer":
                            cmd += f"rm -f {remote_pid}"
                        else:
                            cmd += f"i=0; while [ -f {remote_pid} ] && [ $i -lt 40 ]; do i=$((i + 1)); sleep 0.1; done"
                        ssh.exec_command(cmd, timeout=6)[1].channel.recv_exit_status()
                    if stdout is not None:
                        try:
                            stdout.channel.close()
                        except Exception:
                            pass
                    if policy_was_running:
                        ssh.exec_command("/oem/drone/start_policy.sh", timeout=10)[1].channel.recv_exit_status()
            except Exception as exc:
                self._log(f"清理远端视频流异常: {exc}", "warn")

    def disconnect(self) -> dict[str, Any]:
        self._stop_stream()
        with self._lock:
            ssh = self._ssh
            self._ssh = None
            was_connected = self.connected
            self.connected = False
        if ssh is not None:
            try:
                ssh.close()
            except Exception:
                pass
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
            "echo '---MISSION_EXISTS---'; [ -e /oem/drone/mission_mode ] && echo 1 || echo 0; "
            "echo '---MISSION_CONTENT---'; cat /oem/drone/mission_mode 2>/dev/null || true; "
            "echo '---RUNTIME_PARAMS---'; cat /oem/drone/runtime_params 2>/dev/null || true; "
            "echo '---MODEL_800---'; cat /oem/drone/camera_model_raw10_800x424 2>/dev/null || true; "
            "echo '---MODEL_NV12---'; cat /oem/drone/camera_model_nv12_800x424 2>/dev/null || true"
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
        mission_exists = sections.get("MISSION_EXISTS", "0").strip() == "1"
        mission_info = parse_mission_mode_file(mission_exists, sections.get("MISSION_CONTENT", ""))
        runtime_params = parse_runtime_params_file(sections.get("RUNTIME_PARAMS", ""), mission_info)
        model_raw10 = sections.get("MODEL_800", "").strip()
        model_nv12 = sections.get("MODEL_NV12", "").strip()

        board_config = {
            "camera_mode": cam_mode,
            "mission_mode": mission_info,
            "runtime_params": runtime_params,
            "camera_model_raw10_800x424": model_raw10,
            "camera_model_nv12_800x424": model_nv12,
        }

        with self._lock:
            self.board_status = board_status
            self.v4l2_ctrls = v4l2_ctrls
            self.board_config = board_config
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
        """Update /oem/drone/camera_mode, /oem/drone/mission_mode, and /oem/drone/runtime_params."""
        cmds: list[str] = []
        if "camera_mode" in cfg:
            mode = str(cfg["camera_mode"]).strip()
            if mode not in ("raw10", "nv12"):
                raise ValueError("camera_mode 必须为 raw10 或 nv12")
            cmds.append(f"printf '%s\\n' {shlex.quote(mode)} > /oem/drone/camera_mode")

        rp_norm: dict[str, Any] | None = None
        if isinstance(cfg.get("runtime_params"), dict):
            rp_norm = normalize_runtime_params(cfg["runtime_params"])
            rp_text = format_runtime_params_file(rp_norm)
            cmds.append(
                f"printf '%s' {shlex.quote(rp_text)} > /oem/drone/runtime_params.tmp && "
                "mv /oem/drone/runtime_params.tmp /oem/drone/runtime_params"
            )

        if "mission_enabled" in cfg:
            if bool(cfg["mission_enabled"]):
                speed = rp_norm["approach_speed"] if rp_norm is not None else cfg.get("mission_speed")
                low_bat = rp_norm["low_battery"] if rp_norm is not None else cfg.get("mission_low_battery")
                parts = []
                if speed is not None and str(speed).strip() != "":
                    parts.append(f"{float(speed):.3f}")
                    if low_bat is not None and str(low_bat).strip() != "":
                        parts.append(f"{float(low_bat):.2f}")
                content = " ".join(parts)
                if content:
                    cmds.append(f"printf '%s\\n' {shlex.quote(content)} > /oem/drone/mission_mode")
                else:
                    cmds.append(": > /oem/drone/mission_mode")
            else:
                cmds.append("rm -f /oem/drone/mission_mode")

        if not cmds:
            raise ValueError("没有需要更新的板端配置项")

        code, _, err = self._exec_ctrl(" && ".join(cmds))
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
            code, out, err = self._exec_ctrl("/oem/drone/stop_policy.sh", timeout=15)
        elif action == "start":
            code, out, err = self._exec_ctrl("/oem/drone/start_policy.sh", timeout=15)
        else:
            code, out, err = self._exec_ctrl(
                "/oem/drone/stop_policy.sh && /oem/drone/start_policy.sh", timeout=20
            )
        if code != 0:
            raise RuntimeError(f"服务操作 {action} 失败: {err.strip() or out.strip() or code}")
        self._log(f"机载策略服务 {action} 成功: {out.strip()}", "ok")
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
