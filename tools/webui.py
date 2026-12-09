"""Unified Drone Web UI Server (Real-Drone Cockpit + On-Demand 3D Simulation).

Usage (from WSL /home/yang/drone):
  # Launch unified Web UI (starts immediately; 3D simulation starts on demand in UI):
  .venv/bin/python -m tools.webui --port 8770

  # Run headless 3D simulation verification without launching web server:
  .venv/bin/python -m tools.webui --headless --preset cross_arena_pad2_to_base_plus_x --duration 26
"""
from __future__ import annotations

import argparse
import json
import socket
import subprocess
import sys
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.drone_profile import DEFAULT_PROFILE_PATH  # noqa: E402
from sim.rmuc2027_map import DEFAULT_OUT_DIR  # noqa: E402
from sim.rmuc2027_sim import RMUC2027SimConfig  # noqa: E402
from tools.real_backend import (  # noqa: E402
    DEFAULT_RUNTIME_PARAMS,
    RealDroneManager,
    normalize_runtime_params,
)
from tools.sim_backend import (  # noqa: E402
    SimManager,
    _apply_runtime_params_to_cfg,
    default_waypoints_for_preset,
    run_headless_sim,
)

UI_HTML_PATH = ROOT / "tools" / "webui.html"
THREE_JS_PATH = ROOT / "tools" / "vendor" / "three.min.js"
RUNTIME_PARAMS_PATH = ROOT / "cfg" / "runtime-params.json"


class UnifiedParamsStore:
    """Single source of truth for program parameters shared by Real Drone & 3D Sim."""

    def __init__(self, path: Path = RUNTIME_PARAMS_PATH) -> None:
        self.path = path
        self._data = self._load()

    def _default(self) -> dict[str, Any]:
        return {
            "camera_mode": "raw10",
            "mission_enabled": True,
            "runtime_params": dict(DEFAULT_RUNTIME_PARAMS),
        }

    def _normalize(self, raw: dict[str, Any]) -> dict[str, Any]:
        base = self._default()
        cam = str(raw.get("camera_mode", base["camera_mode"])).strip()
        if cam not in ("raw10", "nv12"):
            cam = "raw10"
        mission_en = bool(raw.get("mission_enabled", base["mission_enabled"]))
        rp_in = raw.get("runtime_params") if isinstance(raw.get("runtime_params"), dict) else raw
        rp = normalize_runtime_params(rp_in)
        return {
            "camera_mode": cam,
            "mission_enabled": mission_en,
            "runtime_params": rp,
        }

    def _load(self) -> dict[str, Any]:
        if self.path.is_file():
            try:
                raw = json.loads(self.path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    return self._normalize(raw)
            except Exception:
                pass
        return self._default()

    def get(self) -> dict[str, Any]:
        return {
            "camera_mode": self._data["camera_mode"],
            "mission_enabled": self._data["mission_enabled"],
            "runtime_params": dict(self._data["runtime_params"]),
        }

    def save(self, raw: dict[str, Any]) -> dict[str, Any]:
        norm = self._normalize(raw)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(norm, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        tmp.replace(self.path)
        self._data = norm
        return self.get()


def _detect_wsl_ip() -> str | None:
    try:
        out = subprocess.check_output(["hostname", "-I"], text=True, timeout=2).strip()
        for tok in out.split():
            if "." in tok and not tok.startswith("127."):
                return tok
    except Exception:
        pass
    try:
        return socket.gethostbyname(socket.gethostname())
    except Exception:
        return None


class _DaemonHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_handler(
    sim_mgr: SimManager,
    web_glb_path: Path,
    real_mgr: RealDroneManager,
    params_store: UnifiedParamsStore,
):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: Any) -> None:
            return  # keep terminal clean

        def _send_bytes(self, body: bytes, ctype: str, status: int = 200, cache: str | None = None) -> None:
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            if cache:
                self.send_header("Cache-Control", cache)
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, obj: Any, status: int = 200) -> None:
            self._send_bytes(json.dumps(obj, ensure_ascii=False).encode("utf-8"), "application/json", status=status)

        def _read_json(self) -> dict[str, Any]:
            n = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(n) if n > 0 else b"{}"
            return json.loads(raw.decode("utf-8"))

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0]
            if path == "/" or path == "/index.html":
                self._send_bytes(UI_HTML_PATH.read_bytes(), "text/html; charset=utf-8")
            elif path == "/vendor/three.min.js":
                self._send_bytes(
                    THREE_JS_PATH.read_bytes(),
                    "application/javascript; charset=utf-8",
                    cache="public, max-age=86400",
                )
            elif path == "/assets/rmuc2027_arena_web.glb":
                if web_glb_path.is_file():
                    self._send_bytes(web_glb_path.read_bytes(), "model/gltf-binary", cache="public, max-age=86400")
                else:
                    self._send_bytes(b"GLB not found", "text/plain", status=404)

            # ── Unified Program Parameters ───────────────────────────────────
            elif path == "/api/params":
                p = params_store.get()
                bc = real_mgr.board_config or {}
                self._send_json({
                    **p,
                    "sim_running": sim_mgr.is_running(),
                    "real_connected": bool(real_mgr.connected),
                    "camera_model": bc.get("camera_model_raw10_800x424") or bc.get("camera_model_nv12_800x424") or "",
                })

            # ── Simulation Endpoints (On-Demand) ─────────────────────────────
            elif path == "/api/sim/status":
                self._send_json(sim_mgr.get_status())
            elif path == "/api/meta":
                st = sim_mgr.get_status()
                meta = dict(st["meta"]) if st["meta"] else {"presets": {}, "takeoff_pads": {}}
                meta["sim_status"] = st["status"]
                self._send_json(meta)
            elif path == "/api/state":
                self._send_json(sim_mgr.get_state())
            elif path == "/api/trajectory":
                self._send_json({"points": sim_mgr.get_trajectory()})
            elif path == "/fpv.jpg":
                if not sim_mgr.is_running():
                    self._send_bytes(b"", "image/jpeg", status=503)
                    return
                _, jpg = sim_mgr.get_latest_jpg()
                self._send_bytes(jpg, "image/jpeg")
            elif path == "/mjpeg":
                if not sim_mgr.is_running():
                    self._send_bytes(b"Simulation not running", "text/plain", status=503)
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last_seq = -1
                try:
                    while sim_mgr.is_running():
                        seq, jpg = sim_mgr.get_latest_jpg()
                        if seq != last_seq and jpg:
                            last_seq = seq
                            self.wfile.write(
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode("ascii")
                                + b"\r\n\r\n"
                                + jpg
                                + b"\r\n"
                            )
                            self.wfile.flush()
                        else:
                            time.sleep(0.025)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

            # ── Real Drone Endpoints ─────────────────────────────────────────
            elif path == "/api/real/status":
                self._send_json(real_mgr.get_status())
            elif path == "/api/real/calib/state":
                self._send_json(real_mgr.get_calib_state())
            elif path == "/api/real/flow/state":
                self._send_json(real_mgr.get_flow_state())
            elif path == "/api/real/snapshot.jpg":
                _, jpg = real_mgr.get_latest_jpeg()
                if not jpg:
                    self._send_bytes(b"No camera frame", "text/plain", status=503)
                    return
                self._send_bytes(jpg, "image/jpeg", cache="no-store")
            elif path == "/api/real/mjpeg":
                state = real_mgr.get_preview_state()
                if state is None or not state.running:
                    self._send_bytes(b"Real camera stream not connected", "text/plain", status=503)
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Pragma", "no-cache")
                self.end_headers()
                last_seq = 0
                try:
                    while state.running:
                        with state.condition:
                            state.condition.wait_for(
                                lambda: not state.running or state.sequence != last_seq,
                                timeout=3.0,
                            )
                            if not state.running:
                                break
                            if not state.jpeg or state.sequence == last_seq:
                                continue
                            last_seq = state.sequence
                            jpg = state.jpeg
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpg)).encode("ascii")
                            + b"\r\n\r\n"
                            + jpg
                            + b"\r\n"
                        )
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            else:
                self._send_bytes(b"Not found", "text/plain", status=404)

        def do_POST(self) -> None:
            path = self.path.split("?", 1)[0]
            try:
                body = self._read_json()
            except Exception:
                self._send_json({"ok": False, "error": "invalid json"}, status=400)
                return

            # ── Unified Program Parameters ───────────────────────────────────
            if path == "/api/params":
                try:
                    saved = params_store.save(body)
                    sim_applied = sim_mgr.send_cmd({"action": "set_params", "runtime_params": saved["runtime_params"]})
                    board_synced = False
                    board_info = None
                    if body.get("sync_board"):
                        board_info = real_mgr.update_board_config({
                            "camera_mode": saved["camera_mode"],
                            "mission_enabled": saved["mission_enabled"],
                            "runtime_params": saved["runtime_params"],
                            "restart_policy": bool(body.get("restart_policy", False)),
                        })
                        board_synced = True
                    bc = (board_info or {}).get("board_config") or real_mgr.board_config or {}
                    self._send_json({
                        "ok": True,
                        **saved,
                        "sim_applied": sim_applied,
                        "sim_running": sim_mgr.is_running(),
                        "real_connected": bool(real_mgr.connected),
                        "board_synced": board_synced,
                        "camera_model": bc.get("camera_model_raw10_800x424") or bc.get("camera_model_nv12_800x424") or "",
                    })
                except Exception as exc:
                    self._send_json({"ok": False, "error": str(exc)}, status=400)
                return

            if path == "/api/params/pull_board":
                try:
                    info = real_mgr.refresh_board_info()
                    bc = info.get("board_config") or {}
                    saved = params_store.save({
                        "camera_mode": bc.get("camera_mode", "raw10"),
                        "mission_enabled": bool(bc.get("mission_enabled", False)),
                        "runtime_params": bc.get("runtime_params") or {},
                    })
                    sim_applied = sim_mgr.send_cmd({"action": "set_params", "runtime_params": saved["runtime_params"]})
                    self._send_json({
                        "ok": True,
                        **saved,
                        "sim_applied": sim_applied,
                        "sim_running": sim_mgr.is_running(),
                        "real_connected": bool(real_mgr.connected),
                        "camera_model": bc.get("camera_model_raw10_800x424") or bc.get("camera_model_nv12_800x424") or "",
                    })
                except Exception as exc:
                    self._send_json({"ok": False, "error": str(exc)}, status=400)
                return

            # ── Simulation Control ───────────────────────────────────────────
            if path == "/api/sim/start":
                st = sim_mgr.start(body)
                self._send_json({"ok": True, **st})
                return
            if path == "/api/sim/stop":
                st = sim_mgr.stop()
                self._send_json({"ok": True, **st})
                return
            if path == "/api/control":
                ok = sim_mgr.send_cmd(body)
                self._send_json({"ok": ok})
                return

            # ── Real Drone Control ───────────────────────────────────────────
            if not path.startswith("/api/real/"):
                self._send_bytes(b"Not found", "text/plain", status=404)
                return

            try:
                if path == "/api/real/connect":
                    st = real_mgr.connect(
                        host=str(body.get("host", "172.32.0.93")).strip(),
                        user=str(body.get("user", "root")).strip(),
                        password=str(body.get("password", "luckfox")),
                        mode=str(body.get("mode", "viewer")),
                        every=int(body.get("every", 6)),
                        rotation=int(body.get("rotation", 0)),
                    )
                    self._send_json({"ok": True, "status": st})
                elif path == "/api/real/disconnect":
                    st = real_mgr.disconnect()
                    self._send_json({"ok": True, "status": st})
                elif path == "/api/real/rotate":
                    deg = real_mgr.toggle_rotation()
                    self._send_json({"ok": True, "display_rotation_deg": deg})
                elif path == "/api/real/refresh":
                    info = real_mgr.refresh_board_info()
                    self._send_json({"ok": True, **info})
                elif path == "/api/real/v4l2":
                    ctrls = real_mgr.set_v4l2_ctrls(body)
                    self._send_json({"ok": True, "v4l2_ctrls": ctrls})
                elif path == "/api/real/service":
                    info = real_mgr.policy_service_action(str(body.get("action", "")))
                    self._send_json({"ok": True, **info})
                elif path == "/api/real/calib/config":
                    cs = real_mgr.set_calib_config(
                        cols=body.get("cols"),
                        rows=body.get("rows"),
                        square_mm=body.get("square_mm"),
                        fix_k3=body.get("fix_k3"),
                        overlay=body.get("overlay"),
                    )
                    self._send_json({"ok": True, "calib": cs})
                elif path == "/api/real/calib/capture":
                    cs = real_mgr.capture_calib_sample(
                        cols=body.get("cols"),
                        rows=body.get("rows"),
                        square_mm=body.get("square_mm"),
                        fix_k3=body.get("fix_k3"),
                    )
                    self._send_json({"ok": True, "calib": cs})
                elif path == "/api/real/calib/delete":
                    cs = real_mgr.delete_calib_sample(str(body.get("id", "")))
                    self._send_json({"ok": True, "calib": cs})
                elif path == "/api/real/calib/clear":
                    cs = real_mgr.clear_calib_samples()
                    self._send_json({"ok": True, "calib": cs})
                elif path == "/api/real/calib/solve":
                    cs = real_mgr.solve_calibration(
                        cols=body.get("cols"),
                        rows=body.get("rows"),
                        square_mm=body.get("square_mm"),
                        fix_k3=body.get("fix_k3"),
                    )
                    self._send_json({"ok": True, "calib": cs})
                elif path == "/api/real/calib/deploy":
                    res = real_mgr.deploy_calibration(
                        sync_local_hw=bool(body.get("sync_local_hw", False)),
                        restart_policy=bool(body.get("restart_policy", False)),
                    )
                    self._send_json(res)
                elif path == "/api/real/flow/start_stream":
                    fs = real_mgr.start_flow_stream()
                    self._send_json({"ok": True, "flow": fs})
                elif path == "/api/real/flow/reset_odom":
                    fs = real_mgr.reset_flow_odometry()
                    self._send_json({"ok": True, "flow": fs})
                elif path == "/api/real/flow/rec/start":
                    fs = real_mgr.start_flow_recording(
                        kind=str(body.get("kind", "rotation")),
                        distance_cm=float(body.get("distance_cm", 100.0)),
                        direction=str(body.get("direction", "any")),
                    )
                    self._send_json({"ok": True, "flow": fs})
                elif path == "/api/real/flow/rec/stop":
                    fs = real_mgr.stop_flow_recording()
                    self._send_json({"ok": True, "flow": fs})
                elif path == "/api/real/flow/delete":
                    fs = real_mgr.delete_flow_segment(str(body.get("id", "")))
                    self._send_json({"ok": True, "flow": fs})
                elif path == "/api/real/flow/clear":
                    fs = real_mgr.clear_flow_segments()
                    self._send_json({"ok": True, "flow": fs})
                elif path == "/api/real/flow/solve":
                    lock_al = body.get("lock_alignment")
                    if lock_al is not None and str(lock_al).strip() != "":
                        lock_al = int(lock_al)
                    else:
                        lock_al = None
                    fs = real_mgr.solve_flow_calib(
                        lock_alignment=lock_al,
                        optimize_delay=bool(body.get("optimize_delay", True)),
                        fix_rotation_zero=bool(body.get("fix_rotation_zero", False)),
                        min_quality=int(body.get("min_quality", 65)),
                    )
                    self._send_json({"ok": True, "flow": fs})
                elif path == "/api/real/flow/deploy":
                    res = real_mgr.deploy_flow_calib(
                        sync_local_profile=bool(body.get("sync_local_profile", True)),
                        restart_policy=bool(body.get("restart_policy", False)),
                    )
                    self._send_json(res)
                else:
                    self._send_bytes(b"Not found", "text/plain", status=404)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)

    return Handler


def main() -> None:
    ap = argparse.ArgumentParser(description="Drone Unified Web UI (Real-Drone Cockpit + On-Demand 3D Simulation)")
    ap.add_argument("--port", type=int, default=8770, help="HTTP port for Web UI")
    ap.add_argument("--profile", type=Path, default=DEFAULT_PROFILE_PATH, help="Drone hardware & randomization config JSON")
    ap.add_argument("--no-randomize", action="store_true", help="Disable hardware & mounting domain randomization")
    ap.add_argument("--seed", type=int, default=None, help="Optional fixed random seed (default: fresh random seed every run)")
    ap.add_argument("--preset", type=str, default="cross_arena_pad2_to_base_plus_x", help="Default simulation scenario preset")
    ap.add_argument("--mode", type=str, choices=["mission", "s55_hold"], default=None, help="Optional CLI override for onboard C control mode (default follows WebUI cfg/runtime-params.json)")
    ap.add_argument("--pilot-transit", action="store_true", help="Enable legacy simulated pilot transit waypoints")
    ap.add_argument("--no-pilot-transit", action="store_true", help="Pure autonomous on pad (default)")
    ap.add_argument("--cad-only-armor", action="store_true", help="Disable vertical 135x125mm target board overlay")
    ap.add_argument("--takeoff-altitude", type=float, default=None, help="Takeoff height above launch surface in meters (0.25..3.0)")
    ap.add_argument("--headless", action="store_true", help="Run headless 3D simulation without launching Web UI")
    ap.add_argument("--duration", type=float, default=26.0, help="Headless simulation duration (s)")
    ap.add_argument("--out", type=Path, default=None, help="Optional JSON report path in headless mode")
    args = ap.parse_args()

    params_store = UnifiedParamsStore()
    saved_params = params_store.get()
    resolved_mode = args.mode or ("mission" if saved_params.get("mission_enabled", True) else "s55_hold")

    use_pilot = bool(args.pilot_transit and not args.no_pilot_transit)
    wps = default_waypoints_for_preset(args.preset, use_pilot)
    cfg = RMUC2027SimConfig(
        preset=args.preset,
        control_mode=resolved_mode,
        add_vertical_boards=not args.cad_only_armor,
        seed=args.seed,
        seed_locked=(args.seed is not None),
        profile_path=args.profile,
        randomize=False if args.no_randomize else None,
        pilot_waypoints=wps,
        pilot_handover_on_vision=True,
    )

    if args.headless:
        _apply_runtime_params_to_cfg(cfg, saved_params)
        if args.takeoff_altitude is not None:
            cfg.takeoff_altitude_m = max(0.25, min(3.0, float(args.takeoff_altitude)))
        run_headless_sim(cfg, duration_s=args.duration, out_path=args.out)
        return

    web_glb = DEFAULT_OUT_DIR / "rmuc2027_arena_web.glb"
    _apply_runtime_params_to_cfg(cfg, saved_params)
    if args.takeoff_altitude is not None:
        cfg.takeoff_altitude_m = max(0.25, min(3.0, float(args.takeoff_altitude)))
    sim_mgr = SimManager(cfg, use_pilot_transit=use_pilot)
    real_mgr = RealDroneManager()
    server = _DaemonHTTPServer(("0.0.0.0", args.port), make_handler(sim_mgr, web_glb, real_mgr, params_store))

    wsl_ip = _detect_wsl_ip()
    print("============================================================", flush=True)
    print(" Drone 统一 Web UI 已启动（真机操作台 + 按需 3D 仿真）", flush=True)
    print(f"  WSL / 本机访问:      http://127.0.0.1:{args.port}/", flush=True)
    if wsl_ip:
        print(f"  Windows 浏览器直连:  http://{wsl_ip}:{args.port}/", flush=True)
    print("  提示: 3D 仿真默认不自动启动，可在页面切换至「3D 仿真平台」按需启动。", flush=True)
    print("============================================================", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        real_mgr.disconnect()
        sim_mgr.stop()
        server.server_close()


if __name__ == "__main__":
    main()
