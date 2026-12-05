"""Interactive 3D Arena + FPV Web Cockpit & Headless CLI for RMUC 2027 Simulation.

Usage (from WSL /home/yang/drone):
  # Launch live interactive 3D Arena + SC3336 FPV + C-Vision Web Cockpit:
  .venv/bin/python -m tools.rmuc2027_sim_server --port 8770

  # Run headless end-to-end verification across presets & modes:
  .venv/bin/python -m tools.rmuc2027_sim_server --headless --preset cross_arena_pad2_to_base_plus_x --duration 28
"""
from __future__ import annotations

import argparse
import json
import os
import queue
import socket
import subprocess
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import cv2

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.drone_profile import DEFAULT_PROFILE_PATH  # noqa: E402
from sim.rmuc2027_map import DEFAULT_OUT_DIR  # noqa: E402
from sim.rmuc2027_sim import RMUC2027Session, RMUC2027SimConfig, RMUC2027World  # noqa: E402

UI_HTML_PATH = ROOT / "tools" / "rmuc2027_sim_ui.html"
THREE_JS_PATH = ROOT / "tools" / "vendor" / "three.min.js"

# Default pilot bypass-tower transit waypoints for cross-arena Pad2 -> +X Base (12.5m)
CROSS_ARENA_TRANSIT_WAYPOINTS = [
    (-1.03, -2.65, 2.05),  # Step off Pad 2 south of the central tower
    (2.60, -2.55, 1.45),   # Clear the central tower & descend to arena corridor
    (8.35, 0.00, 0.78),    # Line up 3.1 m in front of +X Base upper armor -> AUX2 handover!
]

SAME_SIDE_PAD1_TRANSIT_WAYPOINTS = [
    (2.60, 1.00, 1.55),
    (8.35, 0.00, 0.78),
]

SAME_SIDE_PAD2_MINUS_X_WAYPOINTS = [
    (-2.60, -1.00, 1.55),
    (-8.35, 0.00, 0.78),
]


def _default_waypoints_for_preset(preset: str, enable_transit: bool) -> list[tuple[float, float, float]]:
    if not enable_transit:
        return []
    if preset == "cross_arena_pad2_to_base_plus_x":
        return list(CROSS_ARENA_TRANSIT_WAYPOINTS)
    if preset == "same_side_pad1_to_base_plus_x":
        return list(SAME_SIDE_PAD1_TRANSIT_WAYPOINTS)
    if preset == "same_side_pad2_to_base_minus_x":
        return list(SAME_SIDE_PAD2_MINUS_X_WAYPOINTS)
    return []


class SimRunnerThread(threading.Thread):
    """Owns the OpenGL context and steps RMUC2027Session cleanly on a single thread."""

    def __init__(self, initial_cfg: RMUC2027SimConfig, use_pilot_transit: bool = True) -> None:
        super().__init__(daemon=True)
        self.initial_cfg = initial_cfg
        self.use_pilot_transit = use_pilot_transit
        self.cmd_q: queue.Queue[dict[str, Any]] = queue.Queue()
        self.lock = threading.Lock()
        self.ready_ev = threading.Event()
        self.stop_ev = threading.Event()
        self.init_error: Exception | None = None

        self.running = True
        self.sim_speed = 1.0
        self.meta: dict[str, Any] = {}
        self.latest_state: dict[str, Any] = {}
        self.latest_traj: list[list[float]] = []
        self.latest_jpg: bytes = b""
        self.frame_seq = 0

    def send_cmd(self, cmd: dict[str, Any]) -> None:
        self.cmd_q.put(cmd)

    def _publish(self, sess: RMUC2027Session, render_jpg: bool = True) -> None:
        snap = sess.telemetry_snapshot()
        snap["running"] = self.running
        snap["sim_speed"] = self.sim_speed
        jpg_bytes = None
        if render_jpg:
            bgr = sess.render_annotated_fpv_bgr()
            ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                jpg_bytes = buf.tobytes()
        with self.lock:
            self.latest_state = snap
            self.latest_traj = list(sess.trajectory)
            if jpg_bytes is not None:
                self.latest_jpg = jpg_bytes
                self.frame_seq += 1

    def run(self) -> None:
        world: RMUC2027World | None = None
        sess: RMUC2027Session | None = None
        try:
            world = RMUC2027World(
                profile_path=self.initial_cfg.profile_path or DEFAULT_PROFILE_PATH,
                enable_gpu_camera=True,
                add_vertical_boards=self.initial_cfg.add_vertical_boards,
            )
            self.meta = world.meta
            sess = RMUC2027Session(world, self.initial_cfg)
            sess.step()
            self._publish(sess, render_jpg=True)
        except Exception as exc:
            self.init_error = exc
            self.ready_ev.set()
            return
        self.ready_ev.set()

        last_jpg_t = 0.0
        next_step_t = time.perf_counter()
        try:
            while not self.stop_ev.is_set():
                # Process all queued UI commands
                do_single_step = False
                while True:
                    try:
                        cmd = self.cmd_q.get_nowait()
                    except queue.Empty:
                        break
                    act = cmd.get("action")
                    if act == "play":
                        self.running = True
                        next_step_t = time.perf_counter()
                    elif act == "pause":
                        self.running = False
                    elif act == "step":
                        self.running = False
                        do_single_step = True
                    elif act == "reset":
                        sess.reset(sess.cfg)
                        sess.step()
                        self._publish(sess, render_jpg=True)
                        next_step_t = time.perf_counter()
                    elif act == "rerandomize":
                        world.reload_profile()
                        sess.cfg.seed = int(time.time() * 1000) & 0x7FFFFFFF
                        sess.reset(sess.cfg)
                        sess.step()
                        self._publish(sess, render_jpg=True)
                        next_step_t = time.perf_counter()
                    elif act == "reload_profile":
                        world.reload_profile()
                        sess.reset(sess.cfg)
                        sess.step()
                        self._publish(sess, render_jpg=True)
                        next_step_t = time.perf_counter()
                    elif act == "reconfigure":
                        world.reload_profile()
                        preset = str(cmd.get("preset", sess.cfg.preset))
                        mode = str(cmd.get("control_mode", sess.cfg.control_mode))
                        self.use_pilot_transit = bool(cmd.get("use_pilot_transit", self.use_pilot_transit))
                        add_boards = bool(cmd.get("add_vertical_boards", sess.cfg.add_vertical_boards))
                        use_s55_m = bool(cmd.get("use_s55_in_mission", sess.cfg.use_s55_in_mission))
                        randomize = bool(cmd.get("randomize", True))
                        wps = _default_waypoints_for_preset(preset, self.use_pilot_transit)
                        spawn_pos = None
                        if mode == "s55_hold" and preset.startswith("midrange_"):
                            p0 = world.meta["presets"][preset]["spawn_pos"]
                            spawn_pos = (p0[0], p0[1], 0.72)  # Airborne start for position_hold + s55
                        new_cfg = RMUC2027SimConfig(
                            preset=preset,
                            control_mode=mode,
                            use_s55_in_mission=use_s55_m,
                            add_vertical_boards=add_boards,
                            seed=sess.cfg.seed,
                            profile_path=sess.cfg.profile_path,
                            randomize=randomize,
                            spawn_pos=spawn_pos,
                            pilot_waypoints=wps,
                            pilot_handover_on_vision=True,
                        )
                        sess.reset(new_cfg)
                        sess.step()
                        self._publish(sess, render_jpg=True)
                        next_step_t = time.perf_counter()

                    if "sim_speed" in cmd:
                        self.sim_speed = max(0.1, min(4.0, float(cmd["sim_speed"])))
                    if "human_arm" in cmd:
                        sess.human_arm = 1 if cmd["human_arm"] else 0
                    if "human_override" in cmd:
                        sess.human_override = 1 if cmd["human_override"] else 0
                        if sess.human_override:
                            sess.pilot_waypoints.clear()
                    if "pilot_goto" in cmd and isinstance(cmd["pilot_goto"], list) and len(cmd["pilot_goto"]) == 3:
                        gx, gy, gz = [float(v) for v in cmd["pilot_goto"]]
                        sess.set_pilot_waypoint(gx, gy, gz)
                    if "fault" in cmd:
                        f = cmd["fault"]
                        if f == "invert":
                            sess.inject_crash_invert()
                        elif f == "toggle_camera_stall":
                            sess.camera_stalled = not sess.camera_stalled
                            sess.events.append({"t_s": round(sess.t_s, 2), "event": f"camera_stalled={sess.camera_stalled}"})
                        elif f == "low_battery":
                            sess.inject_low_battery()
                        elif f == "toggle_wind":
                            hw = sess.hw_real
                            if hw is not None:
                                if float(hw.wind_xy_m_s[0]) == 0.0 and float(hw.wind_xy_m_s[1]) == 0.0:
                                    hw.wind_xy_m_s[:] = [0.0, 0.35]
                                else:
                                    hw.wind_xy_m_s[:] = [0.0, 0.0]
                                hw.summary["wind_xy_m_s"] = [round(float(hw.wind_xy_m_s[0]), 2), round(float(hw.wind_xy_m_s[1]), 2)]
                                sess.events.append({"t_s": round(sess.t_s, 2), "event": f"wind_xy={hw.summary['wind_xy_m_s']}"})

                if self.running or do_single_step:
                    now = time.perf_counter()
                    if do_single_step or now >= next_step_t:
                        sess.step()
                        period = sess.dt_ctrl / max(0.1, self.sim_speed)
                        next_step_t = max(now, next_step_t + period)
                        do_jpg = do_single_step or (now - last_jpg_t >= 0.045)  # ~22 FPS FPV web stream
                        if do_jpg:
                            last_jpg_t = now
                        self._publish(sess, render_jpg=do_jpg)
                    else:
                        time.sleep(min(0.005, max(0.001, next_step_t - now)))
                else:
                    self._publish(sess, render_jpg=False)
                    time.sleep(0.03)
        finally:
            if sess is not None:
                sess.close()
            if world is not None:
                world.close()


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


def make_handler(runner: SimRunnerThread, web_glb_path: Path):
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

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0]
            if path == "/" or path == "/index.html":
                self._send_bytes(UI_HTML_PATH.read_bytes(), "text/html; charset=utf-8")
            elif path == "/vendor/three.min.js":
                self._send_bytes(THREE_JS_PATH.read_bytes(), "application/javascript; charset=utf-8", cache="public, max-age=86400")
            elif path == "/assets/rmuc2027_arena_web.glb":
                self._send_bytes(web_glb_path.read_bytes(), "model/gltf-binary", cache="public, max-age=86400")
            elif path == "/api/meta":
                self._send_bytes(json.dumps(runner.meta, ensure_ascii=False).encode("utf-8"), "application/json")
            elif path == "/api/state":
                with runner.lock:
                    data = json.dumps(runner.latest_state, ensure_ascii=False).encode("utf-8")
                self._send_bytes(data, "application/json")
            elif path == "/api/trajectory":
                with runner.lock:
                    data = json.dumps({"points": runner.latest_traj}).encode("utf-8")
                self._send_bytes(data, "application/json")
            elif path == "/fpv.jpg":
                with runner.lock:
                    jpg = runner.latest_jpg
                self._send_bytes(jpg, "image/jpeg")
            elif path == "/mjpeg":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last_seq = -1
                try:
                    while not runner.stop_ev.is_set():
                        with runner.lock:
                            seq = runner.frame_seq
                            jpg = runner.latest_jpg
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
                except (BrokenPipeError, ConnectionResetError):
                    return
            else:
                self._send_bytes(b"Not found", "text/plain", status=404)

        def do_POST(self) -> None:
            path = self.path.split("?", 1)[0]
            if path == "/api/control":
                n = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(n) if n > 0 else b"{}"
                try:
                    cmd = json.loads(raw.decode("utf-8"))
                except Exception:
                    self._send_bytes(b'{"ok":false}', "application/json", status=400)
                    return
                runner.send_cmd(cmd)
                self._send_bytes(b'{"ok":true}', "application/json")
            else:
                self._send_bytes(b"Not found", "text/plain", status=404)

    return Handler


def main() -> None:
    ap = argparse.ArgumentParser(description="RMUC 2027 3D Simulation Platform (Web Cockpit & Headless CLI)")
    ap.add_argument("--port", type=int, default=8770, help="HTTP port for Web 3D/FPV cockpit")
    ap.add_argument("--profile", type=Path, default=DEFAULT_PROFILE_PATH, help="Drone hardware & randomization config JSON")
    ap.add_argument("--no-randomize", action="store_true", help="Disable hardware & mounting domain randomization")
    ap.add_argument("--seed", type=int, default=42, help="Random seed for hardware/mounting randomization")
    ap.add_argument("--preset", type=str, default="cross_arena_pad2_to_base_plus_x", help="Initial scenario preset")
    ap.add_argument("--mode", type=str, choices=["mission", "s55_hold"], default="mission", help="Onboard C control mode")
    ap.add_argument("--no-pilot-transit", action="store_true", help="Pure autonomous on pad (no pilot tower-bypass transit)")
    ap.add_argument("--cad-only-armor", action="store_true", help="Disable vertical 135x125mm target board overlay (raw CAD Base armor)")
    ap.add_argument("--headless", action="store_true", help="Run headless verification without launching web server")
    ap.add_argument("--duration", type=float, default=26.0, help="Headless simulation duration (s)")
    ap.add_argument("--out", type=Path, default=None, help="Optional JSON report path in headless mode")
    args = ap.parse_args()

    os.environ.setdefault("DISPLAY", ":0")
    os.environ.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")

    wps = _default_waypoints_for_preset(args.preset, not args.no_pilot_transit)
    cfg = RMUC2027SimConfig(
        preset=args.preset,
        control_mode=args.mode,
        add_vertical_boards=not args.cad_only_armor,
        seed=args.seed,
        profile_path=args.profile,
        randomize=False if args.no_randomize else None,
        pilot_waypoints=wps,
        pilot_handover_on_vision=True,
    )

    if args.headless:
        world = RMUC2027World(profile_path=args.profile, enable_gpu_camera=True, add_vertical_boards=cfg.add_vertical_boards)
        if args.mode == "s55_hold" and args.preset.startswith("midrange_"):
            p0 = world.meta["presets"][args.preset]["spawn_pos"]
            cfg.spawn_pos = (p0[0], p0[1], 0.72)
        sess = RMUC2027Session(world, cfg)
        res = sess.run_headless(duration_s=args.duration)
        print(json.dumps({
            "preset": res["preset"],
            "control_mode": res["control_mode"],
            "wall_s": res["wall_s"],
            "sim_fps": res["sim_fps"],
            "final_state": res["state"],
            "final_pos": res["pos"],
            "base_hits_count": res["base_hits_count"],
            "ctrl_impacts": res["ctrl_impacts"],
            "obstacle_hits_count": res["obstacle_hits_count"],
            "turtle_flips": res["turtle_flips"],
            "states_visited": res["states_visited"],
            "all_base_hits": res["all_base_hits"],
        }, ensure_ascii=False, indent=2))
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(res, ensure_ascii=False, indent=2))
        sess.close()
        world.close()
        return

    web_glb = DEFAULT_OUT_DIR / "rmuc2027_arena_web.glb"
    runner = SimRunnerThread(cfg, use_pilot_transit=not args.no_pilot_transit)
    runner.start()
    runner.ready_ev.wait()
    if runner.init_error is not None:
        raise runner.init_error

    server = ThreadingHTTPServer(("0.0.0.0", args.port), make_handler(runner, web_glb))
    wsl_ip = _detect_wsl_ip()
    print("============================================================", flush=True)
    print(" RMUC 2027 3D 无人机全流程仿真平台已启动", flush=True)
    print(f"  WSL / 本机访问:      http://127.0.0.1:{args.port}/", flush=True)
    if wsl_ip:
        print(f"  Windows 浏览器直连:  http://{wsl_ip}:{args.port}/", flush=True)
    print(f"  默认场景: {args.preset} | 模式: {args.mode}", flush=True)
    print("============================================================", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        runner.stop_ev.set()
        server.server_close()


if __name__ == "__main__":
    main()
