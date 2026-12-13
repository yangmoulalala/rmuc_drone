"""On-demand RMUC 2027 3D Simulation backend manager and headless CLI runner.

Simulation (BVH + OpenGL GPU camera + onboard C mission/policy loop) runs inside
an isolated spawned subprocess so that:
  1. Starting/stopping the 3D simulation repeatedly never corrupts Mesa/OpenGL
     process-global state or crashes the main Web UI server.
  2. Stopping the simulation releases 100% of GPU/OpenGL/CPU resources.
  3. Heavy simulation never contends with the Real-Drone SSH/MJPEG server GIL.
"""
from __future__ import annotations

import json
import multiprocessing as mp
import os
import queue
import threading
import time
from pathlib import Path
from typing import Any

import cv2

from sim.drone_profile import DEFAULT_PROFILE_PATH
from sim.rmuc2027_sim import RMUC2027Session, RMUC2027SimConfig, RMUC2027World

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


def default_waypoints_for_preset(preset: str, enable_transit: bool) -> list[tuple[float, float, float]]:
    if not enable_transit:
        return []
    if preset == "cross_arena_pad2_to_base_plus_x":
        return list(CROSS_ARENA_TRANSIT_WAYPOINTS)
    if preset == "same_side_pad1_to_base_plus_x":
        return list(SAME_SIDE_PAD1_TRANSIT_WAYPOINTS)
    if preset == "same_side_pad2_to_base_minus_x":
        return list(SAME_SIDE_PAD2_MINUS_X_WAYPOINTS)
    return []


def _parse_opt_float(val: Any) -> float | None:
    if val is None or str(val).strip() == "":
        return None
    return float(val)


def _apply_runtime_params_to_cfg(cfg: RMUC2027SimConfig, data: dict[str, Any]) -> None:
    rp = data.get("runtime_params") if isinstance(data.get("runtime_params"), dict) else data
    if not isinstance(rp, dict):
        return
    if "hold_altitude" in rp:
        v = _parse_opt_float(rp["hold_altitude"])
        cfg.hold_altitude_m = 0.0 if v is None or v <= 0.0 else max(0.25, min(3.0, v))
    if "takeoff_altitude" in rp:
        v = _parse_opt_float(rp["takeoff_altitude"])
        if v is not None:
            cfg.takeoff_altitude_m = max(0.25, min(3.0, v))
    if "aim_altitude" in rp:
        v = _parse_opt_float(rp["aim_altitude"])
        cfg.aim_altitude_m = 0.0 if v is None or v <= 0.0 else max(0.30, min(3.0, v))
    if "approach_speed" in rp:
        v = _parse_opt_float(rp["approach_speed"])
        if v is not None:
            cfg.approach_speed_m_s = max(0.8, min(3.5, v))
            if "strike_speed_m_s" not in rp:
                cfg.strike_speed_m_s = max(1.0, min(3.2, v))
    if "strike_speed_m_s" in rp:
        v = _parse_opt_float(rp["strike_speed_m_s"])
        if v is not None:
            cfg.strike_speed_m_s = max(1.0, min(3.2, v))
            cfg.approach_speed_m_s = cfg.strike_speed_m_s
    if "cruise_speed_m_s" in rp:
        v = _parse_opt_float(rp["cruise_speed_m_s"])
        if v is not None:
            cfg.cruise_speed_m_s = max(1.2, min(3.5, v))
    if "mission_profile" in rp and rp["mission_profile"] is not None:
        mp = str(rp["mission_profile"]).strip().lower()
        cfg.mission_profile = mp if mp else None
    if "route_waypoints" in rp:
        rw = rp["route_waypoints"]
        if isinstance(rw, list):
            cfg.route_waypoints = [
                [float(c) for c in wp[:4]]
                for wp in rw
                if isinstance(wp, (list, tuple)) and len(wp) >= 3
            ]
        elif isinstance(rw, str):
            wps: list[list[float]] = []
            for seg in rw.split(";"):
                seg = seg.strip()
                if not seg:
                    continue
                parts = [p.strip() for p in seg.split(",")]
                if len(parts) >= 3:
                    try:
                        vals = [float(x) for x in parts[:4]]
                        if len(vals) == 3:
                            vals.append(0.75)
                        wps.append(vals)
                    except ValueError:
                        pass
            cfg.route_waypoints = wps
    if "search_yaw_rate" in rp:
        v = _parse_opt_float(rp["search_yaw_rate"])
        if v is not None:
            cfg.search_yaw_rate_deg_s = max(0.0, min(160.0, v))
    if "retreat_dist" in rp:
        v = _parse_opt_float(rp["retreat_dist"])
        if v is not None:
            cfg.retreat_dist_m = max(0.5, min(3.5, v))
    if "retreat_speed" in rp:
        v = _parse_opt_float(rp["retreat_speed"])
        if v is not None:
            cfg.retreat_speed_m_s = max(0.3, min(2.2, v))
    if "low_battery" in rp:
        v = _parse_opt_float(rp["low_battery"])
        cfg.low_battery_volts = None if v is None else max(2.4, min(4.2, v))
    if "impact_g" in rp:
        v = _parse_opt_float(rp["impact_g"])
        if v is not None:
            cfg.impact_fwd_decel_g = max(0.8, min(8.0, v))
    if "max_turtle" in rp:
        v = _parse_opt_float(rp["max_turtle"])
        if v is not None:
            cfg.max_turtle_attempts = max(0, min(6, int(round(v))))
    if "use_s55_approach" in rp and rp["use_s55_approach"] is not None:
        cfg.use_s55_in_mission = bool(rp["use_s55_approach"])
    if "target_color" in rp and rp["target_color"] is not None:
        tc = str(rp["target_color"]).strip().lower()
        cfg.target_color = "blue" if tc in ("blue", "1") else "red"
    if "restrike_style" in rp and rp["restrike_style"] is not None:
        rs = str(rp["restrike_style"]).strip().lower()
        cfg.restrike_style = "pendulum" if rs in ("pendulum", "1") else "conservative"


def _put_latest(q: mp.Queue, item: Any) -> None:
    """Push item into a bounded queue, dropping oldest stale item if full."""
    while True:
        try:
            q.put_nowait(item)
            return
        except queue.Full:
            try:
                q.get_nowait()
            except queue.Empty:
                pass


def _sim_worker_main(
    initial_cfg: RMUC2027SimConfig,
    use_pilot_transit: bool,
    cmd_q: mp.Queue,
    ready_q: mp.Queue,
    frame_q: mp.Queue,
) -> None:
    """Subprocess entry point owning the OpenGL context and RMUC2027Session."""
    os.environ.setdefault("DISPLAY", ":0")
    os.environ.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")

    world: RMUC2027World | None = None
    sess: RMUC2027Session | None = None
    running = True
    sim_speed = 1.0
    pilot_transit = use_pilot_transit

    def publish(render_jpg: bool = True) -> None:
        assert sess is not None
        snap = sess.telemetry_snapshot()
        snap["running"] = running
        snap["sim_speed"] = sim_speed
        jpg_bytes = None
        if render_jpg:
            bgr = sess.render_annotated_fpv_bgr()
            ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                jpg_bytes = buf.tobytes()
        _put_latest(frame_q, (snap, list(sess.trajectory), jpg_bytes))

    try:
        world = RMUC2027World(
            profile_path=initial_cfg.profile_path or DEFAULT_PROFILE_PATH,
            enable_gpu_camera=True,
            add_vertical_boards=initial_cfg.add_vertical_boards,
        )
        cfg = initial_cfg
        if cfg.control_mode == "s55_hold" and cfg.preset.startswith("midrange_") and cfg.spawn_pos is None:
            p0 = world.meta["presets"][cfg.preset]["spawn_pos"]
            cfg.spawn_pos = (p0[0], p0[1], 0.72)
        sess = RMUC2027Session(world, cfg)
        sess.step()
        publish(render_jpg=True)
        ready_q.put(("ok", world.meta))
    except Exception as exc:
        ready_q.put(("error", str(exc)))
        if sess is not None:
            try:
                sess.close()
            except Exception:
                pass
        if world is not None:
            try:
                world.close()
            except Exception:
                pass
        return

    last_jpg_t = 0.0
    next_step_t = time.perf_counter()
    try:
        while True:
            do_single_step = False
            while True:
                try:
                    cmd = cmd_q.get_nowait()
                except queue.Empty:
                    break
                act = cmd.get("action")
                if act == "shutdown":
                    return
                elif act == "play":
                    running = True
                    next_step_t = time.perf_counter()
                elif act == "pause":
                    running = False
                elif act == "step":
                    running = False
                    do_single_step = True
                elif act == "reset":
                    if "seed_locked" in cmd:
                        sess.cfg.seed_locked = bool(cmd["seed_locked"])
                    if "seed" in cmd and cmd["seed"] is not None and str(cmd["seed"]).strip() != "":
                        sess.cfg.seed = int(cmd["seed"]) & 0x7FFFFFFF
                    elif not sess.cfg.seed_locked:
                        sess.cfg.seed = None
                    sess.reset(sess.cfg)
                    sess.step()
                    publish(render_jpg=True)
                    next_step_t = time.perf_counter()
                elif act == "rerandomize":
                    world.reload_profile()
                    sess.cfg.seed = None
                    sess.cfg.seed_locked = False
                    sess.reset(sess.cfg)
                    sess.step()
                    publish(render_jpg=True)
                    next_step_t = time.perf_counter()
                elif act == "reload_profile":
                    world.reload_profile()
                    sess.reset(sess.cfg)
                    sess.step()
                    publish(render_jpg=True)
                    next_step_t = time.perf_counter()
                elif act == "reconfigure":
                    world.reload_profile()
                    preset = str(cmd.get("preset", sess.cfg.preset))
                    mode = str(cmd.get("control_mode", sess.cfg.control_mode))
                    pilot_transit = bool(cmd.get("use_pilot_transit", pilot_transit))
                    add_boards = bool(cmd.get("add_vertical_boards", sess.cfg.add_vertical_boards))
                    use_s55_m = bool(cmd.get("use_s55_in_mission", sess.cfg.use_s55_in_mission))
                    randomize = bool(cmd.get("randomize", True))
                    wps = default_waypoints_for_preset(preset, pilot_transit)
                    spawn_pos = None
                    if mode == "s55_hold" and preset.startswith("midrange_"):
                        p0 = world.meta["presets"][preset]["spawn_pos"]
                        spawn_pos = (p0[0], p0[1], 0.72)
                    seed_locked = bool(cmd.get("seed_locked", sess.cfg.seed_locked))
                    if "seed" in cmd and cmd["seed"] is not None and str(cmd["seed"]).strip() != "":
                        next_seed: int | None = int(cmd["seed"]) & 0x7FFFFFFF
                    elif seed_locked:
                        next_seed = sess.resolved_seed
                    else:
                        next_seed = None
                    new_cfg = RMUC2027SimConfig(
                        preset=preset,
                        control_mode=mode,
                        use_s55_in_mission=use_s55_m,
                        add_vertical_boards=add_boards,
                        seed=next_seed,
                        seed_locked=seed_locked,
                        profile_path=sess.cfg.profile_path,
                        randomize=randomize,
                        spawn_pos=spawn_pos,
                        hold_altitude_m=sess.cfg.hold_altitude_m,
                        takeoff_altitude_m=sess.cfg.takeoff_altitude_m,
                        aim_altitude_m=sess.cfg.aim_altitude_m,
                        approach_speed_m_s=sess.cfg.approach_speed_m_s,
                        strike_speed_m_s=sess.cfg.strike_speed_m_s,
                        cruise_speed_m_s=sess.cfg.cruise_speed_m_s,
                        mission_profile=None,
                        route_waypoints=list(sess.cfg.route_waypoints),
                        search_yaw_rate_deg_s=sess.cfg.search_yaw_rate_deg_s,
                        retreat_dist_m=sess.cfg.retreat_dist_m,
                        retreat_speed_m_s=sess.cfg.retreat_speed_m_s,
                        low_battery_volts=sess.cfg.low_battery_volts,
                        impact_fwd_decel_g=sess.cfg.impact_fwd_decel_g,
                        max_turtle_attempts=sess.cfg.max_turtle_attempts,
                        restrike_style=sess.cfg.restrike_style,
                        pilot_waypoints=wps,
                        pilot_handover_on_vision=True,
                    )
                    _apply_runtime_params_to_cfg(new_cfg, cmd)
                    sess.reset(new_cfg)
                    sess.step()
                    publish(render_jpg=True)
                    next_step_t = time.perf_counter()
                elif act == "set_params":
                    _apply_runtime_params_to_cfg(sess.cfg, cmd)
                    sess.apply_runtime_params()
                    sess.events.append({
                        "t_s": round(sess.t_s, 2),
                        "event": (
                            f"params: hold_z={sess.cfg.hold_altitude_m:.2f}m "
                            f"tkf={sess.cfg.takeoff_altitude_m:.2f}m "
                            f"aim={sess.cfg.aim_altitude_m:.2f}m "
                            f"spd={sess.cfg.approach_speed_m_s:.2f}m/s "
                            f"yaw={sess.cfg.search_yaw_rate_deg_s:.0f}deg/s"
                        ),
                    })
                    publish(render_jpg=False)

                if "sim_speed" in cmd:
                    sim_speed = max(0.1, min(4.0, float(cmd["sim_speed"])))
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
                            hw.summary["wind_xy_m_s"] = [
                                round(float(hw.wind_xy_m_s[0]), 2),
                                round(float(hw.wind_xy_m_s[1]), 2),
                            ]
                            sess.events.append({"t_s": round(sess.t_s, 2), "event": f"wind_xy={hw.summary['wind_xy_m_s']}"})

            if running or do_single_step:
                now = time.perf_counter()
                if do_single_step or now >= next_step_t:
                    sess.step()
                    period = sess.dt_ctrl / max(0.1, sim_speed)
                    next_step_t = max(now, next_step_t + period)
                    do_jpg = do_single_step or (now - last_jpg_t >= 0.045)
                    if do_jpg:
                        last_jpg_t = now
                    publish(render_jpg=do_jpg)
                else:
                    time.sleep(min(0.005, max(0.001, next_step_t - now)))
            else:
                publish(render_jpg=False)
                time.sleep(0.03)
    finally:
        if sess is not None:
            try:
                sess.close()
            except Exception:
                pass
        if world is not None:
            try:
                world.close()
            except Exception:
                pass


class SimManager:
    """Lazy on-demand subprocess lifecycle manager for the 3D simulation."""

    def __init__(self, base_cfg: RMUC2027SimConfig, use_pilot_transit: bool = False) -> None:
        self._lock = threading.RLock()
        self.base_cfg = base_cfg
        self.use_pilot_transit = use_pilot_transit
        self._ctx = mp.get_context("spawn")

        self._proc: mp.Process | None = None
        self._cmd_q: mp.Queue | None = None
        self._ready_q: mp.Queue | None = None
        self._frame_q: mp.Queue | None = None
        self._pump_stop = threading.Event()
        self._pump_thread: threading.Thread | None = None

        self._status = "stopped"  # stopped | starting | running | error
        self._error = ""
        self._meta: dict[str, Any] | None = None
        self._latest_state: dict[str, Any] = {}
        self._latest_traj: list[list[float]] = []
        self._latest_jpg: bytes = b""
        self._frame_seq = 0

    def start(self, overrides: dict[str, Any] | None = None) -> dict[str, Any]:
        overrides = overrides or {}
        with self._lock:
            if self._status in ("starting", "running") and self._proc is not None and self._proc.is_alive():
                if overrides and self._status == "running":
                    cmd = dict(overrides)
                    cmd["action"] = "reconfigure"
                    self.send_cmd(cmd)
                return self.get_status()

        # Ensure any previous dead/stale worker is cleaned up before spawning a new one
        self.stop()

        with self._lock:
            preset = str(overrides.get("preset", self.base_cfg.preset))
            mode = str(overrides.get("control_mode", self.base_cfg.control_mode))
            use_pilot = bool(overrides.get("use_pilot_transit", self.use_pilot_transit))
            add_boards = bool(overrides.get("add_vertical_boards", self.base_cfg.add_vertical_boards))
            use_s55_m = bool(overrides.get("use_s55_in_mission", self.base_cfg.use_s55_in_mission))
            randomize = overrides.get("randomize", self.base_cfg.randomize)
            wps = default_waypoints_for_preset(preset, use_pilot)

            seed_locked = bool(overrides.get("seed_locked", self.base_cfg.seed_locked))
            if "seed" in overrides and overrides["seed"] is not None and str(overrides["seed"]).strip() != "":
                start_seed: int | None = int(overrides["seed"]) & 0x7FFFFFFF
            elif seed_locked:
                start_seed = self.base_cfg.seed
            else:
                start_seed = None
            cfg = RMUC2027SimConfig(
                preset=preset,
                control_mode=mode,
                use_s55_in_mission=use_s55_m,
                add_vertical_boards=add_boards,
                seed=start_seed,
                seed_locked=seed_locked,
                profile_path=self.base_cfg.profile_path,
                randomize=randomize,
                hold_altitude_m=self.base_cfg.hold_altitude_m,
                takeoff_altitude_m=self.base_cfg.takeoff_altitude_m,
                aim_altitude_m=self.base_cfg.aim_altitude_m,
                approach_speed_m_s=self.base_cfg.approach_speed_m_s,
                strike_speed_m_s=self.base_cfg.strike_speed_m_s,
                cruise_speed_m_s=self.base_cfg.cruise_speed_m_s,
                mission_profile=self.base_cfg.mission_profile,
                route_waypoints=list(self.base_cfg.route_waypoints),
                search_yaw_rate_deg_s=self.base_cfg.search_yaw_rate_deg_s,
                retreat_dist_m=self.base_cfg.retreat_dist_m,
                retreat_speed_m_s=self.base_cfg.retreat_speed_m_s,
                low_battery_volts=self.base_cfg.low_battery_volts,
                impact_fwd_decel_g=self.base_cfg.impact_fwd_decel_g,
                max_turtle_attempts=self.base_cfg.max_turtle_attempts,
                restrike_style=self.base_cfg.restrike_style,
                pilot_waypoints=wps,
                pilot_handover_on_vision=True,
            )
            _apply_runtime_params_to_cfg(cfg, overrides)
            _apply_runtime_params_to_cfg(self.base_cfg, overrides)

            cmd_q = self._ctx.Queue()
            ready_q = self._ctx.Queue(maxsize=2)
            frame_q = self._ctx.Queue(maxsize=4)
            proc = self._ctx.Process(
                target=_sim_worker_main,
                args=(cfg, use_pilot, cmd_q, ready_q, frame_q),
                daemon=True,
            )
            self._cmd_q = cmd_q
            self._ready_q = ready_q
            self._frame_q = frame_q
            self._proc = proc
            self._pump_stop = threading.Event()
            self._status = "starting"
            self._error = ""
            self._meta = None
            self._latest_state = {}
            self._latest_traj = []
            self._latest_jpg = b""
            self._frame_seq = 0
            proc.start()

            pump_stop = self._pump_stop

            def _pump() -> None:
                # 1. Wait for startup ready/error
                while not pump_stop.is_set():
                    try:
                        kind, payload = ready_q.get(timeout=0.1)
                        with self._lock:
                            if self._proc is not proc:
                                return
                            if kind == "ok":
                                self._meta = payload
                                self._status = "running"
                            else:
                                self._status = "error"
                                self._error = str(payload)
                                return
                        break
                    except queue.Empty:
                        if not proc.is_alive():
                            with self._lock:
                                if self._proc is proc:
                                    self._status = "error"
                                    self._error = f"仿真进程异常退出 (exitcode={proc.exitcode})"
                            return

                # 2. Drain telemetry & FPV frames while running
                while not pump_stop.is_set():
                    try:
                        snap, traj, jpg = frame_q.get(timeout=0.1)
                        with self._lock:
                            if self._proc is not proc:
                                return
                            self._latest_state = snap
                            self._latest_traj = traj
                            if jpg is not None:
                                self._latest_jpg = jpg
                                self._frame_seq += 1
                    except queue.Empty:
                        if not proc.is_alive():
                            with self._lock:
                                if self._proc is proc and not pump_stop.is_set():
                                    self._status = "error"
                                    self._error = f"仿真进程已退出 (exitcode={proc.exitcode})"
                            return

            t = threading.Thread(target=_pump, daemon=True)
            self._pump_thread = t
            t.start()
            return self.get_status()

    def stop(self) -> dict[str, Any]:
        with self._lock:
            proc = self._proc
            cmd_q = self._cmd_q
            ready_q = self._ready_q
            frame_q = self._frame_q
            pump_stop = self._pump_stop
            pump_thread = self._pump_thread

            self._proc = None
            self._cmd_q = None
            self._ready_q = None
            self._frame_q = None
            self._pump_thread = None
            self._status = "stopped"
            self._error = ""
            self._meta = None
            self._latest_state = {}
            self._latest_traj = []
            self._latest_jpg = b""

        pump_stop.set()
        if cmd_q is not None and proc is not None and proc.is_alive():
            try:
                cmd_q.put_nowait({"action": "shutdown"})
            except Exception:
                pass
        if proc is not None:
            try:
                proc.join(timeout=1.0)
                if proc.is_alive():
                    proc.terminate()
                    proc.join(timeout=0.8)
                if proc.is_alive():
                    proc.kill()
                    proc.join(timeout=0.5)
            except Exception:
                pass
        if pump_thread is not None and pump_thread.is_alive():
            try:
                pump_thread.join(timeout=0.8)
            except Exception:
                pass
        for q in (cmd_q, ready_q, frame_q):
            if q is not None:
                try:
                    q.close()
                    q.cancel_join_thread()
                except Exception:
                    pass
        return self.get_status()

    def is_running(self) -> bool:
        with self._lock:
            return self._status == "running" and self._proc is not None and self._proc.is_alive()

    def send_cmd(self, cmd: dict[str, Any]) -> bool:
        with self._lock:
            if cmd.get("action") in ("set_params", "reconfigure"):
                _apply_runtime_params_to_cfg(self.base_cfg, cmd)
            if self._status != "running" or self._cmd_q is None:
                return False
            try:
                self._cmd_q.put_nowait(cmd)
                return True
            except Exception:
                return False

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            return {
                "status": self._status,
                "error": self._error,
                "meta": dict(self._meta) if self._meta else None,
            }

    def get_state(self) -> dict[str, Any]:
        with self._lock:
            if self._status != "running":
                return {"sim_status": self._status}
            return dict(self._latest_state)

    def get_trajectory(self) -> list[list[float]]:
        with self._lock:
            if self._status != "running":
                return []
            return list(self._latest_traj)

    def get_latest_jpg(self) -> tuple[int, bytes]:
        with self._lock:
            return self._frame_seq, self._latest_jpg


def run_headless_sim(cfg: RMUC2027SimConfig, duration_s: float, out_path: Path | None = None) -> dict[str, Any]:
    os.environ.setdefault("DISPLAY", ":0")
    os.environ.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")
    world = RMUC2027World(
        profile_path=cfg.profile_path or DEFAULT_PROFILE_PATH,
        enable_gpu_camera=True,
        add_vertical_boards=cfg.add_vertical_boards,
    )
    if cfg.control_mode == "s55_hold" and cfg.preset.startswith("midrange_"):
        p0 = world.meta["presets"][cfg.preset]["spawn_pos"]
        cfg.spawn_pos = (p0[0], p0[1], 0.72)
    sess = RMUC2027Session(world, cfg)
    try:
        res = sess.run_headless(duration_s=duration_s)
        summary = {
            "preset": res["preset"],
            "seed": res.get("seed"),
            "control_mode": res["control_mode"],
            "wall_s": res["wall_s"],
            "sim_fps": res["sim_fps"],
            "final_state": res["state"],
            "final_pos": res["pos"],
            "first_hit_s": res["first_hit_s"],
            "base_hits_count": res["base_hits_count"],
            "armor_hits_count": res["armor_hits_count"],
            "base_miss_hits_count": res["base_miss_hits_count"],
            "max_consecutive_hits": res["max_consecutive_hits"],
            "ctrl_impacts": res["ctrl_impacts"],
            "obstacle_hits_count": res["obstacle_hits_count"],
            "turtle_flips": res["turtle_flips"],
            "states_visited": res["states_visited"],
            "all_base_hits": res["all_base_hits"],
            "all_base_miss_hits": res["all_base_miss_hits"],
        }
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        if out_path is not None:
            out_path.parent.mkdir(parents=True, exist_ok=True)
            out_path.write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
        return res
    finally:
        sess.close()
        world.close()
