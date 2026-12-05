"""On-demand RMUC 2027 3D Simulation backend manager and headless CLI runner.

Simulation (MuJoCo + OpenGL GPU camera + onboard C mission/policy loop) is NOT
started at web server boot; instead SimManager starts and stops SimRunnerThread
on demand when requested from the Web UI.
"""
from __future__ import annotations

import json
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
    (8.85, 0.00, 0.80),    # Line up 2.6 m in front of +X Base upper armor -> AUX2 handover!
]

SAME_SIDE_PAD1_TRANSIT_WAYPOINTS = [
    (2.60, 1.00, 1.55),
    (8.85, 0.00, 0.80),
]

SAME_SIDE_PAD2_MINUS_X_WAYPOINTS = [
    (-2.60, -1.00, 1.55),
    (-8.85, 0.00, 0.80),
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
        os.environ.setdefault("DISPLAY", ":0")
        os.environ.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")

        world: RMUC2027World | None = None
        sess: RMUC2027Session | None = None
        try:
            world = RMUC2027World(
                profile_path=self.initial_cfg.profile_path or DEFAULT_PROFILE_PATH,
                enable_gpu_camera=True,
                add_vertical_boards=self.initial_cfg.add_vertical_boards,
            )
            self.meta = world.meta
            cfg = self.initial_cfg
            if cfg.control_mode == "s55_hold" and cfg.preset.startswith("midrange_") and cfg.spawn_pos is None:
                p0 = world.meta["presets"][cfg.preset]["spawn_pos"]
                cfg.spawn_pos = (p0[0], p0[1], max(0.0, p0[2] - 0.033) + 0.72)
            sess = RMUC2027Session(world, cfg)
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
                        wps = default_waypoints_for_preset(preset, self.use_pilot_transit)
                        spawn_pos = None
                        if mode == "s55_hold" and preset.startswith("midrange_"):
                            p0 = world.meta["presets"][preset]["spawn_pos"]
                            spawn_pos = (p0[0], p0[1], max(0.0, p0[2] - 0.033) + 0.72)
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
                        do_jpg = do_single_step or (now - last_jpg_t >= 0.045)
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


class SimManager:
    """Lazy on-demand lifecycle manager for the 3D simulation thread."""

    def __init__(self, base_cfg: RMUC2027SimConfig, use_pilot_transit: bool = True) -> None:
        self._lock = threading.RLock()
        self.base_cfg = base_cfg
        self.use_pilot_transit = use_pilot_transit
        self._runner: SimRunnerThread | None = None
        self._status = "stopped"  # stopped | starting | running | error
        self._error = ""

    def start(self, overrides: dict[str, Any] | None = None) -> dict[str, Any]:
        overrides = overrides or {}
        with self._lock:
            if self._status in ("starting", "running") and self._runner is not None:
                if overrides and self._status == "running":
                    cmd = dict(overrides)
                    cmd["action"] = "reconfigure"
                    self._runner.send_cmd(cmd)
                return self.get_status()

            preset = str(overrides.get("preset", self.base_cfg.preset))
            mode = str(overrides.get("control_mode", self.base_cfg.control_mode))
            use_pilot = bool(overrides.get("use_pilot_transit", self.use_pilot_transit))
            add_boards = bool(overrides.get("add_vertical_boards", self.base_cfg.add_vertical_boards))
            use_s55_m = bool(overrides.get("use_s55_in_mission", self.base_cfg.use_s55_in_mission))
            randomize = overrides.get("randomize", self.base_cfg.randomize)
            wps = default_waypoints_for_preset(preset, use_pilot)

            cfg = RMUC2027SimConfig(
                preset=preset,
                control_mode=mode,
                use_s55_in_mission=use_s55_m,
                add_vertical_boards=add_boards,
                seed=self.base_cfg.seed,
                profile_path=self.base_cfg.profile_path,
                randomize=randomize,
                pilot_waypoints=wps,
                pilot_handover_on_vision=True,
            )

            runner = SimRunnerThread(cfg, use_pilot_transit=use_pilot)
            self._runner = runner
            self._status = "starting"
            self._error = ""
            runner.start()

            def _watch_ready() -> None:
                runner.ready_ev.wait()
                with self._lock:
                    if self._runner is not runner:
                        return
                    if runner.init_error is not None:
                        self._status = "error"
                        self._error = str(runner.init_error)
                        self._runner = None
                    elif not runner.stop_ev.is_set():
                        self._status = "running"

            threading.Thread(target=_watch_ready, daemon=True).start()
            return self.get_status()

    def stop(self) -> dict[str, Any]:
        with self._lock:
            runner = self._runner
            self._runner = None
            self._status = "stopped"
            self._error = ""
        if runner is not None:
            runner.stop_ev.set()
            runner.join(timeout=5.0)
        return self.get_status()

    def get_runner(self) -> SimRunnerThread | None:
        with self._lock:
            return self._runner if self._status == "running" else None

    def send_cmd(self, cmd: dict[str, Any]) -> bool:
        runner = self.get_runner()
        if runner is None:
            return False
        runner.send_cmd(cmd)
        return True

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            meta = dict(self._runner.meta) if (self._status == "running" and self._runner is not None) else None
            return {
                "status": self._status,
                "error": self._error,
                "meta": meta,
            }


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
        cfg.spawn_pos = (p0[0], p0[1], max(0.0, p0[2] - 0.033) + 0.72)
    sess = RMUC2027Session(world, cfg)
    try:
        res = sess.run_headless(duration_s=duration_s)
        summary = {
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
        }
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        if out_path is not None:
            out_path.parent.mkdir(parents=True, exist_ok=True)
            out_path.write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
        return res
    finally:
        sess.close()
        world.close()
