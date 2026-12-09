#!/usr/bin/env python3
"""Phase 4 progressive real-flight test driver & automatic gate analyzer.

Supports the 5-level zero-crash flight validation workflow from
docs/plan-unified-rearchitecture.md:
  Level 1: Indoor 0.8 m hover (30 s) — verifies 921600 link, 2.05 N thrust map,
           MTF02P flow scale, and online k_hat with AP_TEST_LEVEL1_HOVER lock.
  Level 2: 3 m visual Standoff alignment — hard-blocks COMMIT_STRIKE via
           AP_TEST_LEVEL2_STANDOFF and checks < 5 cm alignment accuracy.
  Level 3: Single controlled strike — allows exactly 1 strike -> arrest ->
           retreat -> hover hold via AP_TEST_LEVEL3_SINGLE to sweep v_min.
  Level 4: 3 m continuous piston re-strike (full loop, local_floor).
  Level 5: 10 m -> 20 m cross-arena autonomous corridor + strike (full loop).

Usage examples:
  python tools/phase4_flight_test.py status
  python tools/phase4_flight_test.py prepare --level 1 --hover-alt 0.80
  python tools/phase4_flight_test.py analyze --level 1
  python tools/phase4_flight_test.py prepare --level 3 --speed 1.5
  python tools/phase4_flight_test.py analyze --level 3
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from tools.real_backend import (  # noqa: E402
    DEFAULT_RUNTIME_PARAMS,
    format_runtime_params_file,
    parse_board_runtime_params,
    parse_policy_status,
)

DEFAULT_HOST = "172.32.0.93"
DEFAULT_USER = "root"
DEFAULT_PASS = "luckfox"
REMOTE_RUNTIME_PARAMS = "/oem/drone/runtime_params"
REMOTE_STATUS_FILE = "/tmp/drone-policy.status"
REMOTE_SD_FLIGHT_LOG = "/mnt/sdcard/drone-logs/drone-flight.jsonl"
REMOTE_FLIGHT_LOG = "/userdata/drone-flight.jsonl"
REMOTE_HOLD_LOG = "/tmp/drone-hold.jsonl"
PHASE4_LOG_DIR = REPO_ROOT / "work" / "real-flight-logs" / "phase4"


LEVEL_META: dict[int, dict[str, Any]] = {
    1: {
        "name": "Level 1: 室内 0.8 m 悬停 (30 s)",
        "flight_test_level": "level1_hover",
        "mission_profile": "local_floor",
        "route_mode": "floor",
        "default_speed": 1.50,
        "default_hover_alt": 0.80,
        "summary": "起飞至目标悬停高度后永久锁在 AP_TEST_HOVER_HOLD，绝不寻靶、绝不冲撞。",
        "checklist": [
            "确认室内净空 >= 2 m × 2 m，上方无遮挡，地面纹理清晰（保证 MTF02P 光流质量 >= 60）。",
            "电池满电（>= 3.85 V），遥控器解锁 + 拨开 OVERRIDE 开关进入自动悬停。",
            "保持悬停约 30 s 后拨回 OVERRIDE 手动接管或降落上锁，然后运行 analyze --level 1。",
        ],
    },
    2: {
        "name": "Level 2: 3 m 视觉 Standoff 对准（硬屏蔽 Commit）",
        "flight_test_level": "level2_standoff",
        "mission_profile": "local_floor",
        "route_mode": "floor",
        "default_speed": 1.80,
        "default_hover_alt": 0.0,
        "summary": "允许寻靶并稳停在装甲板正前方 d_standoff 齐平跟踪，硬屏蔽 AP_COMMIT_STRIKE。",
        "checklist": [
            "将无人机放在目标装甲板前方 2.5~3.5 m（可斜向 ±0.8 m / ±20°），确认靶板灯条已点亮且颜色匹配。",
            "解锁 + 拨开 OVERRIDE，观察飞机爬升、寻靶并在 d_standoff 处稳停齐平靶心。",
            "可缓慢晃动靶板测试跟踪 15~20 s，确认绝不会冲撞后切回手动降落，运行 analyze --level 2。",
        ],
    },
    3: {
        "name": "Level 3: 单次受控撞击 + 装甲触发速度 v_min 标定",
        "flight_test_level": "level3_single",
        "mission_profile": "local_floor",
        "route_mode": "floor",
        "default_speed": 1.20,
        "default_hover_alt": 0.0,
        "summary": "按 strike_speed_m_s 执行恰好 1 次撞击，改平后退后自动锁入安全悬停，不再二次复撞。",
        "checklist": [
            "建议按 1.2 -> 1.5 -> 1.8 -> 2.1 -> 2.4 m/s 逐档测试，记录裁判系统/装甲板是否稳定计分。",
            "无人机放于靶前 2.5~3.5 m，解锁 + OVERRIDE，观察单次对准→冲撞→改平→后退悬停全过程。",
            "后退悬停稳住后切回手动降落，运行 analyze --level 3 查看实测撞击速度 v_imp 与峰值过载。",
        ],
    },
    4: {
        "name": "Level 4: 3 m 连续活塞复撞（3~5 连击）",
        "flight_test_level": "full",
        "mission_profile": "local_floor",
        "route_mode": "floor",
        "default_speed": 2.00,
        "default_hover_alt": 0.0,
        "summary": "解锁完整 RETREAT_RESET 连续复撞循环，默认建议设为 v_min + 0.25 m/s。",
        "checklist": [
            "确认 Level 3 单次撞击连续稳定命中、无 command_invalid 断控后再执行 Level 4。",
            "测试 3~5 连击并观察低电期间是否平稳降速保高度、无偏下塌陷。",
            "落地后运行 analyze --level 4 检查平均复撞周期 <= 4.2 s 与全程零断控。",
        ],
    },
    5: {
        "name": "Level 5: 10 m -> 20 m 真场地全程自主跨场打击",
        "flight_test_level": "full",
        "mission_profile": "cross_arena_20m",
        "route_mode": "corridor",
        "default_speed": 2.00,
        "default_hover_alt": 0.0,
        "summary": "开启跨场航点走廊 + 远距视觉漏斗捕抓 + 连续打击完整比赛闭环。",
        "checklist": [
            "确认任务航线 profile（cross_arena_20m / cross_arena_pad2 / same_side_pad1）与起飞点、红蓝方镜像一致。",
            "先在 10 m 直线走廊验证航点与漏斗交接，再上 20 m 完整赛场路线。",
            "落地后运行 analyze --level 5 检查跨场净空、视觉交接与命中统计。",
        ],
    },
}


def ssh_connect(host: str, user: str, password: str, timeout: float = 6.0):
    try:
        import paramiko
    except ImportError as exc:
        raise RuntimeError(
            "缺少 paramiko，请使用项目虚拟环境运行：.venv/bin/python tools/phase4_flight_test.py ..."
        ) from exc
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(host, username=user, password=password, timeout=timeout)
    return client


def ssh_run(ssh, cmd: str, timeout: float = 15.0) -> tuple[int, str, str]:
    _, stdout, stderr = ssh.exec_command(cmd, timeout=timeout)
    rc = stdout.channel.recv_exit_status()
    out = stdout.read().decode("utf-8", errors="replace")
    err = stderr.read().decode("utf-8", errors="replace")
    return rc, out, err


def resolve_remote_flight_log(ssh, status_fields: dict[str, Any] | None = None) -> str:
    if status_fields:
        p = str(status_fields.get("flight_log_path", "")).strip()
        if p and p != "none" and p.startswith("/"):
            return p
    _, out, _ = ssh_run(
        ssh,
        f"if [ -f {REMOTE_SD_FLIGHT_LOG} ]; then echo {REMOTE_SD_FLIGHT_LOG}; else echo {REMOTE_FLIGHT_LOG}; fi",
    )
    cand = out.strip().splitlines()
    return cand[-1].strip() if cand and cand[-1].strip() else REMOTE_FLIGHT_LOG


def fetch_board_status(ssh) -> dict[str, Any]:
    _, status_raw, _ = ssh_run(ssh, f"cat {REMOTE_STATUS_FILE} 2>/dev/null || true")
    _, rp_raw, _ = ssh_run(ssh, f"cat {REMOTE_RUNTIME_PARAMS} 2>/dev/null || true")
    _, mtf_raw, _ = ssh_run(ssh, "cat /oem/drone/mtf_calib 2>/dev/null || true")
    _, pid_raw, _ = ssh_run(ssh, "pidof drone_shadow 2>/dev/null || true")
    _, baud_raw, _ = ssh_run(ssh, "stty -F /dev/ttyS4 speed 2>/dev/null || true")
    status = parse_policy_status(status_raw)
    mission_en, rparams = parse_board_runtime_params(rp_raw)
    return {
        "pid": pid_raw.strip(),
        "baud": baud_raw.strip(),
        "status": status["fields"],
        "mission_enabled": mission_en,
        "runtime_params": rparams,
        "mtf_calib": mtf_raw.strip(),
    }


def _f(d: dict[str, Any], key: str, default: float = float("nan")) -> float:
    try:
        return float(d.get(key, default))
    except (TypeError, ValueError):
        return default


def _i(d: dict[str, Any], key: str, default: int = 0) -> int:
    try:
        return int(float(d.get(key, default)))
    except (TypeError, ValueError):
        return default


def print_status_report(info: dict[str, Any]) -> bool:
    st = info["status"]
    rp = info["runtime_params"]
    print("=== RV1103 实时飞前健康检查 ===")
    print(
        f"  进程 PID       : {info['pid'] or '未运行'}  |  UART4 波特率: {info['baud'] or '未知'}"
    )
    print(
        f"  飞控链路       : {st.get('fc_variant', '?')} {st.get('fc_version', '?')} ({st.get('board', '?')})"
        f" | RTT={st.get('snapshot_rtt_ms', '?')} ms | IMU={st.get('attitude_rx_hz', '?')} Hz"
        f" | msp_errors={st.get('msp_errors', '?')}"
    )
    print(
        f"  0x2F31 撞击遥测: mission_supported={st.get('mission_supported', '?')}"
        f" | impact_peak_g={st.get('mission_impact_peak_g', '?')} g"
        f" | fwd_decel_g={st.get('mission_forward_decel_peak_g', '?')} g"
    )
    print(
        f"  MTF02P 光流    : valid={st.get('mtf_valid', '?')} | scale={st.get('mtf_flow_scale', '?')}"
        f" | align={st.get('position_hold_alignment', '?')}"
        f" | checksum_err={st.get('mtf_checksum_errors', '?')} | dist={st.get('mtf_distance_mm', '?')} mm"
    )
    print(
        f"  控制与视觉     : control_hz={st.get('control_hz', '?')} Hz (missed={st.get('control_missed', '?')})"
        f" | fps={st.get('fps', '?')} | state={st.get('mission_state', st.get('control_state', '?'))}"
        f" ({st.get('mission_reason', '')})"
    )
    print(
        f"  试飞门控与参数 : mission_enabled={int(info['mission_enabled'])}"
        f" | flight_test_level={st.get('flight_test_level', rp.get('flight_test_level', '?'))}"
        f" | profile={rp.get('mission_profile', '?')}"
        f" | strike_speed={rp.get('strike_speed_m_s', '?')} m/s"
        f" | hold_alt={rp.get('hold_altitude', '?')} m"
    )
    print(
        f"  电池与推力系数 : bat={st.get('battery_volts', '?')} V (filtered={st.get('mission_battery_filtered_v', '?')} V)"
        f" | k_hat={st.get('k_hat', '?')}"
    )
    log_cap_mb = _f(st, "flight_log_bytes", 0.0) / (1024.0 * 1024.0)
    print(
        f"  飞行日志存储   : path={st.get('flight_log_path', REMOTE_FLIGHT_LOG)}"
        f" | cap={log_cap_mb:.2f} MiB | dropped={st.get('flight_recorder_dropped', '0')}"
    )

    checks = [
        ("drone_shadow 运行中", bool(info["pid"])),
        ("UART 921600", info["baud"] == "921600"),
        ("MSP 零错误且 RTT <= 5 ms", _i(st, "msp_errors", 99) == 0 and _f(st, "snapshot_rtt_ms", 99) <= 5.0),
        ("IMU 频率 >= 95 Hz", _f(st, "attitude_rx_hz", 0.0) >= 95.0),
        ("0x2F31 常驻支持", _i(st, "mission_supported", 0) == 1),
        ("MTF02P 有效且零校验错", _i(st, "mtf_valid", 0) == 1 and _i(st, "mtf_checksum_errors", 99) == 0),
        ("70 Hz 控制零丢拍", _f(st, "control_hz", 0.0) >= 68.0 and _i(st, "control_missed", 99) == 0),
    ]
    all_ok = True
    print("\n--- 飞前门禁 ---")
    for label, ok in checks:
        mark = "PASS" if ok else "WARN"
        if not ok:
            all_ok = False
        print(f"  [{mark}] {label}")
    return all_ok


def cmd_status(args: argparse.Namespace) -> int:
    ssh = ssh_connect(args.host, args.user, args.password)
    try:
        info = fetch_board_status(ssh)
        ok = print_status_report(info)
        return 0 if ok else 2
    finally:
        ssh.close()


def cmd_prepare(args: argparse.Namespace) -> int:
    lvl = args.level
    meta = LEVEL_META[lvl]
    ssh = ssh_connect(args.host, args.user, args.password)
    try:
        cur = fetch_board_status(ssh)
        rp = dict(DEFAULT_RUNTIME_PARAMS)
        rp.update(cur["runtime_params"])

        rp["flight_test_level"] = meta["flight_test_level"]
        rp["mission_profile"] = args.profile or meta["mission_profile"]
        rp["route_mode"] = meta["route_mode"]
        rp["use_s55_approach"] = False
        speed = args.speed if args.speed is not None else meta["default_speed"]
        rp["strike_speed_m_s"] = speed
        rp["approach_speed"] = speed
        if args.cruise_speed is not None:
            rp["cruise_speed_m_s"] = args.cruise_speed
        if args.hover_alt is not None:
            rp["hold_altitude"] = args.hover_alt
        elif lvl == 1:
            rp["hold_altitude"] = meta["default_hover_alt"]
        else:
            rp["hold_altitude"] = 0.0
        if args.aim_alt is not None:
            rp["aim_altitude"] = args.aim_alt
        if args.color is not None:
            rp["target_color"] = args.color
        if args.waypoints is not None:
            rp["route_waypoints"] = args.waypoints

        rp_text = format_runtime_params_file(rp, mission_enabled=True)
        old_pid = cur["pid"]

        print(f"=== 配置 Phase 4 {meta['name']} ===")
        print(f"说明: {meta['summary']}")

        sftp = ssh.open_sftp()
        try:
            with sftp.open(REMOTE_RUNTIME_PARAMS, "w") as fh:
                fh.write(rp_text)
        finally:
            sftp.close()

        if not args.keep_log:
            # Archive existing flight log cleanly (permanently on SD card, or /tmp for NAND)
            # before restarting so the new test session starts with a clean log.
            ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
            active_log = resolve_remote_flight_log(ssh, cur["status"])
            if active_log.startswith("/mnt/sdcard/"):
                archive_dst = f"/mnt/sdcard/drone-logs/flight-prep-{ts}.jsonl"
            else:
                archive_dst = f"/tmp/drone-flight-prev-{ts}.jsonl"
            ssh_run(
                ssh,
                f"if [ -s {active_log} ]; then cp {active_log} {archive_dst} 2>/dev/null || true; fi; "
                f": > {active_log}; rm -f {active_log}.1 2>/dev/null || true; "
                f": > {REMOTE_HOLD_LOG} 2>/dev/null || true",
            )

        # Restart the policy supervisor so camera_config.sh re-reads /oem/drone/runtime_params
        ssh_run(ssh, "/oem/drone/stop_policy.sh >/dev/null 2>&1 || true; /oem/drone/start_policy.sh", timeout=20.0)

        deadline = time.time() + 12.0
        info = None
        while time.time() < deadline:
            time.sleep(0.6)
            cand = fetch_board_status(ssh)
            st = cand["status"]
            if (
                cand["pid"]
                and cand["pid"] != old_pid
                and st.get("flight_test_level") == meta["flight_test_level"]
                and _i(st, "control_ticks", 0) >= 35
            ):
                info = cand
                break
        if info is None:
            info = fetch_board_status(ssh)

        ok = print_status_report(info)
        actual_lvl = info["status"].get("flight_test_level", "")
        if actual_lvl != meta["flight_test_level"]:
            print(
                f"\n[FAIL] 板端 flight_test_level={actual_lvl!r} != 期望 {meta['flight_test_level']!r}，"
                "请确认已将最新版 drone_shadow 与 camera_config.sh 部署至 RV1103！"
            )
            return 1

        print("\n=== 试飞操作清单 ===")
        for idx, item in enumerate(meta["checklist"], 1):
            print(f"  {idx}. {item}")
        print(f"\n落地后立即运行验收：\n  .venv/bin/python tools/phase4_flight_test.py analyze --level {lvl}")
        return 0 if ok else 2
    finally:
        ssh.close()


def percentile(values: list[float], p: float) -> float:
    if not values:
        return float("nan")
    s = sorted(values)
    k = (len(s) - 1) * (p / 100.0)
    lo = int(math.floor(k))
    hi = min(len(s) - 1, int(math.ceil(k)))
    if lo == hi:
        return s[lo]
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def load_jsonl(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8", errors="replace") as fh:
        for line in fh:
            line = line.strip()
            if not line or not line.startswith("{"):
                continue
            try:
                records.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return records


def split_latest_session(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Split mission_diag records into sessions by (boot_id, pid) and idle gaps > 2 s."""
    diag = [r for r in records if r.get("event") == "mission_diag"]
    if not diag:
        return []
    sessions: list[list[dict[str, Any]]] = []
    cur: list[dict[str, Any]] = []
    prev_key = None
    prev_t = None
    for r in diag:
        key = (r.get("boot_id"), r.get("pid"))
        t_ms = int(r.get("t_ms", 0))
        state = r.get("state", "")
        is_break = False
        if cur:
            if key != prev_key:
                is_break = True
            elif prev_t is not None and (t_ms < prev_t or t_ms - prev_t > 2500):
                is_break = True
            elif state == "AP_PREFLIGHT_CALIB" and cur[-1].get("state") not in ("AP_IDLE", "AP_PREFLIGHT_CALIB"):
                is_break = True
        if is_break and cur:
            sessions.append(cur)
            cur = []
        if state != "AP_IDLE":
            cur.append(r)
        prev_key = key
        prev_t = t_ms
    if cur:
        sessions.append(cur)
    # Prefer the most recent session with >= 10 samples (avoid tiny accidental arm blips)
    substantial = [s for s in sessions if len(s) >= 10]
    return substantial[-1] if substantial else (sessions[-1] if sessions else [])


def analyze_records(records: list[dict[str, Any]], level: int, all_sessions: bool = False) -> dict[str, Any]:
    flight_events = [r for r in records if r.get("event") == "flight"]
    if all_sessions:
        diag = [r for r in records if r.get("event") == "mission_diag" and r.get("state") != "AP_IDLE"]
    else:
        diag = split_latest_session(records)

    if not diag:
        return {
            "level": level,
            "ok": False,
            "error": "日志中未找到有效的 mission_diag 飞行记录（确认是否在 mission_enabled=1 下解锁起飞）。",
            "gates": [],
        }

    t0 = int(diag[0].get("t_ms", 0))
    t1 = int(diag[-1].get("t_ms", 0))
    dur_s = max(0.0, (t1 - t0) / 1000.0)

    # State timeline
    transitions: list[dict[str, Any]] = []
    for r in diag:
        st = r.get("state", "?")
        rs = r.get("reason", "")
        if not transitions or transitions[-1]["state"] != st:
            transitions.append({"t_s": round((int(r.get("t_ms", t0)) - t0) / 1000.0, 2), "state": st, "reason": rs})

    # Safety & common health stats
    cmd_invalid = sum(
        1
        for r in flight_events
        if "command_invalid" in str(r.get("reason", "")) or r.get("handoff_released") in (1, True)
    )
    turtles = max((int(r.get("turt", 0)) for r in diag), default=0)
    k_hats = [float(r["k_hat"]) for r in diag if isinstance(r.get("k_hat"), (int, float)) and r["k_hat"] > 0]
    bats = [float(r["bat_f"]) for r in diag if isinstance(r.get("bat_f"), (int, float)) and r["bat_f"] > 1.5]
    airborne_diag = [
        r
        for r in diag
        if r.get("state") not in ("AP_IDLE", "AP_PREFLIGHT_CALIB", "AP_LANDED_DONE", "AP_FAULT_DISARM")
    ]
    flow_ok_ratio = (
        sum(1 for r in airborne_diag if r.get("flow_ok")) / len(airborne_diag)
        if airborne_diag
        else 0.0
    )
    test_levels_seen = sorted({int(r.get("test_lvl", 0)) for r in diag if "test_lvl" in r})

    gates: list[dict[str, Any]] = []
    metrics: dict[str, Any] = {
        "samples": len(diag),
        "duration_s": round(dur_s, 2),
        "transitions": transitions,
        "test_levels_seen": test_levels_seen,
        "command_invalid_count": cmd_invalid,
        "turtle_flips": turtles,
        "flow_ok_ratio": round(flow_ok_ratio, 3),
        "k_hat_final": round(k_hats[-1], 3) if k_hats else None,
        "k_hat_min": round(min(k_hats), 3) if k_hats else None,
        "k_hat_max": round(max(k_hats), 3) if k_hats else None,
        "battery_min_v": round(min(bats), 3) if bats else None,
    }

    def add_gate(name: str, passed: bool, detail: str, required: bool = True) -> None:
        gates.append({"name": name, "passed": bool(passed), "detail": detail, "required": required})

    add_gate("零 command_invalid / 断控锁死", cmd_invalid == 0, f"count={cmd_invalid}")
    if k_hats:
        add_gate(
            "在线推力系数 k_hat 合理收敛",
            0.75 <= k_hats[-1] <= 1.25,
            f"final={k_hats[-1]:.3f} (range {min(k_hats):.3f}..{max(k_hats):.3f})",
        )

    if level == 1:
        hover = [r for r in diag if r.get("state") == "AP_TEST_HOVER_HOLD"]
        hover_dur_s = (
            (int(hover[-1]["t_ms"]) - int(hover[0]["t_ms"])) / 1000.0 if len(hover) >= 2 else 0.0
        )
        # Skip initial 1.5 s settle window when evaluating steady-state hover
        t_settle = int(hover[0]["t_ms"]) + 1500 if hover else 0
        steady = [r for r in hover if int(r.get("t_ms", 0)) >= t_settle] or hover
        drifts = [math.hypot(float(r["pos"][0]), float(r["pos"][1])) for r in steady if isinstance(r.get("pos"), list)]
        heights = [float(r["h"]) for r in steady if isinstance(r.get("h"), (int, float))]
        h_mean = sum(heights) / len(heights) if heights else float("nan")
        h_errs = [abs(h - h_mean) for h in heights] if heights else []
        h_std = math.sqrt(sum(e * e for e in h_errs) / len(h_errs)) if h_errs else float("nan")
        drift_p95 = percentile(drifts, 95)
        drift_max = max(drifts) if drifts else float("nan")
        h_p95 = percentile(h_errs, 95)
        no_strike = not any(r.get("state") in ("AP_LONG_RANGE_FUNNEL", "AP_STANDOFF_ALIGN", "AP_COMMIT_STRIKE") for r in diag)

        metrics.update({
            "hover_duration_s": round(hover_dur_s, 2),
            "hover_height_mean_m": round(h_mean, 3) if math.isfinite(h_mean) else None,
            "hover_height_std_cm": round(h_std * 100.0, 2) if math.isfinite(h_std) else None,
            "hover_height_p95_err_cm": round(h_p95 * 100.0, 2) if math.isfinite(h_p95) else None,
            "hover_drift_p95_cm": round(drift_p95 * 100.0, 2) if math.isfinite(drift_p95) else None,
            "hover_drift_max_cm": round(drift_max * 100.0, 2) if math.isfinite(drift_max) else None,
        })
        add_gate("Level 1 门控生效（未进寻靶/冲撞）", no_strike and len(hover) > 0, f"hover_samples={len(hover)}")
        add_gate("稳定悬停时长 >= 20 s (目标 30 s)", hover_dur_s >= 20.0, f"{hover_dur_s:.1f} s")
        add_gate(
            "水平漂移 P95 < 15 cm",
            math.isfinite(drift_p95) and drift_p95 < 0.15,
            f"P95={drift_p95*100:.1f} cm, max={drift_max*100:.1f} cm" if math.isfinite(drift_p95) else "无样本",
        )
        add_gate(
            "高度抖动 P95 < 4 cm",
            math.isfinite(h_p95) and h_p95 < 0.04,
            f"mean={h_mean:.3f} m, std={h_std*100:.1f} cm, P95={h_p95*100:.1f} cm" if math.isfinite(h_p95) else "无样本",
        )

    elif level == 2:
        standoff = [r for r in diag if r.get("state") == "AP_STANDOFF_ALIGN"]
        no_commit = not any(r.get("state") in ("AP_COMMIT_STRIKE", "AP_TERMINAL_BALLISTIC") for r in diag)
        commit_ready_hits = sum(1 for r in standoff if r.get("reason") == "level2_commit_blocked_ready")
        # Evaluate settled standoff window: starting 0.5 s after first arrival within
        # dso + 0.25 m (up to 25 s steady window, excluding final 2 s landing/disarm
        # and low-altitude landing descent).
        t_end = int(standoff[-1]["t_ms"]) if standoff else 0
        arrived = [
            r for r in standoff
            if isinstance(r.get("tgt"), list) and len(r["tgt"]) >= 3
            and isinstance(r.get("vis"), list) and len(r["vis"]) >= 4 and r["vis"][0] > 0
            and math.hypot(float(r["tgt"][0]), float(r["tgt"][1])) <= float(r.get("dso", 0.90)) + 0.25
        ]
        if arrived:
            t_win_start = int(arrived[0]["t_ms"]) + 500
            t_win_end = min(t_win_start + 25000, t_end - 2000)
            settled = [
                r for r in standoff
                if t_win_start <= int(r.get("t_ms", 0)) <= t_win_end
                and isinstance(r.get("tgt"), list) and len(r["tgt"]) >= 3
                and isinstance(r.get("vis"), list) and len(r["vis"]) >= 4 and r["vis"][0] > 0
                and float(r.get("h", 0.0)) >= 0.60
            ]
        else:
            settled = []
        if len(settled) < 35:
            t_settle = int(standoff[0]["t_ms"]) + 1500 if standoff else 0
            settled = [r for r in standoff if int(r.get("t_ms", 0)) >= t_settle] or standoff
        # Use camera/attack-frame lateral error |vis_u * vis_r| (immune to oblique launch yaw)
        lat_errs = [
            abs(float(r["vis"][1]) * float(r["vis"][3]))
            for r in settled
            if isinstance(r.get("vis"), list) and len(r["vis"]) >= 4 and r["vis"][0] > 0 and float(r["vis"][3]) < 5.0
        ]
        if not lat_errs:
            lat_errs = [abs(float(r["tgt"][1])) for r in settled if isinstance(r.get("tgt"), list) and len(r["tgt"]) >= 3]
        z_errs = [abs(float(r["tgt"][2]) - 0.010) for r in settled if isinstance(r.get("tgt"), list) and len(r["tgt"]) >= 3]
        r_errs = [
            abs(math.hypot(float(r["tgt"][0]), float(r["tgt"][1])) - float(r.get("dso", 0.90)))
            for r in settled
            if isinstance(r.get("tgt"), list) and len(r["tgt"]) >= 3
        ]
        lat_p50 = percentile(lat_errs, 50)
        lat_p95 = percentile(lat_errs, 95)
        z_p50 = percentile(z_errs, 50)
        z_p95 = percentile(z_errs, 95)
        r_p95 = percentile(r_errs, 95)
        metrics.update({
            "standoff_samples": len(standoff),
            "settled_samples": len(settled),
            "commit_blocked_ready_ticks": commit_ready_hits,
            "lat_err_p50_cm": round(lat_p50 * 100.0, 2) if math.isfinite(lat_p50) else None,
            "lat_err_p95_cm": round(lat_p95 * 100.0, 2) if math.isfinite(lat_p95) else None,
            "z_err_p50_cm": round(z_p50 * 100.0, 2) if math.isfinite(z_p50) else None,
            "z_err_p95_cm": round(z_p95 * 100.0, 2) if math.isfinite(z_p95) else None,
            "range_err_p95_cm": round(r_p95 * 100.0, 2) if math.isfinite(r_p95) else None,
        })
        add_gate("Level 2 屏蔽 Commit 生效", no_commit and len(standoff) > 0, f"standoff_samples={len(standoff)}, settled={len(settled)}")
        add_gate(
            "横向对准误差 P95 < 6 cm (目标 < 5 cm)",
            math.isfinite(lat_p95) and lat_p95 < 0.06,
            f"P50={lat_p50*100:.1f} cm, P95={lat_p95*100:.1f} cm" if math.isfinite(lat_p95) else "无样本",
        )
        add_gate(
            "垂向齐平误差 P95 < 10 cm (稳态目标 < 5 cm)",
            math.isfinite(z_p95) and z_p95 < 0.10,
            f"P50={z_p50*100:.1f} cm, P95={z_p95*100:.1f} cm" if math.isfinite(z_p95) else "无样本",
        )
        add_gate(
            "Commit 门控已转绿（被 Level 2 拦截）",
            commit_ready_hits > 0,
            f"ready_ticks={commit_ready_hits}, range_err_P95={r_p95*100:.1f} cm" if math.isfinite(r_p95) else "无样本",
            required=False,
        )

    elif level == 3:
        commits = [t for t in transitions if t["state"] == "AP_COMMIT_STRIKE"]
        arrests = [t for t in transitions if t["state"] == "AP_IMPACT_ARREST"]
        hovers = [t for t in transitions if t["state"] == "AP_TEST_HOVER_HOLD"]
        v_imps = [float(r["v_imp"]) for r in diag if isinstance(r.get("v_imp"), (int, float)) and r["v_imp"] > 0.1]
        strike_rows = [r for r in diag if r.get("state") in ("AP_COMMIT_STRIKE", "AP_TERMINAL_BALLISTIC")]
        vf_peak = max((float(r.get("vf", 0.0)) for r in strike_rows), default=0.0)
        imp_g_peak = max((float(r.get("imp_g", 0.0)) for r in diag), default=0.0)
        fwd_g_peak = max((float(r.get("fwd_g", 0.0)) for r in diag), default=0.0)
        hits = max((int(r.get("hits", 0)) for r in diag), default=0)
        misses = max((int(r.get("miss", 0)) for r in diag), default=0)
        metrics.update({
            "commit_count": len(commits),
            "hits": hits,
            "misses": misses,
            "impact_speed_est_m_s": round(v_imps[-1], 3) if v_imps else None,
            "strike_peak_vf_m_s": round(vf_peak, 3),
            "peak_impact_g": round(imp_g_peak, 2),
            "peak_fwd_decel_g": round(fwd_g_peak, 2),
        })
        add_gate("恰好执行 1 次受控撞击", len(commits) == 1, f"commits={len(commits)}, hits={hits}, miss={misses}")
        add_gate("检测到撞击并进入改平", len(arrests) >= 1 and hits >= 1, f"imp_g={imp_g_peak:.2f} g, fwd_g={fwd_g_peak:.2f} g")
        add_gate("撞后稳退并锁入安全悬停", len(hovers) >= 1, f"hover_transitions={len(hovers)}")
        add_gate("撞击零翻机", turtles == 0, f"turtle_flips={turtles}")

    elif level == 4:
        impact_times = [t["t_s"] for t in transitions if t["state"] == "AP_IMPACT_ARREST"]
        cycles = [impact_times[i] - impact_times[i - 1] for i in range(1, len(impact_times))]
        mean_cycle = sum(cycles) / len(cycles) if cycles else float("nan")
        hits = max((int(r.get("hits", 0)) for r in diag), default=0)
        misses = max((int(r.get("miss", 0)) for r in diag), default=0)
        cap_ratio = sum(1 for r in diag if r.get("cap")) / len(diag)
        metrics.update({
            "hits": hits,
            "misses": misses,
            "mean_cycle_s": round(mean_cycle, 2) if math.isfinite(mean_cycle) else None,
            "speed_capped_ratio": round(cap_ratio, 3),
        })
        add_gate("完成 >= 3 次连续复撞", hits >= 3, f"hits={hits}, miss={misses}")
        add_gate(
            "平均复撞周期 <= 4.2 s",
            math.isfinite(mean_cycle) and mean_cycle <= 4.2,
            f"{mean_cycle:.2f} s" if math.isfinite(mean_cycle) else "撞击次数不足 2 次",
        )
        add_gate("零翻机", turtles == 0, f"turtle_flips={turtles}")

    elif level == 5:
        corridor = [r for r in diag if r.get("state") == "AP_TRANSIT_CORRIDOR"]
        max_x = max((float(r["pos"][0]) for r in diag if isinstance(r.get("pos"), list)), default=0.0)
        min_corridor_tof_m = min(
            (float(r["tof"]) * 0.001 for r in corridor if isinstance(r.get("tof"), (int, float)) and r["tof"] > 0),
            default=float("nan"),
        )
        reached_standoff = any(t["state"] == "AP_STANDOFF_ALIGN" for t in transitions)
        hits = max((int(r.get("hits", 0)) for r in diag), default=0)
        metrics.update({
            "max_forward_m": round(max_x, 2),
            "min_corridor_agl_m": round(min_corridor_tof_m, 3) if math.isfinite(min_corridor_tof_m) else None,
            "reached_standoff": reached_standoff,
            "hits": hits,
        })
        add_gate("完成跨场走廊并成功视觉交接", reached_standoff, f"max_x={max_x:.2f} m")
        add_gate("跨场后成功命中装甲", hits >= 1, f"hits={hits}")
        add_gate(
            "走廊飞行净空 >= 0.35 m",
            not math.isfinite(min_corridor_tof_m) or min_corridor_tof_m >= 0.35,
            f"min_agl={min_corridor_tof_m:.2f} m" if math.isfinite(min_corridor_tof_m) else "无走廊样本",
        )
        add_gate("零翻机", turtles == 0, f"turtle_flips={turtles}")

    required_ok = all(g["passed"] for g in gates if g["required"])
    return {
        "level": level,
        "level_name": LEVEL_META[level]["name"],
        "ok": required_ok,
        "metrics": metrics,
        "gates": gates,
    }


def cmd_analyze(args: argparse.Namespace) -> int:
    PHASE4_LOG_DIR.mkdir(parents=True, exist_ok=True)
    ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    if args.log:
        log_path = Path(args.log)
    else:
        log_path = PHASE4_LOG_DIR / f"level{args.level}_{ts}.jsonl"
        ssh = ssh_connect(args.host, args.user, args.password)
        try:
            board_info = fetch_board_status(ssh)
            remote_log = resolve_remote_flight_log(ssh, board_info["status"])
            sftp = ssh.open_sftp()
            try:
                # Merge rotated .1 (older) + active log (newer) so no session is ever truncated
                part_prev = PHASE4_LOG_DIR / f".tmp_prev_{ts}.jsonl"
                part_cur = PHASE4_LOG_DIR / f".tmp_cur_{ts}.jsonl"
                merged_parts: list[Path] = []
                try:
                    sftp.get(f"{remote_log}.1", str(part_prev))
                    if part_prev.stat().st_size > 0:
                        merged_parts.append(part_prev)
                except Exception:
                    pass
                sftp.get(remote_log, str(part_cur))
                merged_parts.append(part_cur)
                with log_path.open("wb") as out_fh:
                    for part in merged_parts:
                        out_fh.write(part.read_bytes())
                for part in (part_prev, part_cur):
                    try:
                        part.unlink()
                    except FileNotFoundError:
                        pass

                # If RV1103 rebooted on USB reconnect, policy_supervisor archived the flight
                # into /mnt/sdcard/drone-logs/flight-XXXX.jsonl; auto-pick latest archived log!
                cur_recs = load_jsonl(log_path)
                cur_active = [r for r in cur_recs if r.get("event") == "mission_diag" and r.get("state") != "AP_IDLE"]
                if len(cur_active) < 10 and remote_log.startswith("/mnt/sdcard/drone-logs/"):
                    sd_dir = "/mnt/sdcard/drone-logs"
                    try:
                        arch = sorted(
                            [
                                e
                                for e in sftp.listdir_attr(sd_dir)
                                if e.filename.startswith("flight-")
                                and not e.filename.startswith("flight-prep-")
                                and e.filename.endswith(".jsonl")
                                and e.st_size > 4096
                            ],
                            key=lambda e: e.filename,
                        )
                        if arch:
                            latest_arch = f"{sd_dir}/{arch[-1].filename}"
                            sftp.get(latest_arch, str(log_path))
                            remote_log = latest_arch
                    except Exception:
                        pass
                try:
                    hold_dst = PHASE4_LOG_DIR / f"level{args.level}_{ts}_hold.jsonl"
                    sftp.get(REMOTE_HOLD_LOG, str(hold_dst))
                except Exception:
                    pass
            finally:
                sftp.close()
        finally:
            ssh.close()
        print(f"已从 RV1103 ({remote_log}) 拉取日志 -> {log_path}")

    records = load_jsonl(log_path)
    report = analyze_records(records, args.level, all_sessions=args.all_sessions)
    report["log_path"] = str(log_path)

    out_path = Path(args.out) if args.out else log_path.with_suffix(".report.json")
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print(f"\n=== Phase 4 验收报告: {LEVEL_META[args.level]['name']} ===")
    if report.get("error"):
        print(f"[FAIL] {report['error']}")
        return 1
    m = report["metrics"]
    print(
        f"样本={m['samples']} | 时长={m['duration_s']:.1f} s | 光流有效率={m['flow_ok_ratio']*100:.1f}%"
        f" | 最低压={m['battery_min_v']} V | k_hat={m['k_hat_final']}"
    )
    tl = " -> ".join(f"{t['t_s']:.1f}s:{t['state']}" for t in m["transitions"][:14])
    print(f"状态轨迹: {tl}")
    if args.level == 3:
        print(
            f"撞击测速记录: v_imp={m.get('impact_speed_est_m_s')} m/s"
            f" | peak_vf={m.get('strike_peak_vf_m_s')} m/s"
            f" | imp_g={m.get('peak_impact_g')} g | fwd_g={m.get('peak_fwd_decel_g')} g"
        )
    print("\n--- 门禁判定 ---")
    for g in report["gates"]:
        tag = "PASS" if g["passed"] else ("FAIL" if g["required"] else "INFO")
        print(f"  [{tag}] {g['name']}: {g['detail']}")

    verdict = "PASS（可解锁下一级）" if report["ok"] else "FAIL（请按上述项复查后再试）"
    print(f"\n总结论: {verdict}\n报告文件: {out_path}")
    return 0 if report["ok"] else 1


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Phase 4 progressive flight test CLI & analyzer")
    p.add_argument("--host", default=os.environ.get("DRONE_BOARD_HOST", DEFAULT_HOST))
    p.add_argument("--user", default=os.environ.get("DRONE_BOARD_USER", DEFAULT_USER))
    p.add_argument("--password", default=os.environ.get("DRONE_BOARD_PASS", DEFAULT_PASS))
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status", help="Inspect live RV1103 preflight telemetry & gate readiness")

    prep = sub.add_parser("prepare", help="Stage safe board runtime_params for Phase 4 Level 1-5")
    prep.add_argument("--level", type=int, choices=[1, 2, 3, 4, 5], required=True)
    prep.add_argument("--speed", type=float, default=None, help="strike_speed_m_s (1.0..3.2 m/s)")
    prep.add_argument("--cruise-speed", type=float, default=None, help="cruise_speed_m_s (1.2..3.5 m/s)")
    prep.add_argument("--hover-alt", type=float, default=None, help="Level 1 hover height AGL (m, default 0.80)")
    prep.add_argument("--aim-alt", type=float, default=None, help="Armor aim altitude (m, default 1.06)")
    prep.add_argument("--profile", choices=["local_floor", "same_side_pad1", "cross_arena_pad2", "cross_arena_20m"], default=None)
    prep.add_argument("--color", choices=["red", "blue"], default=None)
    prep.add_argument("--waypoints", default=None, help='Optional custom waypoints "x,y,z,tol;..."')
    prep.add_argument("--keep-log", action="store_true", help="Do not clear /userdata/drone-flight.jsonl before test")

    ana = sub.add_parser("analyze", help="Pull flight log from RV1103 (or local file) & grade Level 1-5 gates")
    ana.add_argument("--level", type=int, choices=[1, 2, 3, 4, 5], required=True)
    ana.add_argument("--log", default=None, help="Analyze local JSONL file instead of pulling from RV1103")
    ana.add_argument("--out", default=None, help="Output JSON report path")
    ana.add_argument("--all-sessions", action="store_true", help="Analyze all sessions instead of only the latest")
    return p


def main() -> int:
    args = build_parser().parse_args()
    if args.cmd == "status":
        return cmd_status(args)
    if args.cmd == "prepare":
        return cmd_prepare(args)
    if args.cmd == "analyze":
        return cmd_analyze(args)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
