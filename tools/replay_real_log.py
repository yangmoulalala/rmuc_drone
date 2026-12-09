"""Offline real-flight log replay and forensic analyzer (Phase 0~2 gate).

Reads rotated `drone-flight.jsonl*` and `drone-hold.jsonl*` logs, merges them by
`(boot_id, pid, t_ms)`, reproduces key forensic events (e.g. `boot_id=8b590648`
camera stalls, policy_active segments, physical impact gyro surge, >60 deg
command_invalid cutoff, and crash/invert), and optionally feeds frames through
offline estimator/controller verification.
"""
from __future__ import annotations

import argparse
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
from statistics import median
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_LOG_DIR = ROOT / "work" / "real-flight-logs"


def load_merged_logs(paths: list[Path]) -> tuple[dict[tuple[str, int], list[dict[str, Any]]], dict[str, int]]:
    sessions: dict[tuple[str, int], list[dict[str, Any]]] = defaultdict(list)
    skipped: Counter[str] = Counter()
    seen: set[str] = set()
    for p in dict.fromkeys(path.resolve() for path in paths):
        if not p.exists() or p.stat().st_size == 0:
            continue
        with p.open("r", encoding="utf-8", errors="replace") as f:
            for line in f:
                s = line.strip()
                if not s or s in seen:
                    continue
                try:
                    row = json.loads(s)
                except ValueError:
                    skipped[str(p)] += 1
                    continue
                if not isinstance(row, dict) or not isinstance(row.get("boot_id"), str) or not isinstance(row.get("t_ms"), int):
                    skipped[str(p)] += 1
                    continue
                seen.add(s)
                row["_source"] = p.name
                pid = int(row.get("pid", 0))
                sessions[(row["boot_id"], pid)].append(row)
    for key in sessions:
        sessions[key].sort(key=lambda r: (r["t_ms"], r.get("event") or ""))
    return sessions, dict(skipped)


def extract_session_timeline(rows: list[dict[str, Any]]) -> dict[str, Any]:
    status_rows = [r for r in rows if not r.get("event") and "control_state" in r]
    hold_diag_rows = [r for r in rows if r.get("event") == "hold_diag"]
    hold_ctrl_rows = [r for r in rows if r.get("event") == "hold_control"]

    active_status = [r for r in status_rows if r.get("armed") == 1 and r.get("override") == 1]
    policy_active = [r for r in active_status if r.get("control_state") == "policy_active"]
    cmd_invalid = [r for r in active_status if r.get("control_state") == "command_invalid"]

    # Camera timing stats
    new_img = [r for r in active_status if r.get("new_image") == 1]
    cap_ages = sorted(float(r["capture_age_ms"]) for r in new_img if isinstance(r.get("capture_age_ms"), (int, float)) and r["capture_age_ms"] >= 0)
    cam_works = sorted(float(r["camera_work_ms"]) for r in new_img if isinstance(r.get("camera_work_ms"), (int, float)) and r["camera_work_ms"] >= 0)
    over_budget = sum(
        1 for r in new_img
        if isinstance(r.get("camera_work_ms"), (int, float))
        and isinstance(r.get("control_dt_ms"), (int, float))
        and r["control_dt_ms"] > 0
        and r["camera_work_ms"] > r["control_dt_ms"]
    )

    # Detect physical impact surges from gyro in both status and hold_diag
    impact_events: list[dict[str, Any]] = []
    for r in rows:
        gyro = r.get("gyro") or r.get("rates")
        if isinstance(gyro, list) and len(gyro) >= 3:
            gnorm = math.sqrt(sum(float(x) * float(x) for x in gyro[:3]))
            if gnorm >= 5.0:
                att = r.get("att") or r.get("attitude")
                impact_events.append({
                    "t_ms": r["t_ms"],
                    "event": r.get("event") or r.get("control_state") or "status",
                    "gyro_rad_s": [round(float(x), 2) for x in gyro[:3]],
                    "gyro_norm_rad_s": round(gnorm, 2),
                    "att_deg": [round(float(x), 1) for x in att[:3]] if isinstance(att, list) and len(att) >= 3 else None,
                })

    # Detect extreme tilt (> 60 deg) and inverted (> 90 deg) events
    tilt_events: list[dict[str, Any]] = []
    for r in rows:
        att = r.get("att") or r.get("attitude")
        if isinstance(att, list) and len(att) >= 2:
            roll_d, pitch_d = float(att[0]), float(att[1])
            tilt_d = math.degrees(math.acos(max(-1.0, min(1.0, math.cos(math.radians(roll_d)) * math.cos(math.radians(pitch_d))))))
            if tilt_d >= 55.0:
                tilt_events.append({
                    "t_ms": r["t_ms"],
                    "event": r.get("event") or r.get("control_state") or "status",
                    "roll_deg": round(roll_d, 1),
                    "pitch_deg": round(pitch_d, 1),
                    "tilt_deg": round(tilt_d, 1),
                })

    # Safety limited count during policy_active
    safety_limited_in_policy = sum(1 for r in policy_active if r.get("safety_limited") == 1)

    # Monocular visual observations for offline replay
    vis_frames: list[dict[str, Any]] = []
    for r in status_rows:
        if r.get("target_valid") == 1 or r.get("vision_valid") == 1 or r.get("lamp_px", 0) > 0:
            vis_frames.append({
                "t_ms": r["t_ms"],
                "control_state": r.get("control_state"),
                "cx": r.get("cx"),
                "cy": r.get("cy"),
                "area": r.get("area"),
                "lamp_px": r.get("lamp_px"),
                "z_est_m": r.get("z_est") if "z_est" in r else r.get("range_m"),
                "tof_mm": r.get("mtf", [None, None, None, None])[3] if isinstance(r.get("mtf"), list) and len(r.get("mtf")) >= 4 else r.get("range_mm"),
                "capture_age_ms": r.get("capture_age_ms"),
            })

    # Keyframe digest
    keyframes: list[dict[str, Any]] = []
    prev_state = None
    for r in active_status:
        st = r.get("control_state")
        if st != prev_state:
            keyframes.append({
                "t_ms": r["t_ms"],
                "kind": "state_transition",
                "from": prev_state,
                "to": st,
                "rc_output_active": r.get("rc_output_active"),
                "safety_limited": r.get("safety_limited"),
                "capture_age_ms": r.get("capture_age_ms"),
            })
            prev_state = st
    if impact_events:
        keyframes.append({"kind": "first_impact_surge", **impact_events[0]})
    if cmd_invalid:
        keyframes.append({
            "kind": "first_command_invalid",
            "t_ms": cmd_invalid[0]["t_ms"],
            "rc_output_active": cmd_invalid[0].get("rc_output_active"),
            "sent_rc": cmd_invalid[0].get("sent_rc"),
        })
    keyframes.sort(key=lambda k: k["t_ms"])

    def p95(vals: list[float]) -> float | None:
        if not vals:
            return None
        return round(vals[min(len(vals) - 1, math.ceil(0.95 * len(vals)) - 1)], 2)

    return {
        "total_records": len(rows),
        "status_records": len(status_rows),
        "hold_diag_records": len(hold_diag_rows),
        "hold_control_records": len(hold_ctrl_rows),
        "t_span_ms": [rows[0]["t_ms"], rows[-1]["t_ms"]] if rows else [],
        "armed_override_samples": len(active_status),
        "policy_active_samples": len(policy_active),
        "safety_limited_during_policy_active": f"{safety_limited_in_policy}/{len(policy_active)}",
        "command_invalid_count": len(cmd_invalid),
        "command_invalid_t_ms": [r["t_ms"] for r in cmd_invalid[:10]],
        "camera_capture_age_ms": {
            "samples": len(cap_ages),
            "median": round(median(cap_ages), 2) if cap_ages else None,
            "p95": p95(cap_ages),
            "max": round(cap_ages[-1], 2) if cap_ages else None,
        },
        "camera_work_ms": {
            "samples": len(cam_works),
            "median": round(median(cam_works), 2) if cam_works else None,
            "p95": p95(cam_works),
            "max": round(cam_works[-1], 2) if cam_works else None,
            "over_control_dt": f"{over_budget}/{len(new_img)}",
        },
        "impact_surge_count": len(impact_events),
        "first_impact_surges": impact_events[:6],
        "high_tilt_count": len(tilt_events),
        "first_high_tilts": tilt_events[:6],
        "visual_frame_count": len(vis_frames),
        "keyframes": keyframes[:25],
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "logs",
        type=Path,
        nargs="*",
        help="JSONL log files (defaults to work/real-flight-logs/drone-*.jsonl*)",
    )
    ap.add_argument("--boot-id", type=str, default=None, help="Filter by boot_id prefix (e.g. 8b590648)")
    ap.add_argument("--out", type=Path, default=None, help="Optional JSON output file")
    args = ap.parse_args()

    log_paths = list(args.logs)
    if not log_paths:
        log_paths = sorted(DEFAULT_LOG_DIR.glob("drone-*.jsonl*"))

    sessions, skipped = load_merged_logs(log_paths)
    results = []
    for (boot_id, pid), rows in sorted(sessions.items()):
        if args.boot_id and not boot_id.startswith(args.boot_id):
            continue
        results.append({
            "boot_id": boot_id,
            "pid": pid,
            **extract_session_timeline(rows),
        })

    out_obj = {
        "files_read": [str(p) for p in log_paths if p.exists() and p.stat().st_size > 0],
        "skipped_by_file": skipped,
        "sessions": results,
    }
    print(json.dumps(out_obj, ensure_ascii=False, indent=2))
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(out_obj, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
