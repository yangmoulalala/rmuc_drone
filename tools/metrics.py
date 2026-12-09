"""Summarize camera and RC telemetry from saved flight JSONL logs."""

import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
from statistics import median


def read_logs(paths):
    sessions = defaultdict(list)
    skipped = Counter()
    seen = set()
    for path in dict.fromkeys(path.resolve() for path in paths):
        with path.open(encoding="utf-8", errors="replace") as stream:
            for line in stream:
                if not line.strip():
                    continue
                try:
                    row = json.loads(line)
                except ValueError:
                    skipped[str(path)] += 1
                    continue
                if not (
                    isinstance(row, dict)
                    and isinstance(row.get("boot_id"), str)
                    and type(row.get("pid")) is int
                    and type(row.get("t_ms")) is int
                    and (row.get("event") is None or isinstance(row["event"], str))
                ):
                    skipped[str(path)] += 1
                    continue
                if line.strip() in seen:
                    continue
                seen.add(line.strip())
                sessions[row["boot_id"], row["pid"]].append(row)
    return sessions, skipped


def nonnegative(value):
    return (type(value) is int and value >= 0) or (
        type(value) is float and math.isfinite(value) and value >= 0
    )


def timing_summary(values):
    if not values:
        return {"samples": 0}
    ordered = sorted(values)
    return {
        "samples": len(ordered),
        "median_ms": median(ordered),
        "p95_ms": ordered[math.ceil(0.95 * len(ordered)) - 1],
        "max_ms": ordered[-1],
    }


def rc_gaps(rows):
    """Record consecutive inactive samples following an observed transmission."""
    gaps = []
    gap = None
    for row in rows:
        tx = row.get("rc_tx_us")
        active_session = row.get("armed") == 1 and row.get("override") == 1
        if not active_session or type(tx) is not int or tx <= 0:
            gap = None
            continue
        if gap is not None and tx != gap["last_tx_us"]:
            delta = tx - gap["last_tx_us"]
            if delta > 0:
                gap["next_observed_tx_delta_ms"] = delta / 1000
            gap = None
        if row.get("rc_output_active") != 0:
            gap = None
            continue
        if gap is None:
            gap = {
                "first_inactive_ms": row["t_ms"],
                "last_tx_us": tx,
                "first_control_state": row.get("control_state"),
                "inactive_samples": 0,
            }
            gaps.append(gap)
        gap["last_inactive_ms"] = row["t_ms"]
        gap["inactive_samples"] += 1
    return gaps


def summarize(rows):
    rows.sort(key=lambda row: row["t_ms"])
    status = [row for row in rows if "control_state" in row and not row.get("event")]
    active = [row for row in status if row.get("armed") == 1 and row.get("override") == 1]
    frames = [row for row in active if row.get("new_image") == 1]
    camera_age = [row["capture_age_ms"] for row in frames if nonnegative(row.get("capture_age_ms"))]
    work_and_period = [
        (row["camera_work_ms"], row["control_dt_ms"])
        for row in frames
        if nonnegative(row.get("camera_work_ms"))
        and nonnegative(row.get("control_dt_ms"))
        and row["control_dt_ms"] > 0
    ]
    return {
        "records_by_event": dict(Counter(row.get("event") or "status" for row in rows)),
        "armed_override_samples": len(active),
        "capture_age": timing_summary(camera_age),
        "camera_work": timing_summary([work for work, _ in work_and_period]),
        "camera_work_over_observed_control_period": {
            "count": sum(work > period for work, period in work_and_period),
            "samples": len(work_and_period),
        },
        "command_invalid_t_ms": [
            row["t_ms"] for row in active if row["control_state"] == "command_invalid"
        ],
        "first_rc_release_latched_t_ms": next(
            (row["t_ms"] for row in active if row.get("rc_release_latched") == 1), None
        ),
        "observed_rc_pauses": rc_gaps(status),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="+", help="explicit JSONL paths, including any rotated logs")
    args = parser.parse_args()
    try:
        sessions, skipped = read_logs(args.logs)
    except OSError as exc:
        parser.exit(1, f"{exc}\n")
    if not sessions:
        parser.exit(1, f"No usable flight records (skipped {sum(skipped.values())}).\n")
    print(json.dumps({
        "skipped_records_by_file": dict(skipped),
        "sessions": [
            {"boot_id": boot_id, "pid": pid, **summarize(rows)}
            for (boot_id, pid), rows in sorted(sessions.items())
        ],
    }, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
