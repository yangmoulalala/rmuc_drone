"""Multi-seed 4-scenario 3D closed-loop evaluation suite (Phase 0~3 gate).

Runs N seeds x 4 scenarios (default: 20 seeds x 4 = 80 episodes):
  1. 3m_frontal      : midrange_base_plus_x_3m (14 s)
  2. 3m_oblique      : midrange_base_plus_x_3m with +-1.0 m lateral & +-25 deg yaw offset (15 s)
  3. 12.5m_pad2      : cross_arena_pad2_to_base_plus_x (22 s)
  4. 20m_cross_arena : cross_arena_20m_to_base_plus_x (28 s)

Outputs structured JSON metrics including armor hit rates (with 95% Wilson CI),
effective hits/min, miss breakdown (low/high/side/non_front/no_reach), flip rate,
impact speed error vs target strike_speed_m_s, and re-strike cycle time.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import json
import math
import os
import statistics
import time
from pathlib import Path
from typing import Any

import numpy as np

from sim.drone_profile import DEFAULT_PROFILE_PATH
from sim.rmuc2027_sim import RMUC2027Session, RMUC2027SimConfig, RMUC2027World

ROOT = Path(__file__).resolve().parents[1]


def wilson_ci_95(successes: int, total: int) -> tuple[float, float]:
    if total <= 0:
        return (0.0, 0.0)
    z = 1.959963984540054
    p = successes / total
    denom = 1.0 + z * z / total
    center = (p + z * z / (2.0 * total)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * total)) / total)) / denom
    return (round(max(0.0, center - half), 4), round(min(1.0, center + half), 4))


def percentile(values: list[float], q: float) -> float | None:
    if not values:
        return None
    arr = sorted(values)
    idx = min(len(arr) - 1, max(0, int(math.ceil((q / 100.0) * len(arr))) - 1))
    return round(float(arr[idx]), 4)


def make_scenario_cfg(
    scenario: str,
    seed: int,
    control_mode: str,
    strike_speed_m_s: float,
    cruise_speed_m_s: float,
    use_s55_in_mission: bool,
    distractors: bool,
    profile_path: Path,
    disable_mtf_flow: bool = False,
    disable_mtf_tof: bool = False,
    enable_green_beacon: bool = True,
    restrike_style: str = "conservative",
) -> tuple[RMUC2027SimConfig, float]:
    rng = np.random.default_rng(seed * 7919 + 17)
    base_kwargs: dict[str, Any] = dict(
        control_mode=control_mode,
        use_s55_in_mission=use_s55_in_mission,
        add_vertical_boards=True,
        seed=seed,
        seed_locked=True,
        enable_distractor_lights=distractors,
        profile_path=profile_path,
        randomize=True,
        approach_speed_m_s=strike_speed_m_s,
    )
    if hasattr(RMUC2027SimConfig, "disable_mtf_flow"):
        base_kwargs["disable_mtf_flow"] = disable_mtf_flow
    if hasattr(RMUC2027SimConfig, "disable_mtf_tof"):
        base_kwargs["disable_mtf_tof"] = disable_mtf_tof
    if hasattr(RMUC2027SimConfig, "enable_green_beacon"):
        base_kwargs["enable_green_beacon"] = enable_green_beacon
    if hasattr(RMUC2027SimConfig, "strike_speed_m_s"):
        base_kwargs["strike_speed_m_s"] = strike_speed_m_s
    if hasattr(RMUC2027SimConfig, "cruise_speed_m_s"):
        base_kwargs["cruise_speed_m_s"] = cruise_speed_m_s
    if hasattr(RMUC2027SimConfig, "restrike_style"):
        base_kwargs["restrike_style"] = restrike_style

    if scenario == "3m_frontal":
        cfg = RMUC2027SimConfig(preset="midrange_base_plus_x_3m", **base_kwargs)
        return cfg, 14.0
    elif scenario == "3m_oblique":
        sign = -1.0 if rng.random() < 0.5 else 1.0
        dy = sign * float(rng.uniform(0.75, 1.05))
        # Yaw offset up to +-25 deg from facing target
        base_yaw = -math.degrees(math.atan2(-dy, 2.8))
        yaw_off = float(rng.uniform(-25.0, 25.0))
        cfg = RMUC2027SimConfig(
            preset="midrange_base_plus_x_3m",
            spawn_pos=(8.6584, dy, 0.033),
            spawn_euler_deg=(0.0, 0.0, (base_yaw + yaw_off) % 360.0),
            **base_kwargs,
        )
        return cfg, 15.0
    elif scenario == "12.5m_pad2":
        cfg = RMUC2027SimConfig(preset="cross_arena_pad2_to_base_plus_x", **base_kwargs)
        return cfg, 22.0
    elif scenario == "20m_cross_arena":
        cfg = RMUC2027SimConfig(preset="cross_arena_20m_to_base_plus_x", **base_kwargs)
        return cfg, 28.0
    else:
        raise ValueError(f"Unknown scenario: {scenario}")


def summarize_episodes(episodes: list[dict[str, Any]], target_strike_speed: float) -> dict[str, Any]:
    n = len(episodes)
    if n == 0:
        return {"episodes": 0}
    ep_with_hit = sum(1 for e in episodes if e["armor_hits"] > 0)
    total_hits = sum(e["armor_hits"] for e in episodes)
    total_misses = sum(e["base_misses"] for e in episodes)
    total_impacts = total_hits + total_misses
    total_sim_s = sum(e["duration_s"] for e in episodes)
    flip_eps = sum(1 for e in episodes if e["flipped_or_turtled"])
    no_reach_eps = sum(1 for e in episodes if e["min_dist_to_target_m"] > 3.5)

    miss_low = 0
    miss_high = 0
    miss_side = 0
    miss_non_front = 0
    all_hit_speeds: list[float] = []
    all_cycles: list[float] = []
    all_abs_dy: list[float] = []
    all_abs_dz: list[float] = []

    for e in episodes:
        hits = e["all_base_hits"]
        for h in hits:
            all_hit_speeds.append(float(h.get("normal_speed_m_s", h.get("speed_m_s", 0.0))))
            off = h.get("armor_offset_m", [0.0, 0.0, 0.0])
            all_abs_dy.append(abs(float(off[1])))
            all_abs_dz.append(abs(float(off[2])))
        for i in range(1, len(hits)):
            dt = float(hits[i]["t_s"]) - float(hits[i - 1]["t_s"])
            if dt > 0.2:
                all_cycles.append(dt)
        for m in e["all_base_miss_hits"]:
            tag = str(m.get("miss_reason", ""))
            if "偏下" in tag:
                miss_low += 1
            if "偏上" in tag:
                miss_high += 1
            if "偏侧" in tag:
                miss_side += 1
            if "非正面" in tag:
                miss_non_front += 1
            off = m.get("armor_offset_m", [0.0, 0.0, 0.0])
            all_abs_dy.append(abs(float(off[1])))
            all_abs_dz.append(abs(float(off[2])))

    spd_mean = round(statistics.mean(all_hit_speeds), 3) if all_hit_speeds else None
    spd_err = round(spd_mean - target_strike_speed, 3) if spd_mean is not None else None
    ci_ep = wilson_ci_95(ep_with_hit, n)
    ci_imp = wilson_ci_95(total_hits, total_impacts)

    return {
        "episodes": n,
        "episodes_with_armor_hit": ep_with_hit,
        "episode_hit_rate": round(ep_with_hit / n, 4),
        "episode_hit_rate_ci95": list(ci_ep),
        "total_armor_hits": total_hits,
        "total_base_misses": total_misses,
        "impact_armor_hit_rate": round(total_hits / total_impacts, 4) if total_impacts > 0 else 0.0,
        "impact_armor_hit_rate_ci95": list(ci_imp),
        "hits_per_min": round(total_hits / max(1e-6, total_sim_s / 60.0), 2),
        "miss_breakdown": {
            "low_count": miss_low,
            "low_ratio_of_impacts": round(miss_low / total_impacts, 4) if total_impacts > 0 else 0.0,
            "high_count": miss_high,
            "side_count": miss_side,
            "non_front_count": miss_non_front,
            "no_reach_episodes": no_reach_eps,
        },
        "flip_rate": round(flip_eps / n, 4),
        "impact_speed_mean_m_s": spd_mean,
        "impact_speed_err_m_s": spd_err,
        "cycle_time_mean_s": round(statistics.mean(all_cycles), 3) if all_cycles else None,
        "cycle_time_median_s": round(statistics.median(all_cycles), 3) if all_cycles else None,
        "abs_dy_p95_m": percentile(all_abs_dy, 95.0),
        "abs_dz_p95_m": percentile(all_abs_dz, 95.0),
    }


def _eval_worker_chunk(task: dict[str, Any]) -> list[dict[str, Any]]:
    os.environ.setdefault("DISPLAY", ":0")
    os.environ.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")
    world = RMUC2027World(
        profile_path=Path(task["profile_path"]),
        enable_gpu_camera=True,
        add_vertical_boards=True,
    )
    results: list[dict[str, Any]] = []
    try:
        for sc, seed in task["items"]:
            cfg, dur_s = make_scenario_cfg(
                sc, seed, task["control_mode"], task["strike_speed_m_s"], task["cruise_speed_m_s"],
                task["use_s55_in_mission"], task["distractors"], Path(task["profile_path"]),
                disable_mtf_flow=task["disable_mtf_flow"],
                disable_mtf_tof=task["disable_mtf_tof"],
                enable_green_beacon=task["enable_green_beacon"],
                restrike_style=task["restrike_style"],
            )
            sess = RMUC2027Session(world, cfg)
            min_dist = 999.0
            inverted_any = False
            try:
                n_steps = int(round(dur_s / sess.dt_ctrl))
                for _ in range(n_steps):
                    sess.step()
                    d_now = float(np.linalg.norm(sess.p - sess.target_armor_center))
                    if d_now < min_dist:
                        min_dist = d_now
                    if sess.fc_crashflip:
                        inverted_any = True
                    st_cur = sess.last_out.state_name.decode("utf-8", errors="ignore")
                    if st_cur in ("AP_LANDED_DONE", "AP_FAULT_DISARM", "MISSION_LANDED_DONE", "MISSION_FAULT_DISARM"):
                        break
                snap = sess.telemetry_snapshot()
                ep = {
                    "scenario": sc,
                    "seed": int(sess.resolved_seed),
                    "duration_s": round(sess.t_s, 2),
                    "final_state": snap["state"],
                    "final_pos": snap["pos"],
                    "min_dist_to_target_m": round(min_dist, 3),
                    "armor_hits": int(snap["armor_hits_count"]),
                    "base_misses": int(snap["base_miss_hits_count"]),
                    "first_hit_s": snap["first_hit_s"],
                    "max_consecutive_hits": int(snap["max_consecutive_hits"]),
                    "turtle_flips": int(snap["turtle_flips"]),
                    "flipped_or_turtled": bool(inverted_any or snap["turtle_flips"] > 0),
                    "hardware": snap["hardware"],
                    "all_base_hits": list(sess.base_hits),
                    "all_base_miss_hits": list(sess.base_miss_hits),
                }
                results.append(ep)
                if not task["quiet"]:
                    print(
                        f"[{sc:15s} seed={seed}] "
                        f"hits={ep['armor_hits']} miss={ep['base_misses']} "
                        f"min_d={ep['min_dist_to_target_m']:5.2f}m "
                        f"flip={int(ep['flipped_or_turtled'])} state={ep['final_state']}",
                        flush=True,
                    )
            finally:
                sess.close()
    finally:
        world.close()
    return results


def run_eval_suite(
    seeds: list[int],
    scenarios: list[str],
    control_mode: str = "mission",
    strike_speed_m_s: float = 2.0,
    cruise_speed_m_s: float = 2.6,
    use_s55_in_mission: bool = False,
    distractors: bool = True,
    profile_path: Path = DEFAULT_PROFILE_PATH,
    workers: int = 1,
    quiet: bool = False,
    disable_mtf_flow: bool = False,
    disable_mtf_tof: bool = False,
    enable_green_beacon: bool = True,
    restrike_style: str = "conservative",
) -> dict[str, Any]:
    t_all = time.time()
    hw_sha = hashlib.sha256((ROOT / "cfg" / "hardware-current.json").read_bytes()).hexdigest()[:12]
    items = [(sc, seed) for sc in scenarios for seed in seeds]
    workers = max(1, min(int(workers), len(items)))
    all_episodes: list[dict[str, Any]] = []

    if workers == 1:
        all_episodes = _eval_worker_chunk({
            "items": items,
            "control_mode": control_mode,
            "strike_speed_m_s": strike_speed_m_s,
            "cruise_speed_m_s": cruise_speed_m_s,
            "use_s55_in_mission": use_s55_in_mission,
            "distractors": distractors,
            "profile_path": str(profile_path),
            "quiet": quiet,
            "disable_mtf_flow": disable_mtf_flow,
            "disable_mtf_tof": disable_mtf_tof,
            "enable_green_beacon": enable_green_beacon,
            "restrike_style": restrike_style,
        })
    else:
        chunks: list[list[tuple[str, int]]] = [[] for _ in range(workers)]
        for i, it in enumerate(items):
            chunks[i % workers].append(it)
        tasks = [{
            "items": ch,
            "control_mode": control_mode,
            "strike_speed_m_s": strike_speed_m_s,
            "cruise_speed_m_s": cruise_speed_m_s,
            "use_s55_in_mission": use_s55_in_mission,
            "distractors": distractors,
            "profile_path": str(profile_path),
            "quiet": quiet,
            "disable_mtf_flow": disable_mtf_flow,
            "disable_mtf_tof": disable_mtf_tof,
            "enable_green_beacon": enable_green_beacon,
            "restrike_style": restrike_style,
        } for ch in chunks if ch]
        import multiprocessing as mp
        ctx = mp.get_context("spawn")
        with concurrent.futures.ProcessPoolExecutor(max_workers=len(tasks), mp_context=ctx) as ex:
            for part in ex.map(_eval_worker_chunk, tasks):
                all_episodes.extend(part)

    by_scenario: dict[str, list[dict[str, Any]]] = {sc: [] for sc in scenarios}
    for ep in all_episodes:
        by_scenario[ep["scenario"]].append(ep)

    report = {
        "meta": {
            "cfg_sha": hw_sha,
            "control_mode": control_mode,
            "use_s55_in_mission": use_s55_in_mission,
            "strike_speed_m_s": strike_speed_m_s,
            "cruise_speed_m_s": cruise_speed_m_s,
            "distractors": distractors,
            "disable_mtf_flow": disable_mtf_flow,
            "disable_mtf_tof": disable_mtf_tof,
            "enable_green_beacon": enable_green_beacon,
            "restrike_style": restrike_style,
            "eval_seeds": len(seeds),
            "seeds": seeds,
            "scenarios": scenarios,
            "total_episodes": len(all_episodes),
            "wall_s": round(time.time() - t_all, 1),
        },
        "overall": summarize_episodes(all_episodes, strike_speed_m_s),
        "by_scenario": {sc: summarize_episodes(eps, strike_speed_m_s) for sc, eps in by_scenario.items()},
        "episodes": all_episodes,
    }
    return report


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seeds", type=int, default=20, help="Number of random seeds per scenario (default 20 -> 80 episodes)")
    ap.add_argument("--seed-start", type=int, default=100, help="First seed integer")
    ap.add_argument(
        "--scenarios",
        type=str,
        default="3m_frontal,3m_oblique,12.5m_pad2,20m_cross_arena",
        help="Comma-separated scenario names",
    )
    ap.add_argument("--mode", type=str, default="mission", choices=["mission", "s55_hold", "autopilot"])
    ap.add_argument("--strike-speed", type=float, default=2.0, help="Target strike speed (m/s)")
    ap.add_argument("--cruise-speed", type=float, default=2.6, help="Cross-arena cruise speed (m/s)")
    ap.add_argument("--use-s55", action="store_true", help="Enable s55 approach inside legacy mission mode")
    ap.add_argument("--no-distractors", action="store_true", help="Disable ground distractor red/blue armor boards")
    ap.add_argument("--no-flow", action="store_true", help="Fault test: disable MTF02P optical flow")
    ap.add_argument("--no-tof", action="store_true", help="Fault test: disable MTF02P ToF rangefinder")
    ap.add_argument("--no-green", action="store_true", help="Ablation: disable Base green guide beacon")
    ap.add_argument("--restrike-style", type=str, default="conservative", choices=["conservative", "pendulum"], help="Post-impact turnaround style")
    ap.add_argument("--profile", type=Path, default=DEFAULT_PROFILE_PATH)
    ap.add_argument("--workers", type=int, default=4, help="Parallel worker processes (default 4)")
    ap.add_argument("--out", type=Path, default=None, help="Output JSON report path")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    seeds = list(range(args.seed_start, args.seed_start + args.seeds))
    scenarios = [s.strip() for s in args.scenarios.split(",") if s.strip()]
    report = run_eval_suite(
        seeds=seeds,
        scenarios=scenarios,
        control_mode=args.mode,
        strike_speed_m_s=args.strike_speed,
        cruise_speed_m_s=args.cruise_speed,
        use_s55_in_mission=args.use_s55,
        distractors=not args.no_distractors,
        profile_path=args.profile,
        workers=args.workers,
        quiet=args.quiet,
        disable_mtf_flow=args.no_flow,
        disable_mtf_tof=args.no_tof,
        enable_green_beacon=not args.no_green,
        restrike_style=args.restrike_style,
    )
    compact = {k: v for k, v in report.items() if k != "episodes"}
    print(json.dumps(compact, ensure_ascii=False, indent=2))
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
