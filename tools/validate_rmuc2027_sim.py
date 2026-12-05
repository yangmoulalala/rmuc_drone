"""End-to-end closed-loop verification suite on the RMUC 2027 3D STEP arena.

Runs the ACTUAL compiled onboard C stack (vision.c + camera_model.c +
mission_control.c + position_hold.c + s55 policy.h + flight_safety.c) with
realistic 110g 1S 550mAh battery physics, 20ms IMU delay, 42ms camera pipeline
delay, mounting tolerances & domain randomization (`cfg/drone-sim-profile.json`),
GPU-rendered 640x480 SC3336 distorted camera frames, and 840 Hz C99 BVH
collision & MTF02P ToF raycasting across 7 RMUC 2027 verification scenarios:
  V1: Default cross-arena Pad2 -> bypass central tower -> +X Base (--mission)
  V2: Same-side Pad1 -> +X Base (--mission)
  V3: Midrange +X Base full attack/recover/retreat/search cycle (--mission)
  V4: Midrange +X Base position_hold + s55 neural policy (s55_hold)
  V5: Pure autonomous Pad2 takeoff & central-tower occlusion verification
  V6: Real 1S 550mAh full-charge hover endurance test (~2 min forced landing!)
  V7: Randomized hardware + camera/MTF/IMU mounting tolerances (3 episodes)
"""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path
from typing import Any

import cv2

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.rmuc2027_sim import RMUC2027Session, RMUC2027SimConfig, RMUC2027World  # noqa: E402
from tools.rmuc2027_sim_server import (  # noqa: E402
    CROSS_ARENA_TRANSIT_WAYPOINTS,
    SAME_SIDE_PAD1_TRANSIT_WAYPOINTS,
)

OUT_DIR = ROOT / "work" / "rmuc2027_sim" / "validation"


def main() -> None:
    os.environ.setdefault("DISPLAY", ":0")
    os.environ.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    world = RMUC2027World(enable_gpu_camera=True, add_vertical_boards=True)
    print(f"RMUC2027 World: {world.n_tris:,} tris, BVH={world.bvh_build_s:.2f}s, GL={world.renderer.gl_renderer}", flush=True)

    scenarios: list[tuple[str, RMUC2027SimConfig, float, Any]] = [
        (
            "V1_cross_arena_pad2_to_base_plus_x_mission",
            RMUC2027SimConfig(
                preset="cross_arena_pad2_to_base_plus_x",
                control_mode="mission",
                randomize=False,
                start_soc_override=0.98,
                pilot_waypoints=list(CROSS_ARENA_TRANSIT_WAYPOINTS),
                pilot_handover_on_vision=True,
            ),
            28.0,
            lambda r: r["base_hits_count"] >= 1 and r["obstacle_hits_count"] == 0 and "MISSION_APPROACH" in r["states_visited"],
        ),
        (
            "V2_same_side_pad1_to_base_plus_x_mission",
            RMUC2027SimConfig(
                preset="same_side_pad1_to_base_plus_x",
                control_mode="mission",
                randomize=False,
                start_soc_override=0.98,
                pilot_waypoints=list(SAME_SIDE_PAD1_TRANSIT_WAYPOINTS),
                pilot_handover_on_vision=True,
            ),
            24.0,
            lambda r: r["base_hits_count"] >= 1 and r["obstacle_hits_count"] == 0 and "MISSION_APPROACH" in r["states_visited"],
        ),
        (
            "V3_midrange_base_plus_x_mission_full_cycle",
            RMUC2027SimConfig(
                preset="midrange_base_plus_x_3m",
                control_mode="mission",
                randomize=False,
                start_soc_override=0.95,
            ),
            18.0,
            lambda r: r["base_hits_count"] >= 1 and r["ctrl_impacts"] >= 1 and "MISSION_RETREAT" in r["states_visited"] and r["obstacle_hits_count"] == 0,
        ),
        (
            "V4_midrange_base_plus_x_s55_hold",
            RMUC2027SimConfig(
                preset="midrange_base_plus_x_3m",
                control_mode="s55_hold",
                randomize=False,
                start_soc_override=0.95,
                spawn_pos=(8.65, 0.0, 0.72),
                spawn_euler_deg=(0.0, 0.0, 0.0),
            ),
            18.0,
            lambda r: (r["base_hits_count"] >= 1 or ("MISSION_APPROACH" in r["states_visited"] and r["pos"][0] > 10.0)) and r["obstacle_hits_count"] == 0,
        ),
        (
            "V5_cross_arena_pad2_pure_autonomous_occlusion_check",
            RMUC2027SimConfig(
                preset="cross_arena_pad2_to_base_plus_x",
                control_mode="mission",
                randomize=False,
                pilot_waypoints=[],
            ),
            8.0,
            lambda r: "MISSION_TAKEOFF" in r["states_visited"] and "MISSION_SEARCH" in r["states_visited"] and r["obstacle_hits_count"] == 0,
        ),
    ]

    report = []
    all_ok = True
    for name, cfg, dur, pred in scenarios:
        sess = RMUC2027Session(world, cfg)
        res = sess.run_headless(duration_s=dur)
        cv2.imwrite(str(OUT_DIR / f"{name}_fpv.png"), sess.render_annotated_fpv_bgr())
        ok = bool(pred(res))
        if not ok:
            all_ok = False
        mark = "PASS" if ok else "FAIL"
        b = res["battery"]
        print(
            f"[{mark}] {name}: wall={res['wall_s']}s ({res['sim_fps']} Hz) | "
            f"base_hits={res['base_hits_count']} ctrl_imp={res['ctrl_impacts']} obs={res['obstacle_hits_count']} | "
            f"bat={res['voltage_v']}V {b['current_a']}A soc={b['soc_pct']}% | final={res['state']} pos={res['pos']}",
            flush=True,
        )
        report.append({"name": name, "passed": ok, **{k: res[k] for k in (
            "preset", "control_mode", "wall_s", "sim_fps", "state", "pos", "battery", "hardware",
            "base_hits_count", "ctrl_impacts", "obstacle_hits_count", "turtle_flips",
            "states_visited", "all_base_hits",
        )}})
        sess.close()

    # V6: Real 1S 550mAh full-charge hover endurance test (fast headless with camera disabled -> ~180s sim in ~2s!)
    world_nogpu = RMUC2027World(enable_gpu_camera=False)
    s_end = RMUC2027Session(world_nogpu, RMUC2027SimConfig(
        preset="midrange_base_plus_x_3m",
        control_mode="mission",
        randomize=False,
        start_soc_override=1.00,
        spawn_pos=(5.0, 0.0, 0.033),
        spawn_euler_deg=(0.0, 0.0, 0.0),
    ))
    r_end = s_end.run_headless(duration_s=180.0)
    land_ev = next((e for e in r_end["events"] if e["event"] == "state:MISSION_LOW_BATTERY_LAND"), None)
    land_t = land_ev["t_s"] if land_ev else r_end["t_s"]
    v6_ok = (land_ev is not None) and (85.0 <= land_t <= 150.0) and (r_end["state"] == "MISSION_LANDED_DONE")
    if not v6_ok:
        all_ok = False
    print(
        f"[{'PASS' if v6_ok else 'FAIL'}] V6_1s550mah_full_hover_endurance: "
        f"forced_land_at={land_t:.1f}s (~{land_t/60.0:.2f} min), final={r_end['state']}, "
        f"used={r_end['battery']['used_mah']}mAh/{r_end['battery']['capacity_mah']}mAh, "
        f"final_V={r_end['voltage_v']}V (wall={r_end['wall_s']}s)",
        flush=True,
    )
    report.append({
        "name": "V6_1s550mah_full_hover_endurance",
        "passed": v6_ok,
        "forced_low_battery_land_s": land_t,
        "final_state": r_end["state"],
        "battery": r_end["battery"],
        "hardware": r_end["hardware"],
    })
    s_end.close()
    world_nogpu.close()

    # V7: Domain & mounting randomization test (3 episodes with real camera/MTF/IMU mount tolerances + mass/thrust/wind DR)
    dr_hits = 0
    dr_details = []
    for i, seed in enumerate((101, 202, 303)):
        s_dr = RMUC2027Session(world, RMUC2027SimConfig(
            preset="midrange_base_plus_x_3m",
            control_mode="mission",
            randomize=True,
            randomization_strength=1.0,
            seed=seed,
        ))
        r_dr = s_dr.run_headless(duration_s=18.0)
        ep_ok = r_dr["base_hits_count"] >= 1 and r_dr["obstacle_hits_count"] == 0
        if ep_ok:
            dr_hits += 1
        dr_details.append({
            "seed": seed, "passed": ep_ok,
            "base_hits": r_dr["base_hits_count"],
            "obs_hits": r_dr["obstacle_hits_count"],
            "hardware": r_dr["hardware"],
        })
        print(
            f"  [V7-DR ep{i+1} seed={seed}] {'PASS' if ep_ok else 'FAIL'} | hits={r_dr['base_hits_count']} obs={r_dr['obstacle_hits_count']} | "
            f"m={r_dr['hardware']['mass_g']}g T×{r_dr['hardware']['thrust_scale']} trim={r_dr['hardware']['trim_rp_deg']} "
            f"cam={r_dr['hardware']['cam_mount_deg']} mtf={r_dr['hardware']['mtf_mount_deg']} wind={r_dr['hardware']['wind_xy_m_s']}",
            flush=True,
        )
        s_dr.close()

    v7_ok = dr_hits >= 2
    if not v7_ok:
        all_ok = False
    print(f"[{'PASS' if v7_ok else 'FAIL'}] V7_randomized_hardware_mounting_dr: {dr_hits}/3 passed", flush=True)
    report.append({"name": "V7_randomized_hardware_mounting_dr", "passed": v7_ok, "passed_episodes": dr_hits, "details": dr_details})

    (OUT_DIR / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Saved validation report to {OUT_DIR / 'report.json'}", flush=True)
    world.close()
    if not all_ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
