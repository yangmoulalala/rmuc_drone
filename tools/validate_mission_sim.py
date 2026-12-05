"""Adversarial closed-loop 3D simulation validator for the hard-target mission.

Runs the compiled C mission controller (onboard/build/native/libmission_sim.so,
with real MTF02P alignment=8, 5-frame/160 ms target_guard, and control/mapping guards)
through 13 nominal + adversarial red-team scenarios AND a 30-episode Adversarial
Monte Carlo suite combining real-hardware degradations simultaneously.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sim.mission_sim import MissionSimulator, ScenarioConfig, SimResult  # noqa: E402

OUT_DIR = ROOT / "work" / "mission-sim-validation"


def _speeds(res: SimResult) -> list[float]:
    return [imp["speed_m_s"] for imp in res.impacts]


def run_scenarios() -> dict:
    sim = MissionSimulator()
    results: list[SimResult] = []

    # S1: Early takeoff intercept + repeat hits + low-battery landing (with real BF bitmask, 145px, 4 cnt/deg MTF, vib)
    r1 = sim.run(ScenarioConfig(
        name="S1_takeoff_early_intercept_repeat_hits_lowbat",
        seed=101, duration_s=45.0, init_voltage=3.80, discharge_rate_v_per_s=0.020,
    ))
    active_states = [st for st in r1.states_visited if st != "MISSION_IDLE"]
    early = len(active_states) >= 2 and active_states[0] == "MISSION_TAKEOFF" and active_states[1] == "MISSION_APPROACH"
    sp1 = _speeds(r1)
    r1.passed = early and len(r1.impacts) >= 3 and all(1.0 <= v <= 2.15 for v in sp1) and r1.landed_low_battery and r1.false_impacts == 0 and r1.wall_hits == 0
    r1.summary = f"early={early}, hits={len(r1.impacts)}, false={r1.false_impacts}, walls={r1.wall_hits}, speeds={sp1}, landed={r1.landed_low_battery}"
    results.append(r1)

    # S2: Facing away 155 deg -> takeoff 1 m -> yaw 360 search -> repeated hits
    r2 = sim.run(ScenarioConfig(
        name="S2_facing_away_takeoff_1m_yaw360_search",
        seed=202, duration_s=38.0, init_pos=(0.0, 0.2, 0.0325), init_euler_deg=(0.0, 0.0, 155.0),
        init_voltage=3.85, discharge_rate_v_per_s=0.012,
    ))
    sp2 = _speeds(r2)
    r2.passed = "MISSION_SEARCH" in r2.states_visited and len(r2.impacts) >= 2 and all(1.0 <= v <= 2.15 for v in sp2) and r2.false_impacts == 0 and r2.wall_hits == 0
    r2.summary = f"hits={len(r2.impacts)}, false={r2.false_impacts}, walls={r2.wall_hits}, speeds={sp2}"
    results.append(r2)

    # S3: Forced miss overshoot -> immediate brake -> elevated retreat -> re-attack hits
    r3 = sim.run(ScenarioConfig(
        name="S3_miss_overshoot_brake_retreat_reattack",
        seed=303, duration_s=38.0, init_voltage=3.85, discharge_rate_v_per_s=0.012,
        force_miss_on_first_ram=True,
    ))
    sp3 = _speeds(r3)
    r3.passed = r3.misses >= 1 and "MISSION_MISS_BRAKE" in r3.states_visited and len(r3.impacts) >= 2 and all(1.0 <= v <= 2.15 for v in sp3)
    r3.summary = f"misses={r3.misses}, hits_after_miss={len(r3.impacts)}, walls={r3.wall_hits}, speeds={sp3}"
    results.append(r3)

    # S4: Severe post-impact inverted crash + real BF ARM_SWITCH + 140 rad/s^2 turtle + 750ms AHRS lag -> auto-turtle -> resume hits!
    r4 = sim.run(ScenarioConfig(
        name="S4_impact_crash_inverted_auto_turtle_resume",
        seed=404, duration_s=45.0, init_voltage=3.88, discharge_rate_v_per_s=0.010,
        force_severe_crash_on_hit=1,
    ))
    sp4 = _speeds(r4)
    r4.passed = r4.turtle_flips >= 1 and "MISSION_TURTLE_FLIP" in r4.states_visited and len(r4.impacts) >= 3 and r4.final_state != "MISSION_FAULT_DISARM"
    r4.summary = f"turtle_flips={r4.turtle_flips}, total_hits={len(r4.impacts)}, final={r4.final_state}, speeds={sp4}"
    results.append(r4)

    # S5: Upside-down start + real BF ARM_SWITCH + 140 rad/s^2 crashflip_rate=0 -> auto-turtle -> takeoff -> hits!
    r5 = sim.run(ScenarioConfig(
        name="S5_start_inverted_auto_turtle_takeoff_hit",
        seed=505, duration_s=35.0, init_euler_deg=(176.0, 2.0, 20.0),
        init_voltage=3.85, discharge_rate_v_per_s=0.012,
    ))
    sp5 = _speeds(r5)
    r5.passed = r5.turtle_flips >= 1 and len(r5.impacts) >= 2 and r5.final_state != "MISSION_FAULT_DISARM"
    r5.summary = f"turtle_flips={r5.turtle_flips}, hits={len(r5.impacts)}, final={r5.final_state}, speeds={sp5}"
    results.append(r5)

    # S6: Dark floor (q=40) + 450 ms severe voltage sag spike (sag ignored)
    r6 = sim.run(ScenarioConfig(
        name="S6_dark_floor_no_flow_and_sag_immunity",
        seed=606, duration_s=32.0, init_voltage=3.82, discharge_rate_v_per_s=0.010,
        flow_quality=40, voltage_sag_spike_at_s=3.0,
    ))
    sp6 = _speeds(r6)
    r6.passed = len(r6.impacts) >= 2 and not r6.landed_low_battery and all(0.95 <= v <= 2.15 for v in sp6)
    r6.summary = f"no_flow_hits={len(r6.impacts)}, sag_ignored={not r6.landed_low_battery}, speeds={sp6}"
    results.append(r6)

    # S7: Human cuts OVERRIDE mid-mission -> instant IDLE
    r7 = sim.run(ScenarioConfig(
        name="S7_human_override_cut_instant_stop",
        seed=707, duration_s=12.0, init_voltage=3.85, human_cut_override_at_s=5.0,
    ))
    r7.passed = len(r7.impacts) >= 1 and r7.final_state == "MISSION_IDLE"
    r7.summary = f"hits_before_cut={len(r7.impacts)}, final_state={r7.final_state}"
    results.append(r7)

    # --- ADVERSARIAL RED-TEAM SCENARIOS (A1..A6) ---

    # A1 (P0-5): +15% mass, -15% thrust (heavy/weak 1S quad)
    a1 = sim.run(ScenarioConfig(
        name="A1_heavy_weak_quad_plus15m_minus15T",
        seed=801, duration_s=35.0, init_voltage=3.82, discharge_rate_v_per_s=0.012,
        mass_scale=1.15, thrust_scale=0.85,
    ))
    sp_a1 = _speeds(a1)
    a1.passed = len(a1.impacts) >= 2 and a1.final_z > 0.25 and a1.final_state != "MISSION_FAULT_DISARM"
    a1.summary = f"hits={len(a1.impacts)}, speeds={sp_a1}, final={a1.final_state}"
    results.append(a1)

    # A2 (P1-1): Dark floor + 0.55x drag + 2.0 deg v11 roll trim bias + 0.30 m/s cross-draft!
    a2 = sim.run(ScenarioConfig(
        name="A2_dark_floor_low_drag_2deg_roll_bias_wind",
        seed=802, duration_s=35.0, init_voltage=3.85, discharge_rate_v_per_s=0.010,
        flow_quality=40, drag_scale=0.55, roll_bias_deg=2.0, wind_xy=(0.0, 0.30),
    ))
    sp_a2 = _speeds(a2)
    a2.passed = len(a2.impacts) >= 2 and all(1.0 <= v <= 2.25 for v in sp_a2)
    a2.summary = f"hits={len(a2.impacts)}, misses={a2.misses}, speeds={sp_a2}"
    results.append(a2)

    # A3 (P1-4): 150 deg violent yaw spin on impact -> MUST NOT retreat back into target!
    a3 = sim.run(ScenarioConfig(
        name="A3_yaw_spin_150deg_on_impact_no_rehit",
        seed=803, duration_s=35.0, init_voltage=3.85, discharge_rate_v_per_s=0.012,
        yaw_spin_on_hit_deg=150.0,
    ))
    a3.passed = a3.retreat_rehits == 0 and len(a3.impacts) >= 3
    a3.summary = f"retreat_rehits={a3.retreat_rehits}, hits={len(a3.impacts)}, speeds={_speeds(a3)}"
    results.append(a3)

    # A4 (P0-6): SC3336 camera stall at t=4.5 s -> MUST safely land & HOLD_DISARM!
    a4 = sim.run(ScenarioConfig(
        name="A4_camera_stall_autonomous_landing",
        seed=804, duration_s=25.0, init_voltage=3.85, discharge_rate_v_per_s=0.005,
        camera_stall_at_s=4.5,
    ))
    a4.passed = a4.landed_done and a4.final_z < 0.08
    a4.summary = f"landed_done={a4.landed_done}, final={a4.final_state}, final_z={a4.final_z}"
    results.append(a4)

    # A5 (P0-7): MTF02P ToF complete dropout below 0.25 m during low-battery landing -> MUST finish touchdown!
    a5 = sim.run(ScenarioConfig(
        name="A5_tof_dropout_near_ground_lowbat_landing",
        seed=805, duration_s=45.0, init_voltage=3.65, discharge_rate_v_per_s=0.025,
        tof_dropout_below_m=0.25,
    ))
    a5.passed = a5.landed_low_battery and a5.final_z < 0.08
    a5.summary = f"hits={len(a5.impacts)}, landed_low_bat={a5.landed_low_battery}, final={a5.final_state}, final_z={a5.final_z}"
    results.append(a5)

    # A6 (P0-3 + P1-4): Strong 1.3 g prop vibration + tight indoor room wall + 25 deg angled target!
    a6 = sim.run(ScenarioConfig(
        name="A6_high_vib_1p3g_angled_target_room_walls",
        seed=806, duration_s=35.0, init_voltage=3.85, discharge_rate_v_per_s=0.012,
        prop_vib_g=1.30, target_yaw_deg=25.0, room_x_min=-0.75,
    ))
    a6.passed = a6.false_impacts == 0 and a6.wall_hits == 0 and len(a6.impacts) >= 2
    a6.summary = f"hits={len(a6.impacts)}, false={a6.false_impacts}, walls={a6.wall_hits}, speeds={_speeds(a6)}"
    results.append(a6)

    # A7: Severe <2.5 V 1S sag spike mid-flight (polled at 150 ms) must NOT drop RC!
    a7 = sim.run(ScenarioConfig(
        name="A7_sub2p5v_sag_spike_midflight_no_rc_cut",
        seed=807, duration_s=28.0, init_voltage=3.45, discharge_rate_v_per_s=0.008,
        voltage_sag_spike_at_s=2.0, battery_poll_ms=150,
    ))
    a7.passed = len(a7.impacts) >= 2 and a7.final_state != "MISSION_FAULT_DISARM"
    a7.summary = f"hits={len(a7.impacts)}, final={a7.final_state}, speeds={_speeds(a7)}"
    results.append(a7)

    # A8: Takeoff ToF completely dead (quality=0) -> MUST abort safely below ceiling!
    a8 = sim.run(ScenarioConfig(
        name="A8_takeoff_tof_dead_safe_abort",
        seed=808, duration_s=8.0, init_voltage=3.85, tof_dead_from_start=True,
    ))
    a8.passed = a8.final_state == "MISSION_FAULT_DISARM" and a8.final_z < 0.25 and max(a8.trace["z"]) < 1.0
    a8.summary = f"final={a8.final_state}, max_z={max(a8.trace['z']):.3f}, final_z={a8.final_z}"
    results.append(a8)

    # --- ADVERSARIAL MONTE CARLO (30 episodes with simultaneous real-world degradations) ---
    mc_rng = np.random.default_rng(20261202)
    mc_episodes = []
    all_mc_speeds = []
    total_wall_hits = 0
    total_false_impacts = 0
    total_retreat_rehits = 0
    for i in range(30):
        inverted_start = (i % 5 == 0)
        dist = float(mc_rng.uniform(1.9, 3.4))
        lat = float(mc_rng.uniform(-0.65, 0.65))
        yaw0 = float(mc_rng.uniform(0.0, 360.0))
        roll0 = float(mc_rng.uniform(168.0, 180.0)) if inverted_start else 0.0
        target_z = float(mc_rng.uniform(0.85, 1.25))
        target_yaw = float(mc_rng.uniform(-25.0, 25.0))
        mass_sc = float(mc_rng.uniform(0.88, 1.12))
        thrust_sc = float(mc_rng.uniform(0.88, 1.12))
        drag_sc = float(mc_rng.uniform(0.68, 1.30))
        rbias = float(mc_rng.uniform(-1.8, 1.8))
        wind = (float(mc_rng.uniform(-0.20, 0.20)), float(mc_rng.uniform(-0.25, 0.25)))
        dark_floor = (i % 3 == 0)  # 33% dark floor!
        severe_crash = 1 if (i % 6 == 3) else 0
        cm = ScenarioConfig(
            name=f"ADV_MC_{i:02d}",
            seed=2000 + i,
            duration_s=58.0,
            init_pos=(0.0, lat, 0.0325),
            init_euler_deg=(roll0, 0.0, yaw0),
            target_pos=(dist, 0.0, target_z),
            target_yaw_deg=target_yaw,
            init_voltage=3.78,
            low_battery_volts=3.25,
            discharge_rate_v_per_s=0.019,
            flow_quality=40 if dark_floor else 180,
            mass_scale=mass_sc,
            thrust_scale=thrust_sc,
            drag_scale=drag_sc,
            roll_bias_deg=rbias,
            wind_xy=wind,
            prop_vib_g=0.75,
            room_x_min=-0.90,
            room_y_lim=2.50,
            force_severe_crash_on_hit=severe_crash,
        )
        rm = sim.run(cm)
        sp = _speeds(rm)
        all_mc_speeds.extend(sp)
        total_wall_hits += rm.wall_hits
        total_false_impacts += rm.false_impacts
        total_retreat_rehits += rm.retreat_rehits
        ok = (
            len(rm.impacts) >= 1
            and rm.landed_low_battery
            and rm.wall_hits == 0
            and rm.false_impacts == 0
            and rm.retreat_rehits == 0
        )
        mc_episodes.append({
            "id": i,
            "inverted_start": inverted_start,
            "dark_floor": dark_floor,
            "severe_crash": bool(severe_crash),
            "dist_m": round(dist, 2),
            "target_yaw_deg": round(target_yaw, 1),
            "mass_sc": round(mass_sc, 2),
            "thrust_sc": round(thrust_sc, 2),
            "drag_sc": round(drag_sc, 2),
            "roll_bias_deg": round(rbias, 2),
            "hits": len(rm.impacts),
            "misses": rm.misses,
            "turtle_flips": rm.turtle_flips,
            "wall_hits": rm.wall_hits,
            "false_impacts": rm.false_impacts,
            "retreat_rehits": rm.retreat_rehits,
            "landed_low_bat": rm.landed_low_battery,
            "final_state": rm.final_state,
            "speeds_m_s": sp,
            "ok": ok,
        })

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    _save_plots(results)

    mc_pass = sum(1 for e in mc_episodes if e["ok"])
    mc_hits = sum(e["hits"] for e in mc_episodes)
    in_band = sum(1 for v in all_mc_speeds if 1.0 <= v <= 2.0)
    report = {
        "scenarios": [
            {
                "name": r.scenario,
                "passed": r.passed,
                "summary": r.summary,
                "hits": len(r.impacts),
                "false_impacts": r.false_impacts,
                "retreat_rehits": r.retreat_rehits,
                "wall_hits": r.wall_hits,
                "misses": r.misses,
                "turtle_flips": r.turtle_flips,
                "landed_low_battery": r.landed_low_battery,
                "final_state": r.final_state,
                "final_voltage": r.final_voltage,
                "final_z": r.final_z,
                "impacts": r.impacts,
                "states_visited": r.states_visited,
            }
            for r in results
        ],
        "adversarial_monte_carlo": {
            "episodes": len(mc_episodes),
            "passed": mc_pass,
            "pass_rate_pct": round(100.0 * mc_pass / len(mc_episodes), 1),
            "total_hits": mc_hits,
            "mean_hits_per_ep": round(mc_hits / len(mc_episodes), 2),
            "total_wall_hits": total_wall_hits,
            "total_false_impacts": total_false_impacts,
            "total_retreat_rehits": total_retreat_rehits,
            "speed_mean_m_s": round(float(np.mean(all_mc_speeds)), 3) if all_mc_speeds else 0.0,
            "speed_p05_m_s": round(float(np.percentile(all_mc_speeds, 5)), 3) if all_mc_speeds else 0.0,
            "speed_p95_m_s": round(float(np.percentile(all_mc_speeds, 95)), 3) if all_mc_speeds else 0.0,
            "speed_in_1_to_2_pct": round(100.0 * in_band / len(all_mc_speeds), 1) if all_mc_speeds else 0.0,
            "episodes_detail": mc_episodes,
        },
    }
    (OUT_DIR / "report.json").write_text(json.dumps(report, indent=2))
    return report


def _save_plots(results: list[SimResult]) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:
        return

    chosen = [results[0], results[3], results[8], results[9]]  # S1, S4, A2, A3
    fig, axes = plt.subplots(4, 2, figsize=(13, 12), dpi=130)
    for row, r in enumerate(chosen):
        tr = r.trace
        t = tr["t"]
        ax0, ax1 = axes[row]
        ax0.plot(t, tr["x"], label="x (m)")
        ax0.plot(t, tr["y"], label="y (m)")
        ax0.plot(t, tr["z"], label="z (m)")
        for imp in r.impacts:
            ax0.axvline(imp["t_s"], color="red", linestyle="--", alpha=0.55)
        ax0.set_title(f"{r.scenario} — Position ({len(r.impacts)} hits, walls={r.wall_hits})")
        ax0.set_ylabel("m")
        ax0.grid(True, alpha=0.3)
        if row == 0:
            ax0.legend(loc="upper right", fontsize=8)

        ax1.plot(t, tr["speed"], label="speed (m/s)", color="tab:blue")
        ax1.axhspan(1.0, 2.0, color="green", alpha=0.10, label="1-2 m/s target")
        ax1_r = ax1.twinx()
        ax1_r.plot(t, tr["roll"], label="roll (deg)", color="tab:orange", alpha=0.65, linewidth=1.0)
        ax1.set_title(f"Speed / Roll / Final={r.final_state} (V={r.final_voltage}V)")
        ax1.set_ylabel("m/s")
        ax1_r.set_ylabel("roll (deg)")
        ax1.grid(True, alpha=0.3)
        if row == 0:
            ax1.legend(loc="upper left", fontsize=8)
    axes[-1][0].set_xlabel("time (s)")
    axes[-1][1].set_xlabel("time (s)")
    plt.tight_layout()
    plt.savefig(OUT_DIR / "mission_scenarios.png")
    plt.close(fig)


def main() -> None:
    report = run_scenarios()
    all_ok = True
    print("=== Adversarial Closed-Loop 3D Sim-to-Real Validation ===")
    for s in report["scenarios"]:
        mark = "PASS" if s["passed"] else "FAIL"
        print(f"[{mark}] {s['name']}: {s['summary']}")
        if not s["passed"]:
            all_ok = False
    mc = report["adversarial_monte_carlo"]
    print(
        f"[ADV-MC] {mc['passed']}/{mc['episodes']} passed ({mc['pass_rate_pct']}%), "
        f"hits={mc['total_hits']} (mean {mc['mean_hits_per_ep']}/ep), "
        f"walls={mc['total_wall_hits']}, false_imp={mc['total_false_impacts']}, "
        f"rehits={mc['total_retreat_rehits']}, "
        f"speed mean={mc['speed_mean_m_s']} m/s [p05={mc['speed_p05_m_s']}, p95={mc['speed_p95_m_s']}], "
        f"in 1-2 m/s={mc['speed_in_1_to_2_pct']}%"
    )
    print(f"Report saved to: {OUT_DIR / 'report.json'}")
    if not all_ok or mc["pass_rate_pct"] < 90.0:
        sys.exit(1)


if __name__ == "__main__":
    main()
