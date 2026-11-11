"""Preflight hardware feasibility check.

Run this BEFORE any training to verify the task is physically possible.
If the lateral margin is negative, no amount of algorithm work will succeed.

Usage:
    python sim/preflight_check.py [--cfg M0_measured.json]
"""
from __future__ import annotations

import argparse
import math
import sys

from params import Params, load


class Colors:
    RED = '\033[91m'
    YELLOW = '\033[93m'
    GREEN = '\033[92m'
    BLUE = '\033[94m'
    END = '\033[0m'
    BOLD = '\033[1m'


def check_feasibility(p: Params, verbose=True) -> dict:
    """Returns dict with 'feasible': bool and diagnostic info."""
    b, g, c = p.body, p.gate, p.cam

    # --- geometry ---
    arm = b.wheelbase / (2 ** 0.5) / 2
    prop_r = b.prop_dia / 2
    half_span = arm + prop_r
    half_span_diag = arm * (2 ** 0.5) + prop_r

    fits_at_45 = 2 * half_span_diag <= g.width
    margin_u_best = g.width / 2 - half_span
    margin_u_worst = g.width / 2 - half_span_diag
    margin_v = g.height / 2 - b.thickness / 2

    # --- yaw constraint (level flight) ---
    max_abs_cos_sin = (g.width / 2 - prop_r) / arm if arm > 1e-6 else 999
    if max_abs_cos_sin >= 2 ** 0.5:
        yaw_lim_deg = 180.0
    else:
        yaw_lim_rad = math.asin(max_abs_cos_sin / (2 ** 0.5)) - math.pi / 4
        yaw_lim_deg = math.degrees(yaw_lim_rad)

    # --- margin vs yaw (the ~0.23 mm/deg slope from docs/03) ---
    margin_at_yaw = {}
    for yd in (0, 5, 10, 15, 20, 25, 45):
        rad = math.radians(yd)
        c_val, s_val = abs(math.cos(rad)), abs(math.sin(rad))
        mu = g.width / 2 - (arm * (c_val + s_val) + prop_r)
        # level flight: discs face the gate vertically -> only the plate
        # thickness counts (same support function as env._aperture)
        mv = g.height / 2 - b.thickness / 2
        margin_at_yaw[yd] = (mu, mv, min(mu, mv))

    # --- actuation ---
    tw_ratio = b.max_thrust / (b.mass * 9.81)

    # --- camera FOV & detection limits ---
    f_px = c.f
    hfov_rad = math.radians(c.hfov_deg)
    vfov_rad = 2 * math.atan(math.tan(hfov_rad / 2) * c.height / c.width)
    vfov_deg = math.degrees(vfov_rad)

    # gate width in pixels at various distances
    gate_px = {}
    for d in (15, 10, 5, 3, 2, 1, 0.5):
        px = f_px * g.width / d
        gate_px[d] = px

    # corner visibility limit (all 4 corners in view)
    corner_limit_m = (g.height / 2) / math.tan(vfov_rad / 2)

    # --- error budget at working speed ---
    # From docs/01:1.3 and docs/02:1.3
    # σ_y ≈ σ_p + σ_v·t_open + 0.5·σ_a·t_open² + σ_ψ·d_commit
    d_blind = 0.10  # m, when gate leaves FOV
    sigma_p = 0.004  # m, position noise
    sigma_a = 0.3    # m/s², accel noise
    sigma_psi_deg = 0.3
    sigma_psi_rad = math.radians(sigma_psi_deg)
    d_commit = 0.6   # m, distance at last attitude commit
    tau_loop = 1.0 / 30.0 + 0.030  # 33ms vision + 30ms processing

    error_at_speed = {}
    for v in (1.0, 2.0, 3.0, 4.0):
        t_open = tau_loop + d_blind / v
        sigma_v = 0.05 if v >= 3.0 else 0.03  # better at lower speed
        err_pos = sigma_p
        err_vel = sigma_v * t_open
        err_acc = 0.5 * sigma_a * t_open ** 2
        err_att = sigma_psi_rad * d_commit
        total = math.sqrt(err_pos**2 + err_vel**2 + err_acc**2 + err_att**2)
        error_at_speed[v] = {
            't_open': t_open,
            'sigma_v': sigma_v,
            'components': (err_pos, err_vel, err_acc, err_att),
            'total_m': total,
            'total_mm': total * 1e3,
        }

    # --- verdict ---
    issues = []
    warnings = []

    if not fits_at_45:
        issues.append(f"vehicle CANNOT FIT at yaw 45°: span {2*half_span_diag*1e3:.1f}mm > gate {g.width*1e3:.0f}mm")

    if margin_u_best < 0.005:
        issues.append(f"lateral margin {margin_u_best*1e3:.1f}mm < 5mm: task is IMPOSSIBLE")
    elif margin_u_best < 0.010:
        warnings.append(f"lateral margin {margin_u_best*1e3:.1f}mm < 10mm: VERY TIGHT, success unlikely")
    elif margin_u_best < 0.015:
        warnings.append(f"lateral margin {margin_u_best*1e3:.1f}mm < 15mm: feasible but challenging")

    if tw_ratio < 3.5:
        warnings.append(f"thrust-to-weight {tw_ratio:.2f} < 3.5: insufficient maneuverability")

    if gate_px[15] < 6.0:
        warnings.append(f"gate only {gate_px[15]:.1f}px at 15m: blob detection will fail")

    if c.hfov_deg < 75:
        warnings.append(f"HFOV {c.hfov_deg:.0f}° < 75°: blind zone > 150mm")

    # check if error budget exceeds margin at any realistic speed
    for v in (2.0, 3.0, 4.0):
        err_mm = error_at_speed[v]['total_mm']
        if err_mm > margin_u_best * 1e3 * 0.8:
            warnings.append(
                f"at {v:.1f}m/s: error {err_mm:.1f}mm > 80% of margin {margin_u_best*1e3:.1f}mm"
            )

    feasible = len(issues) == 0

    result = {
        'feasible': feasible,
        'issues': issues,
        'warnings': warnings,
        'geometry': {
            'half_span': half_span,
            'half_span_diag': half_span_diag,
            'fits_at_45': fits_at_45,
            'margin_u_best': margin_u_best,
            'margin_u_worst': margin_u_worst,
            'margin_v': margin_v,
            'yaw_lim_deg': yaw_lim_deg,
            'margin_at_yaw': margin_at_yaw,
        },
        'actuation': {
            'thrust_to_weight': tw_ratio,
            'max_thrust_N': b.max_thrust,
        },
        'camera': {
            'f_px': f_px,
            'hfov_deg': c.hfov_deg,
            'vfov_deg': vfov_deg,
            'gate_px': gate_px,
            'corner_limit_m': corner_limit_m,
        },
        'error_budget': error_at_speed,
    }

    if verbose:
        print_report(p, result)

    return result


def print_report(p: Params, res: dict):
    b, g = p.body, p.gate
    geom = res['geometry']
    act = res['actuation']
    cam = res['camera']
    err = res['error_budget']

    print("\n" + "=" * 60)
    print(f"{Colors.BOLD}   PREFLIGHT HARDWARE FEASIBILITY CHECK{Colors.END}")
    print("=" * 60)

    print(f"\n{Colors.BOLD}GEOMETRY{Colors.END}")
    print(f"  wheelbase                : {b.wheelbase*1e3:.1f} mm")
    print(f"  prop diameter            : {b.prop_dia*1e3:.1f} mm")
    print(f"  thickness                : {b.thickness*1e3:.1f} mm")
    print(f"  footprint span (yaw 0°)  : {geom['half_span']*2e3:.1f} mm")

    if geom['fits_at_45']:
        print(f"  footprint span (yaw 45deg) : {geom['half_span_diag']*2e3:.1f} mm   {Colors.GREEN}[OK] fits{Colors.END}")
    else:
        print(f"  footprint span (yaw 45deg) : {geom['half_span_diag']*2e3:.1f} mm   {Colors.RED}[X] CANNOT FIT{Colors.END}")

    margin_mm = geom['margin_u_best'] * 1e3
    if margin_mm >= 15:
        color = Colors.GREEN
        verdict_str = "✓ GOOD"
    elif margin_mm >= 10:
        color = Colors.YELLOW
        verdict_str = "⚠ TIGHT"
    else:
        color = Colors.RED
        verdict_str = "✗ CRITICAL"

    print(f"  {Colors.BOLD}lateral margin (yaw 0°)  : ±{margin_mm:.2f} mm   {color}{verdict_str}{Colors.END}")
    print(f"  vertical margin          : ±{geom['margin_v']*1e3:.2f} mm")

    if geom['yaw_lim_deg'] >= 180:
        print(f"  max yaw misalignment     : unconstrained (any yaw fits)")
    else:
        print(f"  max yaw misalignment     : ±{geom['yaw_lim_deg']:.1f}°")

    print(f"\n  Margin vs yaw error (level flight):")
    for yd in (0, 5, 10, 15, 25, 45):
        mu, mv, worst = geom['margin_at_yaw'][yd]
        print(f"    yaw {yd:2d}° → margin_u {mu*1e3:+7.2f} mm,  worst {worst*1e3:+7.2f} mm")

    print(f"\n{Colors.BOLD}ACTUATION{Colors.END}")
    tw_ratio = act['thrust_to_weight']
    if tw_ratio >= 4.0:
        tw_color, tw_verd = Colors.GREEN, "[OK] excellent"
    elif tw_ratio >= 3.5:
        tw_color, tw_verd = Colors.YELLOW, "[OK] adequate"
    else:
        tw_color, tw_verd = Colors.RED, "[X] insufficient"
    print(f"  max thrust               : {act['max_thrust_N']:.2f} N")
    print(f"  mass                     : {b.mass*1e3:.1f} g")
    print(f"  thrust-to-weight         : {tw_ratio:.2f}   {tw_color}{tw_verd}{Colors.END}")

    print(f"\n{Colors.BOLD}CAMERA & DETECTION{Colors.END}")
    print(f"  resolution               : {p.cam.width}×{p.cam.height}")
    print(f"  HFOV / VFOV              : {cam['hfov_deg']:.1f}° / {cam['vfov_deg']:.1f}°")
    print(f"  focal length             : {cam['f_px']:.0f} px")
    print(f"  corner visibility limit  : {cam['corner_limit_m']*1e3:.0f} mm")
    print(f"\n  Gate width in pixels:")
    for d in (15, 10, 5, 3, 2, 1):
        px = cam['gate_px'][d]
        if px < 6:
            state = f"{Colors.RED}[X] too small{Colors.END}"
        elif px < 13:
            state = f"{Colors.YELLOW}blob only{Colors.END}"
        elif px < 26:
            state = f"{Colors.YELLOW}lines{Colors.END}"
        else:
            state = f"{Colors.GREEN}[OK] full PnP{Colors.END}"
        print(f"    @ {d:4.1f} m : {px:6.1f} px   {state}")

    print(f"\n{Colors.BOLD}ERROR BUDGET{Colors.END}")
    print(f"  (assuming σ_p=4mm, σ_a=0.3m/s², σ_ψ=0.3°, d_blind=100mm)")
    print(f"\n  {'speed':>7}  {'t_open':>7}  {'σ_v':>7}  {'pos':>5}  {'vel':>5}  {'acc':>5}  {'att':>5}  {'total':>7}  margin")
    for v in sorted(err.keys()):
        e = err[v]
        t_open_ms = e['t_open'] * 1e3
        sigma_v = e['sigma_v']
        pos, vel, acc, att = [x*1e3 for x in e['components']]
        total = e['total_mm']

        # color code by fraction of margin
        frac = total / (margin_mm) if margin_mm > 0 else 999
        if frac < 0.5:
            err_color = Colors.GREEN
        elif frac < 0.8:
            err_color = Colors.YELLOW
        else:
            err_color = Colors.RED

        print(f"  {v:5.1f}m/s  {t_open_ms:5.0f}ms  {sigma_v:5.2f}m/s  "
              f"{pos:5.1f}  {vel:5.1f}  {acc:5.1f}  {att:5.1f}  "
              f"{err_color}{total:6.1f}mm{Colors.END}  "
              f"({frac*100:3.0f}% of margin)")

    print(f"\n{Colors.BOLD}VERDICT{Colors.END}")

    if res['issues']:
        print(f"\n{Colors.RED}{Colors.BOLD}BLOCKING ISSUES:{Colors.END}")
        for issue in res['issues']:
            print(f"  [X] {issue}")
        print(f"\n{Colors.RED}Task is NOT FEASIBLE with current hardware.{Colors.END}")
        print(f"Options:")
        print(f"  A. Replace props: 40mm props → +{(b.prop_dia - 0.040)/2*1e3:.1f}mm margin")
        print(f"  B. Reduce wheelbase: 60mm frame → +{(b.wheelbase - 0.060)/(2*1.414)*1e3:.1f}mm margin")
        print(f"  C. Enlarge gate: 160×160mm → +10mm margin per side")
    elif res['warnings']:
        print(f"\n{Colors.YELLOW}{Colors.BOLD}WARNINGS:{Colors.END}")
        for warn in res['warnings']:
            print(f"  [!] {warn}")
        print(f"\n{Colors.YELLOW}Task is FEASIBLE but CHALLENGING.{Colors.END}")
        print(f"Recommendations:")
        print(f"  - Work at 2-3 m/s (not 4 m/s)")
        print(f"  - Ensure σ_v < 0.03 m/s (velocity estimation is critical)")
        print(f"  - Consider 90-110° HFOV camera (reduces blind zone)")
    else:
        print(f"\n{Colors.GREEN}{Colors.BOLD}[OK] HARDWARE IS SUITABLE{Colors.END}")
        print(f"  Lateral margin {margin_mm:.1f}mm is adequate.")
        print(f"  Proceed to M1 (perception + hover test).")

    print("\n" + "=" * 60 + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cfg", type=str, default=None,
                    help="JSON config with measured parameters (from M0 checklist)")
    ap.add_argument("--no-color", action="store_true",
                    help="Disable color output")
    args = ap.parse_args()

    if args.no_color:
        for attr in dir(Colors):
            if not attr.startswith('_'):
                setattr(Colors, attr, '')

    if args.cfg:
        try:
            p = load(args.cfg)
            print(f"Loaded measured parameters from {args.cfg}")
        except FileNotFoundError:
            print(f"{Colors.RED}Error: config file not found: {args.cfg}{Colors.END}")
            print(f"Run M0 measurements first (see M0_CHECKLIST.md)")
            sys.exit(1)
    else:
        print(f"{Colors.YELLOW}Using DEFAULT parameters (not measured).{Colors.END}")
        print(f"To check YOUR hardware, complete M0_CHECKLIST.md and run:")
        print(f"  python sim/preflight_check.py --cfg M0_measured.json\n")
        p = Params()

    result = check_feasibility(p, verbose=True)

    # exit code for CI
    sys.exit(0 if result['feasible'] else 1)


if __name__ == "__main__":
    main()
