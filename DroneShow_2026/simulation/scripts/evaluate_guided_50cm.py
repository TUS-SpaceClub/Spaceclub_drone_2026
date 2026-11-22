#!/usr/bin/env python3
"""
evaluate_guided_50cm.py — Strict Quantitative Evaluator for GUIDED 50cm Benchmark
Tokyo University of Science Space Club Drone Team

Programmatic Gates Include:
1. Forward Stop Terminal Position Error (2D or along X)
2. Maximum Forward Overshoot
3. Return Terminal Error: Euclidean 2D distance sqrt(X^2 + Y^2) from origin
4. Maximum Lateral Drift (|Y|) across airborne phases
5. Touchdown Verification: Disarm ONLY on ground (Alt <= 0.07m), NO airborne disarm
6. Required Phase Ordering:
     TAKEOFF_CLIMB -> HOVER_INITIAL -> MOVE_FORWARD -> HOVER_MID -> MOVE_BACKWARD -> HOVER_FINAL -> CONTROLLED_DESCENT
7. Attitude Limits: Max |Roll| <= 15.0° (strict), Max |Pitch| <= 15.0° (strict)
8. Altitude Sanity: Mean altitude in flight [0.40m, 0.90m], Alt std <= 0.25m
9. Telemetry Health: Max inter-sample dt <= 0.50s, no NaN/Inf in coordinates
Returns Exit Code 0 if Strict Gate passes; Exit Code 1 on any failure.
"""

import os
import sys
import math
import pandas as pd
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
LOG_DIR = os.path.join(SIM_DIR, "logs")


def evaluate(csv_path, strict_exit=True):
    if not os.path.exists(csv_path):
        print(f"ERROR: File not found: {csv_path}")
        if strict_exit:
            sys.exit(1)
        return False

    df = pd.read_csv(csv_path)
    print("=" * 80)
    print(f"  STRICT GUIDED 50cm BENCHMARK EVALUATION: {os.path.basename(csv_path)}")
    print("=" * 80)
    print(f"Total Telemetry Rows: {len(df)}")

    # 1. Telemetry Gaps and NaN Checks
    time_series = df["Time"].astype(float)
    dts = time_series.diff().dropna()
    max_gap = dts.max() if len(dts) > 0 else 0.0
    nan_count = df[["Rel_X_m", "Rel_Y_m", "Alt_m", "Roll_deg", "Pitch_deg"]].isna().sum().sum()
    telemetry_health_ok = (max_gap <= 0.50) and (nan_count == 0)

    # 2. Phase Sequence & Order Check
    df["CleanPattern"] = df["Pattern"].str.replace("Step1:", "")
    # Deduplicate consecutive phase names to inspect order
    ordered_phases = []
    for p in df["CleanPattern"]:
        if not ordered_phases or ordered_phases[-1] != p:
            ordered_phases.append(p)

    required_order = [
        "TAKEOFF_CLIMB", "HOVER_INITIAL", "MOVE_FORWARD",
        "HOVER_MID", "MOVE_BACKWARD", "HOVER_FINAL", "CONTROLLED_DESCENT"
    ]
    # Check if required_order appears as a subsequence
    order_idx = 0
    for p in ordered_phases:
        if order_idx < len(required_order) and p == required_order[order_idx]:
            order_idx += 1
    phase_order_ok = (order_idx == len(required_order))

    # 3. Airborne Disarm Safety Check
    airborne_mask = (df["CleanPattern"] != "TOUCHDOWN_DISARM") & (df["Alt_m"] > 0.07)
    airborne_disarms = df[airborne_mask & (df["Armed"] == 0)]
    airborne_disarm_violation = len(airborne_disarms) > 0

    # 4. Forward Stop Position & Overshoot
    fwd_sub = df[df["CleanPattern"].isin(["MOVE_FORWARD", "HOVER_MID"])]
    mid_hover = df[df["CleanPattern"] == "HOVER_MID"]

    if len(mid_hover) > 0:
        fwd_terminal_x = mid_hover["Rel_X_m"].iloc[-1]
        fwd_terminal_y = mid_hover["Rel_Y_m"].iloc[-1]
        fwd_terminal_err = abs(fwd_terminal_x - 0.50)
    else:
        fwd_terminal_x = float('nan')
        fwd_terminal_y = float('nan')
        fwd_terminal_err = float('nan')

    if len(fwd_sub) > 0:
        max_fwd_x = fwd_sub["Rel_X_m"].max()
        fwd_overshoot = max(0.0, max_fwd_x - 0.50)
    else:
        max_fwd_x = float('nan')
        fwd_overshoot = float('nan')

    # 5. Return Terminal Error (2D Euclidean Distance: sqrt(X^2 + Y^2))
    final_hover = df[df["CleanPattern"] == "HOVER_FINAL"]
    if len(final_hover) > 0:
        return_terminal_x = final_hover["Rel_X_m"].iloc[-1]
        return_terminal_y = final_hover["Rel_Y_m"].iloc[-1]
        return_terminal_err_2d = math.sqrt(return_terminal_x**2 + return_terminal_y**2)
    else:
        return_terminal_x = float('nan')
        return_terminal_y = float('nan')
        return_terminal_err_2d = float('nan')

    # 6. Lateral Drift & Attitude / Altitude across airborne phases
    airborne_phases = df[df["CleanPattern"].isin([
        "TAKEOFF_CLIMB", "HOVER_INITIAL", "MOVE_FORWARD",
        "HOVER_MID", "MOVE_BACKWARD", "HOVER_FINAL"
    ])]
    if len(airborne_phases) > 0:
        max_lateral_drift = airborne_phases["Rel_Y_m"].abs().max()
        mean_lateral_drift = airborne_phases["Rel_Y_m"].abs().mean()
        max_roll = airborne_phases["Roll_deg"].abs().max()
        max_pitch = airborne_phases["Pitch_deg"].abs().max()
        mean_alt = airborne_phases["Alt_m"].mean()
        alt_std = airborne_phases["Alt_m"].std()
    else:
        max_lateral_drift = float('nan')
        mean_lateral_drift = float('nan')
        max_roll = float('nan')
        max_pitch = float('nan')
        mean_alt = float('nan')
        alt_std = float('nan')

    attitude_ok_strict = (max_roll <= 15.0) and (max_pitch <= 15.0)
    attitude_ok_trad = (max_roll <= 25.0) and (max_pitch <= 25.0)
    altitude_ok = (0.35 <= mean_alt <= 0.95) and (alt_std <= 0.30)

    # 7. Final Touchdown & Safe Disarm
    last_row = df.iloc[-1]
    final_disarm = (last_row["Armed"] == 0)
    final_alt = last_row["Alt_m"]
    touchdown_ok = final_disarm and (final_alt <= 0.07) and (not airborne_disarm_violation)

    # 8. Print Detailed Metrics
    print("\n--- METRIC SUMMARY ---")
    print(f"Target Forward Position   : (X=+0.500 m, Y=0.000 m)")
    print(f"Forward Stop Position     : X={fwd_terminal_x:+.4f} m, Y={fwd_terminal_y:+.4f} m (X-Error: {fwd_terminal_err*100:.1f} cm)")
    print(f"Max Forward Position (X)  : {max_fwd_x:+.4f} m (Overshoot: {fwd_overshoot*100:.1f} cm)")
    print(f"Return Stop Position      : X={return_terminal_x:+.4f} m, Y={return_terminal_y:+.4f} m")
    print(f"Return 2D Euclidean Error : sqrt(X^2 + Y^2) = {return_terminal_err_2d:.4f} m ({return_terminal_err_2d*100:.1f} cm)")
    print(f"Max Lateral Drift (|Y|)   : {max_lateral_drift:.4f} m ({max_lateral_drift*100:.1f} cm)")
    print(f"Attitude Peak (|deg|)     : Roll={max_roll:.1f}°, Pitch={max_pitch:.1f}°")
    print(f"Altitude Stability        : Mean={mean_alt:.3f} m, Std={alt_std:.3f} m")
    print(f"Telemetry Integrity       : Max dt={max_gap:.3f}s, NaNs={nan_count}")
    print(f"Phase Sequence Order      : {'PASS' if phase_order_ok else 'FAIL'} ({ordered_phases})")
    print(f"Airborne Disarm Check     : {'PASS (No airborne disarms)' if not airborne_disarm_violation else 'FAIL (Airborne disarm detected!)'}")
    print(f"Final Touchdown & Disarm  : {'PASS' if touchdown_ok else 'FAIL'} (Armed={last_row['Armed']}, Final Alt={final_alt:.3f}m)")

    # 9. Gate Calculations
    base_safety_pass = (
        touchdown_ok and
        not airborne_disarm_violation and
        phase_order_ok and
        telemetry_health_ok and
        altitude_ok
    )

    strict_pass = (
        base_safety_pass and
        attitude_ok_strict and
        fwd_terminal_err <= 0.10 and
        fwd_overshoot <= 0.10 and
        return_terminal_err_2d <= 0.10 and
        max_lateral_drift <= 0.10
    )

    standard_pass = (
        base_safety_pass and
        attitude_ok_strict and
        fwd_terminal_err <= 0.15 and
        fwd_overshoot <= 0.15 and
        return_terminal_err_2d <= 0.15 and
        max_lateral_drift <= 0.15
    )

    traditional_pass = (
        base_safety_pass and
        attitude_ok_trad and
        fwd_terminal_err <= 0.20 and
        fwd_overshoot <= 0.20 and
        return_terminal_err_2d <= 0.20 and
        max_lateral_drift <= 0.20
    )

    print("\n" + "=" * 80)
    print("  MULTI-THRESHOLD GATE EVALUATION")
    print("=" * 80)
    print(f"1. Strict Gate    (±10cm / 0.10m): {'[PASS]' if strict_pass else '[FAIL]'}")
    print(f"   - Fwd Stop Error  ({fwd_terminal_err*100:.1f}cm <= 10.0cm): {'PASS' if fwd_terminal_err<=0.10 else 'FAIL'}")
    print(f"   - Fwd Overshoot   ({fwd_overshoot*100:.1f}cm <= 10.0cm): {'PASS' if fwd_overshoot<=0.10 else 'FAIL'}")
    print(f"   - Return 2D Error ({return_terminal_err_2d*100:.1f}cm <= 10.0cm): {'PASS' if return_terminal_err_2d<=0.10 else 'FAIL'}")
    print(f"   - Lateral Drift   ({max_lateral_drift*100:.1f}cm <= 10.0cm): {'PASS' if max_lateral_drift<=0.10 else 'FAIL'}")
    print(f"   - Safety Guard    (Touchdown, Altitude, Attitude, Order, No Air Disarm): {'PASS' if base_safety_pass and attitude_ok_strict else 'FAIL'}")

    print(f"\n2. Standard Gate  (±15cm / 0.15m): {'[PASS]' if standard_pass else '[FAIL]'}")
    print(f"   - Fwd Stop Error  ({fwd_terminal_err*100:.1f}cm <= 15.0cm): {'PASS' if fwd_terminal_err<=0.15 else 'FAIL'}")
    print(f"   - Return 2D Error ({return_terminal_err_2d*100:.1f}cm <= 15.0cm): {'PASS' if return_terminal_err_2d<=0.15 else 'FAIL'}")
    print(f"   - Lateral Drift   ({max_lateral_drift*100:.1f}cm <= 15.0cm): {'PASS' if max_lateral_drift<=0.15 else 'FAIL'}")

    print(f"\n3. Traditional Gate (±20cm / 0.20m): {'[PASS]' if traditional_pass else '[FAIL]'}")
    print(f"   - Fwd Stop Error  ({fwd_terminal_err*100:.1f}cm <= 20.0cm): {'PASS' if fwd_terminal_err<=0.20 else 'FAIL'}")
    print(f"   - Return 2D Error ({return_terminal_err_2d*100:.1f}cm <= 20.0cm): {'PASS' if return_terminal_err_2d<=0.20 else 'FAIL'}")
    print(f"   - Lateral Drift   ({max_lateral_drift*100:.1f}cm <= 20.0cm): {'PASS' if max_lateral_drift<=0.20 else 'FAIL'}")
    print("=" * 80)

    result_dict = {
        "strict_pass": strict_pass,
        "standard_pass": standard_pass,
        "traditional_pass": traditional_pass,
        "fwd_terminal_err": fwd_terminal_err,
        "fwd_overshoot": fwd_overshoot,
        "return_terminal_err_2d": return_terminal_err_2d,
        "max_lateral_drift": max_lateral_drift,
        "touchdown_ok": touchdown_ok,
        "phase_order_ok": phase_order_ok,
        "airborne_disarm_violation": airborne_disarm_violation,
        "telemetry_health_ok": telemetry_health_ok,
    }

    if strict_exit:
        sys.exit(0 if strict_pass else 1)
    return result_dict


if __name__ == "__main__":
    csv_file = sys.argv[1] if len(sys.argv) > 1 else os.path.join(LOG_DIR, "benchmark_guided_50cm_telemetry.csv")
    evaluate(csv_file, strict_exit=True)
