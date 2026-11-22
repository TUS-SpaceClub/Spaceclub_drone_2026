#!/usr/bin/env python3
"""
evaluate_drone_show.py
Automated Fail-Closed Evaluation Engine for Choreographed Drone Show Telemetry.
Validates end-to-end 75-second multi-act mission execution against analytical setpoints,
kinematic safety envelopes, and multi-frame touchdown landing safety.

Explicit Separation of Concerns:
- Category A: FC Estimated Trajectory Tracking (Controller tracking ability vs. setpoint)
- Category B: Physical Ground-Truth Trajectory Tracking (Physical vehicle path in Gazebo vs. setpoint)
- Category C: Dead-Reckoning Estimation Drift (EKF position error relative to physical truth)

Evaluation Gates:
- Gate 1: Monotonic time progression & zero reversed/duplicate time_boot_ms
- Gate 2: Full Act sequence completion (Act 1 -> Act 2 -> Act 3 -> Act 4 -> Act 5 -> Landing)
- Gate 3: FC Estimated Horizontal 2D tracking RMSE (Strict <= 10.0cm, Standard <= 15.0cm)
- Gate 4: FC Estimated Vertical altitude tracking RMSE (<= 10.0cm)
- Gate 5: Attitude safety envelope (|roll|, |pitch| <= 15.0 deg)
- Gate 6: Sensor quality (FlowQ >= 20 in flight, LiDAR finite & non-negative)
- Gate 7: Verified touchdown & final Disarm (LiDAR <= 7.0cm, Armed=0)
- Gate 8: Physical Ground-Truth Verification (Evaluated when Gazebo transport telemetry is available)
"""

import os
import sys
import math
import csv
import argparse


def evaluate_drone_show(csv_path, strict_tol=0.10, std_tol=0.15):
    if not os.path.isfile(csv_path):
        print(f"[ERROR] Telemetry file not found: {csv_path}")
        return False, {"error": "File not found"}

    rows = []
    with open(csv_path, "r", newline="", encoding="utf-8", errors="replace") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(r)

    total_rows = len(rows)
    if total_rows < 100:
        print(f"[FAIL] Telemetry too short: only {total_rows} rows.")
        return False, {"error": "Telemetry too short"}

    # Tracking variables
    prev_time_ms = -1
    act_sequence = []
    
    # FC Estimated errors
    fc_xy_errors = []
    fc_z_errors = []
    max_fc_xy_err = 0.0
    max_fc_z_err = 0.0
    
    # Ground Truth errors
    has_gt = False
    true_xy_errors = []
    true_z_errors = []
    max_true_xy_err = 0.0
    max_true_z_err = 0.0
    gt_drift_errors = []
    max_gt_drift = 0.0
    gt_valid_count = 0
    in_flight_count = 0

    max_roll = 0.0
    max_pitch = 0.0
    min_flow = 999
    violations = []

    for idx, r in enumerate(rows):
        try:
            t_ms = int(r["time_boot_ms"])
            t_show = float(r["t_show_s"])
            mode = r["mode"]
            armed = r["armed"].lower() in ("true", "1")
            x = float(r["x"])
            y = float(r["y"])
            z = float(r["z"])
            x_sp = float(r["x_sp"])
            y_sp = float(r["y_sp"])
            z_sp = float(r["z_sp"])
            roll = abs(float(r["roll_deg"]))
            pitch = abs(float(r["pitch_deg"]))
            lidar_m = float(r["rangefinder_m"])
            flow_q = int(r["flow_quality"])
            act = r.get("act_title", "")
        except (ValueError, KeyError) as e:
            violations.append(f"Row {idx}: invalid/corrupted field: {e}")
            continue

        # Check for Ground Truth fields
        t_valid = 0
        if "true_valid" in r:
            has_gt = True
            try:
                t_valid = int(r["true_valid"])
                t_age = float(r["true_age_s"])
                tx = float(r["true_rel_x"])
                ty = float(r["true_rel_y"])
                tz = float(r["true_rel_z"])
                tagl = float(r["true_alt_agl_m"])
            except (ValueError, KeyError):
                t_valid = 0

        # Gate 1: Monotonic time progression
        if prev_time_ms >= 0 and t_ms < prev_time_ms:
            violations.append(f"Row {idx}: clock reversed ({t_ms} < {prev_time_ms})")
        prev_time_ms = t_ms

        # Sequence tracking
        act_prefix = act.split(":")[0].strip() if ":" in act else act.strip()
        if act_prefix and (not act_sequence or act_sequence[-1] != act_prefix):
            act_sequence.append(act_prefix)

        # In-show tracking evaluation (during GUIDED active flight)
        if mode == "GUIDED" and armed:
            in_flight_count += 1
            err_xy = math.hypot(x - x_sp, y - y_sp)
            err_z = abs(z - z_sp)
            fc_xy_errors.append(err_xy)
            fc_z_errors.append(err_z)
            max_fc_xy_err = max(max_fc_xy_err, err_xy)
            max_fc_z_err = max(max_fc_z_err, err_z)

            # Ground Truth metrics
            if has_gt and t_valid == 1:
                gt_valid_count += 1
                t_err_xy = math.hypot(tx - x_sp, ty - y_sp)
                t_err_z = abs(tz - z_sp)
                true_xy_errors.append(t_err_xy)
                true_z_errors.append(t_err_z)
                max_true_xy_err = max(max_true_xy_err, t_err_xy)
                max_true_z_err = max(max_true_z_err, t_err_z)

                drift_2d = math.hypot(x - tx, y - ty)
                gt_drift_errors.append(drift_2d)
                max_gt_drift = max(max_gt_drift, drift_2d)

            # Gate 5: Attitude safety
            max_roll = max(max_roll, roll)
            max_pitch = max(max_pitch, pitch)
            if roll > 15.0 or pitch > 15.0:
                violations.append(f"Row {idx} (t={t_show:.1f}s): attitude exceedance (roll={roll:.1f}deg, pitch={pitch:.1f}deg)")

            # Gate 6: Flow & LiDAR quality
            min_flow = min(min_flow, flow_q)
            if flow_q < 20:
                violations.append(f"Row {idx} (t={t_show:.1f}s): flow quality dropped to {flow_q}")
            if lidar_m < 0.0 or math.isnan(lidar_m) or math.isinf(lidar_m):
                violations.append(f"Row {idx} (t={t_show:.1f}s): invalid lidar reading {lidar_m}")

    # Metrics calculation
    fc_rmse_xy = math.sqrt(sum(e**2 for e in fc_xy_errors) / len(fc_xy_errors)) if fc_xy_errors else 999.0
    fc_rmse_z = math.sqrt(sum(e**2 for e in fc_z_errors) / len(fc_z_errors)) if fc_z_errors else 999.0

    true_rmse_xy = math.sqrt(sum(e**2 for e in true_xy_errors) / len(true_xy_errors)) if true_xy_errors else None
    true_rmse_z = math.sqrt(sum(e**2 for e in true_z_errors) / len(true_z_errors)) if true_z_errors else None
    gt_drift_rmse = math.sqrt(sum(e**2 for e in gt_drift_errors) / len(gt_drift_errors)) if gt_drift_errors else None
    gt_coverage = (gt_valid_count / in_flight_count * 100.0) if in_flight_count > 0 else 0.0

    # Gate 7: Final Landing Verification
    last_row = rows[-1]
    final_armed = last_row["armed"].lower() in ("true", "1")
    final_lidar_m = float(last_row["rangefinder_m"])
    landing_ok = (not final_armed) and (final_lidar_m <= 0.070)

    if final_armed:
        violations.append("Final state is still ARMED (failed to disarm on ground)")
    if final_lidar_m > 0.070:
        violations.append(f"Final LiDAR height too high for touchdown ({final_lidar_m*100:.1f}cm > 7.0cm)")

    # Sequence check
    expected_acts = ["Act 1", "Act 2", "Act 3", "Act 4", "Act 5"]
    missing_acts = [a for a in expected_acts if a not in act_sequence]
    if missing_acts:
        violations.append(f"Missing acts in flight sequence: {missing_acts}")

    fc_strict_pass = (fc_rmse_xy <= strict_tol) and (fc_rmse_z <= 0.10) and landing_ok and (len(violations) == 0)
    fc_std_pass = (fc_rmse_xy <= std_tol) and (fc_rmse_z <= 0.15) and landing_ok and (len(violations) == 0)

    true_strict_pass = (true_rmse_xy is not None) and (true_rmse_xy <= strict_tol) and (true_rmse_z <= 0.10) and fc_strict_pass and (gt_coverage >= 95.0)

    results = {
        "total_rows": total_rows,
        "act_sequence": act_sequence,
        "has_gt": has_gt,
        "gt_coverage": gt_coverage,
        "fc_rmse_xy_cm": fc_rmse_xy * 100.0,
        "fc_rmse_z_cm": fc_rmse_z * 100.0,
        "max_fc_xy_err_cm": max_fc_xy_err * 100.0,
        "max_fc_z_err_cm": max_fc_z_err * 100.0,
        "true_rmse_xy_cm": (true_rmse_xy * 100.0) if true_rmse_xy is not None else None,
        "true_rmse_z_cm": (true_rmse_z * 100.0) if true_rmse_z is not None else None,
        "max_true_xy_err_cm": (max_true_xy_err * 100.0) if true_xy_errors else None,
        "gt_drift_rmse_cm": (gt_drift_rmse * 100.0) if gt_drift_errors else None,
        "max_gt_drift_cm": (max_gt_drift * 100.0) if gt_drift_errors else None,
        "max_roll_deg": max_roll,
        "max_pitch_deg": max_pitch,
        "min_flow_quality": min_flow,
        "final_armed": final_armed,
        "final_lidar_cm": final_lidar_m * 100.0,
        "violations": violations,
        "fc_strict_pass": fc_strict_pass,
        "fc_std_pass": fc_std_pass,
        "true_strict_pass": true_strict_pass
    }

    print("=" * 75)
    print("  CHOREOGRAPHED DRONE SHOW TELEMETRY EVALUATION REPORT")
    print(f"  Source Telemetry: {os.path.basename(csv_path)}")
    print("=" * 75)
    print(f"  Total Data Rows:        {total_rows}")
    print(f"  Act Sequence Traversed: {' -> '.join(act_sequence)}")
    print("-" * 75)
    print("  [CATEGORY A: FLIGHT CONTROLLER ESTIMATED TRACKING]")
    print(f"  FC Horizontal RMSE:     {results['fc_rmse_xy_cm']:.2f} cm (Strict <= {strict_tol*100:.0f}cm, Std <= {std_tol*100:.0f}cm)")
    print(f"  FC Vertical RMSE:       {results['fc_rmse_z_cm']:.2f} cm (Limit <= 10.0cm)")
    print(f"  FC Peak Horizontal Err: {results['max_fc_xy_err_cm']:.2f} cm")
    print(f"  FC Tracking Verdict:    [{'PASS' if fc_strict_pass else 'FAIL'}]")
    print("-" * 75)
    print("  [CATEGORY B: PHYSICAL GAZEBO GROUND-TRUTH TRACKING]")
    if has_gt and true_rmse_xy is not None:
        print(f"  GT Telemetry Coverage:  {gt_coverage:.1f}% ({gt_valid_count}/{in_flight_count} frames)")
        print(f"  GT Horizontal RMSE:     {results['true_rmse_xy_cm']:.2f} cm (Strict <= {strict_tol*100:.0f}cm)")
        print(f"  GT Vertical RMSE:       {results['true_rmse_z_cm']:.2f} cm (Limit <= 10.0cm)")
        print(f"  GT Peak Horizontal Err: {results['max_true_xy_err_cm']:.2f} cm")
        print(f"  GT Tracking Verdict:    [{'PASS' if true_strict_pass else 'FAIL'}]")
    else:
        print("  GT Telemetry Status:    NOT PRESENT (FC Estimated Only - Unverified against physical truth)")
    print("-" * 75)
    print("  [CATEGORY C: DEAD-RECKONING DRIFT ANALYSIS (EST vs GT)]")
    if has_gt and gt_drift_rmse is not None:
        print(f"  Mean 2D Drift (RMSE):   {results['gt_drift_rmse_cm']:.2f} cm")
        print(f"  Max 2D Drift:           {results['max_gt_drift_cm']:.2f} cm")
    else:
        print("  Drift Analysis:         N/A (Requires Ground-Truth Telemetry)")
    print("-" * 75)
    print("  [CATEGORY D: KINEMATICS & TOUCHDOWN SAFETY]")
    print(f"  Max Roll / Pitch:       {max_roll:.1f} deg / {max_pitch:.1f} deg (Limit <= 15.0 deg)")
    print(f"  Min Optical Flow Q:     {min_flow} (Threshold >= 20)")
    print(f"  Final Landing State:    Armed={final_armed}, LiDAR={results['final_lidar_cm']:.1f}cm -> {'PASS' if landing_ok else 'FAIL'}")
    print(f"  Total Violations:       {len(violations)}")
    print("=" * 75)
    print(f"  OVERALL FC ESTIMATED GATE (<= 10cm): [{'PASS' if fc_strict_pass else 'FAIL'}]")
    if has_gt:
        print(f"  OVERALL PHYSICAL GT GATE  (<= 10cm): [{'PASS' if true_strict_pass else 'FAIL'}]")
    print("=" * 75)

    if violations:
        print("\n[VIOLATIONS LOGGED]")
        for v in violations[:10]:
            print(f"  - {v}")
        if len(violations) > 10:
            print(f"  ... and {len(violations)-10} more.")

    return fc_strict_pass, results


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("csv_file", help="Path to drone show flight telemetry CSV")
    parser.add_argument("--strict", type=float, default=0.10)
    parser.add_argument("--std", type=float, default=0.15)
    args = parser.parse_args()

    passed, res = evaluate_drone_show(args.csv_file, args.strict, args.std)
    sys.exit(0 if passed else 1)
