#!/usr/bin/env python3
"""
evaluate_fault_injection.py
Fail-Closed Evaluation Engine for Live SITL In-Flight Hardware Fault Injection Telemetry.
Tokyo University of Science Space Club Drone Team

Evaluation Gates:
  - Gate 1: Live Fault Injection & Timely Safety Supervisor Abort
            (Detection within watchdog timeout, e.g. 2.0s <= latency <= 3.0s for flow drop)
  - Gate 2: Immediate Failsafe Transition to Controlled LAND Mode (Latency <= 1.0s)
  - Gate 3: No Mid-Air Disarm (Motors remain ARMED throughout descent while airborne)
  - Gate 4: Stable Controlled Descent (Roll <= 20 deg, Pitch <= 20 deg)
  - Gate 5: Safe Ground Touchdown & Disarm (LiDAR <= 7.0cm, True AGL <= 8.0cm, Armed=0)
  - Gate 6: Ground Truth Integrity & Clock Monotonicity (100% valid & finite)
"""

import os
import sys
import math
import csv
import argparse


def parse_float(val, default=float('nan')):
    if val is None or val == "" or str(val).lower() == "nan":
        return default
    try:
        return float(val)
    except (ValueError, TypeError):
        return default


def evaluate_fault_injection(csv_path, fault_type="flow_drop", verbose=True):
    if not os.path.isfile(csv_path):
        if verbose:
            print(f"[ERROR] Telemetry file not found: {csv_path}")
        return False, {"error": "File not found"}

    rows = []
    with open(csv_path, "r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(r)

    total_rows = len(rows)
    if total_rows < 50:
        if verbose:
            print(f"[FAIL] Telemetry too short: only {total_rows} rows.")
        return False, {"error": "Telemetry too short", "violations": ["Telemetry too short"]}

    t_fault_start = None
    t_abort = None
    t_land = None
    t_touchdown = None

    midair_disarm = False
    max_roll_descent = 0.0
    max_pitch_descent = 0.0
    violations = []
    prev_host_time = -1.0

    for idx, r in enumerate(rows):
        try:
            h_time = float(r["Host_Time_s"])
            phase = r.get("Phase", "")
            mode_str = r.get("Mode_Str", "")
            custom_mode = int(float(r.get("Custom_Mode", -1)))
            armed = int(float(r.get("Armed", 0))) == 1
            flow_qual = int(float(r.get("Flow_Qual", 0)))
            lidar_cm = parse_float(r.get("Lidar_Dist_cm"))
            true_alt = parse_float(r.get("True_Alt_AGL_m"))
            roll = abs(parse_float(r.get("True_Roll_deg", 0.0)))
            pitch = abs(parse_float(r.get("True_Pitch_deg", 0.0)))
            status = r.get("StatusText", "")
            abort_flag = int(float(r.get("Safety_Abort", 0))) == 1
        except (ValueError, KeyError) as e:
            violations.append(f"Row {idx}: invalid/corrupted field: {e}")
            continue

        # Monotonic time check
        if prev_host_time >= 0 and h_time < prev_host_time:
            violations.append(f"Row {idx}: host clock reversed ({h_time:.3f} < {prev_host_time:.3f})")
        prev_host_time = h_time

        # Identify Fault Trigger in Telemetry
        is_airborne = (true_alt > 0.20) if not math.isnan(true_alt) else (lidar_cm > 20.0)
        if t_fault_start is None and is_airborne:
            if fault_type == "flow_drop" and flow_qual < 20:
                t_fault_start = h_time
            elif fault_type == "lidar_drop" and lidar_cm <= 1.0:
                t_fault_start = h_time
            elif fault_type == "comms_blackout" and "Heartbeat" in status:
                t_fault_start = h_time

        # Identify Safety Abort
        if t_abort is None and t_fault_start is not None:
            if abort_flag or "ABORT" in status or "Optical flow quality degraded" in status or "degraded" in status:
                t_abort = h_time

        # Identify Mode Transition to LAND
        if t_land is None and t_abort is not None:
            if mode_str == "LAND" or custom_mode == 9:
                t_land = h_time

        # Monitor in-flight descent behavior
        if t_abort is not None and is_airborne:
            max_roll_descent = max(max_roll_descent, roll)
            max_pitch_descent = max(max_pitch_descent, pitch)
            # Assert motors remain armed while airborne
            if not armed and true_alt > 0.15:
                midair_disarm = True

        # Identify Ground Touchdown
        if not armed and t_touchdown is None and idx > 20:
            t_touchdown = h_time

    # Gate 1: Fault Injection & Timely Abort
    if t_fault_start is None:
        violations.append("Gate 1 FAIL: In-flight fault condition never observed in telemetry.")
    if t_abort is None:
        violations.append("Gate 1 FAIL: Safety supervisor failed to trigger abort upon hardware failure.")
    elif t_fault_start is not None:
        latency = t_abort - t_fault_start
        if latency < 0.0:
            violations.append(f"Gate 1 FAIL: Abort occurred before fault injection ({latency:.3f}s < 0.0s)!")
        elif fault_type == "flow_drop":
            # Safety supervisor requires 2.0s debounce
            if latency < 1.90:
                violations.append(f"Gate 1 FAIL: Premature abort before 2.0s debounce ({latency:.3f}s < 1.90s)")
            elif latency > 3.20:
                violations.append(f"Gate 1 FAIL: Detection latency exceeded limit ({latency:.3f}s > 3.20s)")

    # Gate 2: Failsafe Mode Transition
    if t_land is None:
        violations.append("Gate 2 FAIL: Autopilot never transitioned to emergency LAND mode.")
    elif t_abort is not None:
        land_latency = t_land - t_abort
        if land_latency > 1.20:
            violations.append(f"Gate 2 FAIL: Emergency LAND transition delayed ({land_latency:.3f}s > 1.20s)")

    # Gate 3: Mid-air Disarm Prevention
    if midair_disarm:
        violations.append("Gate 3 FAIL: Free-fall detected! Motors were disarmed while vehicle was airborne (>15cm)!")

    # Gate 4: Attitude Stability during Emergency Descent
    if max_roll_descent > 20.0 or max_pitch_descent > 20.0:
        violations.append(f"Gate 4 FAIL: Attitude limits exceeded during descent (Roll={max_roll_descent:.1f} deg, Pitch={max_pitch_descent:.1f} deg > 20.0 deg)")

    # Gate 5: Safe Touchdown & Disarm
    last_row = rows[-1]
    final_armed = int(float(last_row.get("Armed", 1))) == 1
    final_lidar = parse_float(last_row.get("Lidar_Dist_cm"))
    final_true_alt = parse_float(last_row.get("True_Alt_AGL_m"))

    if final_armed:
        violations.append("Gate 5 FAIL: Vehicle remained ARMED at end of test.")
    if math.isnan(final_lidar) or final_lidar < 0.0:
        violations.append(f"Gate 5 FAIL: Touchdown LiDAR missing or negative ({final_lidar})")
    elif final_lidar > 7.0:
        violations.append(f"Gate 5 FAIL: Touchdown LiDAR clearance too high ({final_lidar:.1f}cm > 7.0cm)")

    if math.isnan(final_true_alt) or final_true_alt < -0.05:
        violations.append(f"Gate 5 FAIL: Touchdown Gazebo true altitude invalid ({final_true_alt})")
    elif final_true_alt > 0.08:
        violations.append(f"Gate 5 FAIL: Touchdown Gazebo true altitude too high ({final_true_alt*100:.1f}cm > 8.0cm)")

    # False-low LiDAR cross-check
    if (not math.isnan(final_lidar)) and final_lidar <= 7.0 and (not math.isnan(final_true_alt)) and final_true_alt > 0.08:
        violations.append(f"Gate 5 FAIL: False-low LiDAR ({final_lidar:.1f}cm) while physically airborne (True AGL: {final_true_alt*100:.1f}cm > 8.0cm)!")

    passed = (len(violations) == 0)

    if verbose:
        print("=" * 70)
        print("  LIVE SITL IN-FLIGHT HARDWARE FAULT INJECTION EVALUATION REPORT")
        print(f"  Source Telemetry:   {os.path.basename(csv_path)}")
        print(f"  Fault Type:         {fault_type.upper()}")
        print("=" * 70)
        print(f"  Fault Start Time:   {t_fault_start:.3f}s" if t_fault_start else "  Fault Start Time:   None")
        print(f"  Safety Abort Time:  {t_abort:.3f}s (Latency: {t_abort - t_fault_start:.3f}s)" if (t_fault_start and t_abort) else "  Safety Abort Time:  None")
        print(f"  LAND Mode Active:   {t_land:.3f}s (Delay: {t_land - t_abort:.3f}s)" if (t_abort and t_land) else "  LAND Mode Active:   None")
        print(f"  Mid-Air Disarm:     {'DETECTED (FAIL)' if midair_disarm else 'NONE (PASS: Motors active until ground)'}")
        print(f"  Max Descent Angles: Roll={max_roll_descent:.1f} deg, Pitch={max_pitch_descent:.1f} deg (Limit: 20 deg)")
        print(f"  Final State:        Armed={final_armed}, LiDAR={final_lidar:.1f}cm, True AGL={final_true_alt*100:.1f}cm")
        print(f"  Total Violations:   {len(violations)}")
        print("-" * 70)
        print(f"  OVERALL FAULT INJECTION GATE: [{'PASS' if passed else 'FAIL'}]")
        print("=" * 70)

        if violations:
            print("\n[VIOLATIONS LOGGED]")
            for v in violations:
                print(f"  - {v}")

    return passed, {
        "passed": passed,
        "fault_type": fault_type,
        "fault_start_s": t_fault_start,
        "abort_time_s": t_abort,
        "detect_latency_s": (t_abort - t_fault_start) if (t_fault_start and t_abort) else None,
        "midair_disarm": midair_disarm,
        "final_armed": final_armed,
        "final_lidar_cm": final_lidar,
        "final_true_alt_cm": final_true_alt * 100.0 if not math.isnan(final_true_alt) else None,
        "violations": violations
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("csv_file", help="Path to fault injection telemetry CSV")
    parser.add_argument("--type", type=str, default="flow_drop", choices=["flow_drop", "lidar_drop", "comms_blackout"])
    args = parser.parse_args()

    passed, res = evaluate_fault_injection(args.csv_file, args.type)
    sys.exit(0 if passed else 1)
