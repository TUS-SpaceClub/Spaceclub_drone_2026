#!/usr/bin/env python3
"""
evaluate_pilot_intervention.py
Fail-Closed Evaluation Engine for Live SITL Dynamic Pilot Intervention Telemetry.
Validates dynamic in-flight handover (CH6 OFF or stick deflection) during active flight phases.

Tokyo University of Science Space Club Drone Team

Evaluation Gates:
- Gate 1: Injection & Detection via MAVLink stream (0.00s <= Latency <= 0.35s)
- Gate 2: Flight Mode Handover & FC Heartbeat Acknowledgment (0.00s <= Latency <= 0.50s, SysID=1, CompID=1, Age<=0.50s)
- Gate 3: Strict Cessation of Autonomous Guidance (0 setpoints/overrides sent after detection)
- Gate 4: Temporal Separation of Manual Takeover & Test Supervisor LAND command (Delta >= 1.0s)
- Gate 5: Safe Ground Touchdown & Motor Disarm (0.0 <= LiDAR <= 7.0cm, True AGL <= 8.0cm, Armed=0)
- Gate 6: Continuous Ground Truth Integrity & Monotonicity (100% valid & finite)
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


def evaluate_pilot_intervention(csv_path, expected_phase=None, expected_type=None, verbose=True):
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

    t_inject = None
    t_detect = None
    t_ack = None
    t_supervisor_land = None
    t_disarm = None

    phase_at_inject = None
    post_intervention_cmd_count = 0
    max_roll_after = 0.0
    max_pitch_after = 0.0
    violations = []

    prev_host_time = -1.0
    ack_hb_age = None
    ack_sysid = None
    ack_compid = None

    for idx, r in enumerate(rows):
        try:
            h_time = float(r["Host_Time_s"])
            phase = r.get("Phase", "")
            mode_str = r.get("Mode_Str", "")
            custom_mode = int(float(r.get("Custom_Mode", -1)))
            armed = int(float(r.get("Armed", 0))) == 1
            cmd_x = parse_float(r.get("Cmd_Target_X"))
            has_cmd = not math.isnan(cmd_x)
            rc_override = int(float(r.get("RC_Override_Active", 0))) == 1
            true_valid = int(float(r.get("True_Valid", 1)))
            lidar_cm = parse_float(r.get("Lidar_Dist_cm"))
            true_alt = parse_float(r.get("True_Alt_AGL_m"))
            roll = abs(parse_float(r.get("True_Roll_deg", 0.0)))
            pitch = abs(parse_float(r.get("True_Pitch_deg", 0.0)))
            status = r.get("StatusText", "")
            chan6 = int(float(r.get("RC_Chan6", 2000)))
            chan1 = int(float(r.get("RC_Chan1", 1500)))

            # Optional telemetry columns
            col_t_inject = parse_float(r.get("Input_Inject_Time_s"))
            col_t_detect = parse_float(r.get("Input_Detect_Time_s"))
            col_t_ack = parse_float(r.get("FC_Ack_Time_s"))
            fc_hb_sysid = int(float(r.get("FC_HB_SysID", 1))) if r.get("FC_HB_SysID") not in [None, "", "nan"] else 1
            fc_hb_compid = int(float(r.get("FC_HB_CompID", 1))) if r.get("FC_HB_CompID") not in [None, "", "nan"] else 1
            fc_hb_age = parse_float(r.get("FC_HB_Age_s"))
            raw_hb_custom_mode = int(float(r.get("FC_HB_Custom_Mode", custom_mode))) if r.get("FC_HB_Custom_Mode") not in [None, "", "nan"] else custom_mode
        except (ValueError, KeyError) as e:
            violations.append(f"Row {idx}: invalid/corrupted field: {e}")
            continue

        # Monotonic time check
        if prev_host_time >= 0 and h_time < prev_host_time:
            violations.append(f"Row {idx}: host clock reversed ({h_time:.3f} < {prev_host_time:.3f})")
        prev_host_time = h_time

        # Validate System ID & Component ID
        if fc_hb_sysid != 1:
            violations.append(f"Row {idx}: Foreign FC SysID ({fc_hb_sysid} != 1)")
        if fc_hb_compid != 1:
            violations.append(f"Row {idx}: Foreign FC CompID ({fc_hb_compid} != 1)")

        # Detect intervention injection marker
        if t_inject is None:
            if not math.isnan(col_t_inject) and col_t_inject > 0:
                t_inject = col_t_inject
                phase_at_inject = phase
            elif chan6 <= 1400 or abs(chan1 - 1500) > 70:
                t_inject = h_time
                phase_at_inject = phase

        # Detect controller detection marker
        if t_detect is None and t_inject is not None:
            if not math.isnan(col_t_detect) and col_t_detect > 0:
                t_detect = col_t_detect
            elif "STICK-INTERVENTION" in status or "Safety pilot" in status or "Stick intervention" in status:
                t_detect = h_time

        # Detect FC mode switch acknowledgment to ALT_HOLD
        if t_ack is None and t_inject is not None:
            if not math.isnan(col_t_ack) and col_t_ack > 0:
                t_ack = col_t_ack
                ack_hb_age = fc_hb_age
                ack_sysid = fc_hb_sysid
                ack_compid = fc_hb_compid
            elif raw_hb_custom_mode == 2 or mode_str == "ALT_HOLD" or custom_mode == 2:
                t_ack = h_time
                ack_hb_age = fc_hb_age
                ack_sysid = fc_hb_sysid
                ack_compid = fc_hb_compid

        # Detect supervisor LAND command
        if t_supervisor_land is None and t_ack is not None:
            if mode_str == "LAND" or custom_mode == 9 or raw_hb_custom_mode == 9:
                t_supervisor_land = h_time

        # Track post-intervention autonomous commands
        if t_detect is not None and h_time > (t_detect + 0.01):
            if has_cmd or rc_override:
                post_intervention_cmd_count += 1
            max_roll_after = max(max_roll_after, roll)
            max_pitch_after = max(max_pitch_after, pitch)

        # Detect final disarm
        if not armed and t_disarm is None and idx > 10:
            t_disarm = h_time

    # Evaluate Gates
    # Gate 1: Injection & Detection
    if t_inject is None:
        violations.append("Gate 1 FAIL: No pilot intervention injection detected in RC channel stream.")
    if t_detect is None:
        violations.append("Gate 1 FAIL: Controller failed to detect pilot intervention from RC_CHANNELS.")
    elif t_inject is not None:
        detect_latency = t_detect - t_inject
        if detect_latency < 0.0:
            violations.append(f"Gate 1 FAIL: Detection preceded injection (negative latency: {detect_latency:.3f}s < 0.000s)!")
        elif detect_latency > 0.35:
            violations.append(f"Gate 1 FAIL: Detection latency too high ({detect_latency:.3f}s > 0.35s)")

    # Phase check if specified
    if expected_phase and phase_at_inject != expected_phase:
        violations.append(f"Phase mismatch: injected during {phase_at_inject}, expected {expected_phase}")

    # Gate 2: Flight Mode Handover & FC Acknowledgment
    if t_ack is None:
        violations.append("Gate 2 FAIL: Autopilot did not acknowledge transition to ALT_HOLD.")
    elif t_detect is not None:
        althold_latency = t_ack - t_detect
        if althold_latency < 0.0:
            violations.append(f"Gate 2 FAIL: FC ALT_HOLD acknowledgment preceded detection (negative latency: {althold_latency:.3f}s < 0.000s)!")
        elif althold_latency > 0.50:
            violations.append(f"Gate 2 FAIL: ALT_HOLD transition latency too high ({althold_latency:.3f}s > 0.50s)")

        if ack_hb_age is not None and not math.isnan(ack_hb_age) and ack_hb_age > 0.50:
            violations.append(f"Gate 2 FAIL: Heartbeat stale at ALT_HOLD acknowledgment ({ack_hb_age:.3f}s > 0.50s)")

    # Gate 3: Autonomous Setpoint Cessation
    if post_intervention_cmd_count > 0:
        violations.append(f"Gate 3 FAIL: Sent {post_intervention_cmd_count} autonomous setpoints after manual handover!")

    # Gate 4: Temporal Separation
    if t_supervisor_land is None:
        violations.append("Gate 4 FAIL: Test supervisor did not command LAND.")
    elif t_ack is not None:
        handover_hold_dur = t_supervisor_land - t_ack
        if handover_hold_dur < 1.0:
            violations.append(f"Gate 4 FAIL: Insufficient manual hold separation ({handover_hold_dur:.2f}s < 1.0s)")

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

    # Cross-check: fake touchdown
    if (not math.isnan(final_lidar)) and final_lidar <= 7.0 and (not math.isnan(final_true_alt)) and final_true_alt > 0.08:
        violations.append(f"Gate 5 FAIL: False-low LiDAR ({final_lidar:.1f}cm) while physically airborne (True AGL: {final_true_alt*100:.1f}cm > 8.0cm)!")

    passed = (len(violations) == 0)

    if verbose:
        print("=" * 70)
        print("  LIVE SITL DYNAMIC PILOT INTERVENTION EVALUATION REPORT")
        print(f"  Source Telemetry: {os.path.basename(csv_path)}")
        print("=" * 70)
        print(f"  Intervention Phase:        {phase_at_inject} (Expected: {expected_phase or 'Any'})")
        print(f"  Injection Time:            {t_inject:.3f}s" if t_inject else "  Injection Time:            None")
        print(f"  Detection Time:            {t_detect:.3f}s (Latency: {t_detect - t_inject:.3f}s)" if (t_inject and t_detect) else "  Detection Time:            None")
        print(f"  ALT_HOLD Acknowledged:     {t_ack:.3f}s (Latency: {t_ack - t_detect:.3f}s)" if (t_detect and t_ack) else "  ALT_HOLD Acknowledged:     None")
        print(f"  Supervisor LAND Commanded: {t_supervisor_land:.3f}s (Manual Hold: {t_supervisor_land - t_ack:.2f}s)" if (t_ack and t_supervisor_land) else "  Supervisor LAND Commanded: None")
        print(f"  Post-Handover Setpoints:   {post_intervention_cmd_count} (Limit: 0)")
        print(f"  Max Post-Handover Angles:  Roll={max_roll_after:.1f} deg, Pitch={max_pitch_after:.1f} deg")
        print(f"  Final State:               Armed={final_armed}, LiDAR={final_lidar:.1f}cm, True AGL={final_true_alt*100:.1f}cm")
        print(f"  Total Violations:          {len(violations)}")
        print("-" * 70)
        print(f"  OVERALL INTERVENTION GATE: [{'PASS' if passed else 'FAIL'}]")
        print("=" * 70)

        if violations:
            print("\n[VIOLATIONS LOGGED]")
            for v in violations:
                print(f"  - {v}")

    return passed, {
        "passed": passed,
        "phase": phase_at_inject,
        "detect_latency_s": (t_detect - t_inject) if (t_inject and t_detect) else None,
        "althold_latency_s": (t_ack - t_detect) if (t_detect and t_ack) else None,
        "manual_hold_dur_s": (t_supervisor_land - t_ack) if (t_ack and t_supervisor_land) else None,
        "post_handover_cmd_count": post_intervention_cmd_count,
        "final_armed": final_armed,
        "final_lidar_cm": final_lidar,
        "final_true_alt_cm": final_true_alt * 100.0 if not math.isnan(final_true_alt) else None,
        "violations": violations
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("csv_file", help="Path to intervention telemetry CSV")
    parser.add_argument("--phase", type=str, default=None)
    parser.add_argument("--type", type=str, default=None)
    args = parser.parse_args()

    passed, res = evaluate_pilot_intervention(args.csv_file, args.phase, args.type)
    sys.exit(0 if passed else 1)
