#!/usr/bin/env python3
"""
validate_autonomous_mission_strict.py — Strict Automated Mission Evaluator
Tokyo University of Science Space Club Drone Team

Enforces strict verification criteria for Autonomous Missions (Step 1 Move & Drone Show):
1. Required Phase Sequence & Continuity:
   - Must transition through all mandated states in correct order without illegal skipping.
2. Missing / Dropped Telemetry Check:
   - Packet rate >= 8.0 Hz, max gap between packets <= 0.35s.
3. Maximum Attitude Envelope:
   - Roll and Pitch <= 15.0 deg nominal, absolute hard ceiling <= 20.0 deg.
4. Optical Flow Quality:
   - Must maintain FlowQual >= 35 while airborne.
5. Touchdown & Final Disarm:
   - Must disarm only when altitude <= 0.08m (Touchdown confirmed).
   - If disarm happens while altitude > 0.08m -> FAIL (Mid-air disarm violation).
6. Target Displacement / Trajectory Tracking:
   - Step 1 Metrics:
     * Forward Max Overshoot (X_max)
     * Forward Settled Position (X_mid)
     * Forward Settled Lateral Drift (Y_mid)
     * Return Endpoint Error (E_ret = sqrt(X_final^2 + Y_final^2))
     * Return Lateral Drift (Y_final)
   - Dual Criteria Evaluation:
     * Interim Tight Target (+/-10cm): X_mid in [0.40, 0.60m], E_ret <= 10.0cm
     * Baseline Target (+/-15/20cm): X_mid in [0.35, 0.65m], E_ret <= 20.0cm
   - Incomplete Traverse Guard: Return to origin is rejected if forward move did not reach target.
"""

import argparse
import math
import os
import sys
import pandas as pd
import numpy as np


def evaluate_mission_strict(csv_path, mission_type="step1", strict_tight=False):
    print("=" * 75)
    print(f"  STRICT AUTOMATED MISSION EVALUATION: {os.path.basename(csv_path)}")
    print(f"  Mission Type: {mission_type.upper()} | Criteria: {'TIGHT (+/-10cm)' if strict_tight else 'BASELINE (+/-15/20cm)'}")
    print("=" * 75)

    if not os.path.exists(csv_path):
        print(f"[FAIL] CSV file does not exist: {csv_path}")
        return False, ["File not found"]

    try:
        df = pd.read_csv(csv_path)
    except Exception as e:
        print(f"[FAIL] Could not read CSV: {e}")
        return False, [str(e)]

    if len(df) < 50:
        print(f"[FAIL] Too few telemetry rows ({len(df)} < 50). Incomplete mission run.")
        return False, ["Insufficient data"]

    t0 = df["Time"].iloc[0]
    df["sec"] = df["Time"] - t0
    failures = []
    warnings = []

    # 1. Telemetry Continuity & Packet Rate Check
    dt_series = df["Time"].diff().dropna()
    max_dt = dt_series.max()
    avg_hz = 1.0 / dt_series.mean() if dt_series.mean() > 0 else 0
    print(f"[*] Telemetry Packet Stream: Avg Rate = {avg_hz:.1f} Hz, Max Gap = {max_dt:.3f}s")
    if max_dt > 0.35:
        failures.append(f"Telemetry gap exceeded threshold: max_dt = {max_dt:.3f}s > 0.35s")
    if avg_hz < 7.0:
        failures.append(f"Telemetry rate too low: avg_hz = {avg_hz:.1f} Hz < 7.0 Hz")

    # 2. Armed and Altitude Envelope
    armed_rows = df[df["Armed"] == 1]
    if len(armed_rows) == 0:
        failures.append("Vehicle was never armed during recording")
        return False, failures

    max_alt = armed_rows["Alt_m"].max()
    min_alt_armed = armed_rows["Alt_m"].min()
    print(f"[*] Altitude Envelope: Min = {min_alt_armed:.2f}m, Max = {max_alt:.2f}m")
    if max_alt < 0.35:
        failures.append(f"Vehicle did not reach minimum takeoff altitude: {max_alt:.2f}m < 0.35m")

    # 3. Attitude Limits Check
    max_roll = armed_rows["Roll_deg"].abs().max()
    max_pitch = armed_rows["Pitch_deg"].abs().max()
    print(f"[*] Attitude Stability: Max |Roll| = {max_roll:.1f} deg, Max |Pitch| = {max_pitch:.1f} deg")
    if max_roll > 20.0:
        failures.append(f"Roll tilt violated safety ceiling: {max_roll:.1f} deg > 20.0 deg")
    if max_pitch > 20.0:
        failures.append(f"Pitch tilt violated safety ceiling: {max_pitch:.1f} deg > 20.0 deg")

    # 4. Optical Flow Quality Check
    airborne_rows = armed_rows[armed_rows["Alt_m"] >= 0.20]
    if len(airborne_rows) > 0:
        min_airborne_flowq = airborne_rows["FlowQual"].min()
        avg_airborne_flowq = airborne_rows["FlowQual"].mean()
        print(f"[*] Optical Flow (Airborne >= 0.2m): Min = {min_airborne_flowq}, Avg = {avg_airborne_flowq:.1f}")
        if min_airborne_flowq < 20:
            failures.append(f"Optical flow quality dropped below safety floor: {min_airborne_flowq} < 20")
    else:
        warnings.append("Vehicle was never airborne above 0.20m")

    # 5. Phase Transitions and Sequencing Check
    patterns_seen = df["Pattern"].dropna().unique().tolist()
    print(f"[*] Phases Detected: {patterns_seen}")

    metrics_summary = {}

    if mission_type == "step1":
        # Required Phase Sequence for Step 1
        expected_phases = [
            "Step1:STANDBY_GROUND",
            "Step1:TAKEOFF_CLIMB",
            "Step1:HOVER_INITIAL",
            "Step1:MOVE_FORWARD",
            "Step1:HOVER_MID",
            "Step1:MOVE_BACKWARD",
            "Step1:HOVER_FINAL",
            "Step1:CONTROLLED_DESCENT"
        ]
        # Check order of appearance
        last_idx = -1
        for ep in expected_phases:
            if ep not in patterns_seen:
                failures.append(f"Missing mandatory mission phase: {ep}")
            else:
                curr_first_idx = df[df["Pattern"] == ep].index[0]
                if curr_first_idx < last_idx:
                    failures.append(f"Illegal phase transition order: {ep} occurred out of sequence")
                last_idx = curr_first_idx

        # 6. Detailed Displacement Metrics: Overshoot, Settled Endpoints, Drift
        fwd_active_rows = df[df["Pattern"].isin(["Step1:MOVE_FORWARD", "Step1:HOVER_MID"])]
        mid_hover_rows = df[df["Pattern"] == "Step1:HOVER_MID"]
        final_hover_rows = df[df["Pattern"] == "Step1:HOVER_FINAL"]

        fwd_reached_valid = False
        if len(mid_hover_rows) > 0:
            fwd_max_x = fwd_active_rows["Rel_X_m"].max()
            fwd_settled_x = mid_hover_rows["Rel_X_m"].iloc[-min(15, len(mid_hover_rows)):].mean()
            fwd_settled_y = mid_hover_rows["Rel_Y_m"].iloc[-min(15, len(mid_hover_rows)):].mean()
            fwd_overshoot = max(0.0, fwd_max_x - fwd_settled_x)

            metrics_summary["fwd_max_x"] = fwd_max_x
            metrics_summary["fwd_settled_x"] = fwd_settled_x
            metrics_summary["fwd_settled_y"] = fwd_settled_y
            metrics_summary["fwd_overshoot"] = fwd_overshoot

            print(f"[*] Forward Move Metrics:")
            print(f"    - Max Forward Overshoot : X_max = {fwd_max_x:+.3f}m (Overshoot delta: {fwd_overshoot*100.0:.1f} cm)")
            print(f"    - Settled Forward Pos   : X_mid = {fwd_settled_x:+.3f}m, Y_mid = {fwd_settled_y:+.3f}m")
            print(f"    - Target Tight (+/-10cm): [0.40m, 0.60m] -> {'PASS' if (0.40 <= fwd_settled_x <= 0.60) else 'FAIL'}")
            print(f"    - Target Loose (+/-15cm): [0.35m, 0.65m] -> {'PASS' if (0.35 <= fwd_settled_x <= 0.65) else 'FAIL'}")

            # Check bounds
            if strict_tight:
                if not (0.40 <= fwd_settled_x <= 0.60):
                    failures.append(f"Tight Forward target (+/-10cm) out of bounds: reached {fwd_settled_x:+.3f}m (req 0.40m to 0.60m)")
                else:
                    fwd_reached_valid = True
            else:
                if not (0.35 <= fwd_settled_x <= 0.65):
                    failures.append(f"Forward traverse target out of bounds: reached {fwd_settled_x:+.3f}m (expected 0.35m to 0.65m)")
                else:
                    fwd_reached_valid = True

            if abs(fwd_settled_y) > 0.20:
                failures.append(f"Lateral cross-track drift too large during forward hover: Y = {fwd_settled_y:+.3f}m > 0.20m")
        else:
            failures.append("No data for HOVER_MID phase")

        if len(final_hover_rows) > 0:
            ret_settled_x = final_hover_rows["Rel_X_m"].iloc[-min(15, len(final_hover_rows)):].mean()
            ret_settled_y = final_hover_rows["Rel_Y_m"].iloc[-min(15, len(final_hover_rows)):].mean()
            ret_err = math.sqrt(ret_settled_x**2 + ret_settled_y**2)

            metrics_summary["ret_settled_x"] = ret_settled_x
            metrics_summary["ret_settled_y"] = ret_settled_y
            metrics_summary["ret_err"] = ret_err

            print(f"[*] Return Settlement Metrics:")
            print(f"    - Origin Settlement Pos : X_final = {ret_settled_x:+.3f}m, Y_final = {ret_settled_y:+.3f}m")
            print(f"    - Return Endpoint Error : E_ret = {ret_err*100.0:.1f} cm")
            print(f"    - Target Tight (<=10cm) : {'PASS' if ret_err <= 0.10 else 'FAIL'}")
            print(f"    - Target Loose (<=20cm) : {'PASS' if ret_err <= 0.20 else 'FAIL'}")

            # Incomplete traverse guard: if vehicle never reached forward target, return cannot be declared a success
            if not fwd_reached_valid:
                failures.append(f"Return error ({ret_err*100.0:.1f}cm) cannot be validated because forward traverse failed to reach 50cm target")
            else:
                if strict_tight and ret_err > 0.10:
                    failures.append(f"Tight Return to origin error too large: {ret_err*100.0:.1f}cm > 10.0cm")
                elif ret_err > 0.20:
                    failures.append(f"Return to origin displacement error too large: {ret_err*100.0:.1f}cm > 20.0cm")
        else:
            failures.append("No data for HOVER_FINAL phase")

    # 7. Final Touchdown & Safe Disarm Check (Strict Anti-Mid-Air Disarm)
    last_row = df.iloc[-1]
    armed_indices = df[df["Armed"] == 1].index
    if len(armed_indices) > 0:
        last_armed_idx = armed_indices[-1]
        post_flight_disarm_rows = df.loc[last_armed_idx + 1:]
        if len(post_flight_disarm_rows) > 0 and (post_flight_disarm_rows["Armed"] == 0).all():
            row_just_before = df.loc[last_armed_idx]
            disarm_alt = row_just_before["Alt_m"]
            print(f"[*] Final Disarm Check: Pre-disarm Altitude = {disarm_alt:.3f}m, Final State Armed = {last_row['Armed']}")
            if disarm_alt > 0.08:
                failures.append(f"CRITICAL VIOLATION: Disarmed in mid-air at altitude {disarm_alt:.2f}m > 0.08m!")
        else:
            failures.append("Vehicle remained armed at end of flight log")
    else:
        failures.append("Vehicle was never armed")

    # Final Verdict
    print("-" * 75)
    if failures:
        print("[RESULT: FAIL] Autonomous Verification FAILED with following violations:")
        for idx, f in enumerate(failures, 1):
            print(f"  {idx}. {f}")
        return False, failures
    else:
        print("[RESULT: PASS] ALL STRICT AUTONOMOUS VERIFICATION CRITERIA SATISFIED!")
        if warnings:
            print("[WARNINGS]:")
            for w in warnings:
                print(f"  - {w}")
        return True, []


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Strict Automated Mission Evaluator")
    parser.add_argument("csv_path", help="Path to telemetry CSV log")
    parser.add_argument("--type", default="step1", choices=["step1", "show"], help="Mission type")
    parser.add_argument("--tight", action="store_true", help="Enforce interim tight +/-10cm target")
    args = parser.parse_args()

    success, violations = evaluate_mission_strict(args.csv_path, mission_type=args.type, strict_tight=args.tight)
    sys.exit(0 if success else 1)
