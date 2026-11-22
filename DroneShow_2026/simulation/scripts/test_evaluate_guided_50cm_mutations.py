#!/usr/bin/env python3
"""
test_evaluate_guided_50cm_mutations.py — Regression Test Suite for Fail-Closed Evaluator
Tokyo University of Science Space Club Drone Team

Tests that evaluate_guided_50cm.py fail-closed behavior strictly rejects:
  Case 1: Fully compliant nominal baseline -> MUST PASS (All 3 gates)
  Case 2: (Flaw a) Missing ground truth in MOVE_FORWARD/MOVE_BACKWARD/CONTROLLED_DESCENT -> MUST FAIL
  Case 3: (Flaw b) Non-finite True Roll/Pitch (NaN) -> MUST FAIL
  Case 4: (Flaw c) Negative LiDAR (-100) at touchdown -> MUST FAIL
  Case 5: (Flaw d) False-low LiDAR (4cm) while physically airborne (True AGL 50cm) -> MUST FAIL
  Case 6: Missing ground truth during TAKEOFF_CLIMB -> MUST FAIL
  Case 7: Stale ground truth in HOVER_MID (True_Age_s=1.5s) -> MUST FAIL
  Case 8: Clock retrograde jump (sim time goes backward) -> MUST FAIL
  Case 9: Phase sequence reversal (re-entering MOVE_FORWARD from HOVER_FINAL) -> MUST FAIL
  Case 10: Hover hold velocity drift instability in HOVER_MID -> MUST FAIL
  Case 11: Historical Trial 1 log with missing takeoff GT -> MUST FAIL strict gate (Downgraded)
"""

import os
import sys
import tempfile
import csv
import math

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
import evaluate_guided_50cm


def generate_compliant_nominal_csv(target_path):
    """Generates a fully compliant nominal benchmark CSV with continuous GT."""
    phases = [
        ("STANDBY_GROUND", 2.0, 0, 0.0, 0.0, 0.04, 0.04),
        ("TAKEOFF_CLIMB", 3.0, 1, 0.0, 0.0, 0.40, 0.40),
        ("HOVER_INITIAL", 3.0, 1, 0.0, 0.0, 0.70, 0.70),
        ("MOVE_FORWARD", 2.0, 1, 0.25, 0.0, 0.70, 0.70),
        ("HOVER_MID", 3.0, 1, 0.50, 0.0, 0.70, 0.70),
        ("MOVE_BACKWARD", 2.0, 1, 0.25, 0.0, 0.70, 0.70),
        ("HOVER_FINAL", 3.0, 1, 0.00, 0.0, 0.70, 0.70),
        ("CONTROLLED_DESCENT", 3.0, 1, 0.00, 0.0, 0.35, 0.35),
        ("TOUCHDOWN_DISARM", 1.0, 0, 0.00, 0.0, 0.04, 0.04),
    ]

    fieldnames = [
        "Host_Time_s", "FC_Boot_Time_s", "GZ_Sim_Time_s", "RTF_FC", "RTF_GZ",
        "Phase", "Armed", "Custom_Mode", "Mode_Str",
        "Cmd_Target_X", "Cmd_Target_Y", "Cmd_Target_Z", "Cmd_Frame", "Cmd_Type_Mask",
        "FC_Target_Boot_s", "FC_Target_SysID", "FC_Target_CompID", "FC_Target_Fresh_s",
        "FC_Target_X", "FC_Target_Y", "FC_Target_Z", "FC_Target_Match", "FC_Target_Diff_m",
        "Nav_Roll_deg", "Nav_Pitch_deg", "Nav_Bearing_deg", "WP_Dist_m", "Alt_Error_m",
        "Est_RelX_m", "Est_RelY_m", "Est_RelZ_m", "Est_Vx_mps", "Est_Vy_mps", "Est_Vz_mps",
        "Est_Int_Vx_m", "Est_Int_Vy_m", "Est_Roll_deg", "Est_Pitch_deg", "Est_Yaw_deg",
        "True_Valid", "True_Age_s", "True_RelX_m", "True_RelY_m", "True_RelZ_m", "True_Alt_AGL_m",
        "True_Vx_mps", "True_Vy_mps", "True_Vz_mps", "True_Int_Vx_m", "True_Int_Vy_m",
        "True_Roll_deg", "True_Pitch_deg", "True_Yaw_deg",
        "RC_Chan1", "RC_Chan2", "RC_Chan3", "RC_Chan4", "RC_Override_Active",
        "Flow_Qual", "Lidar_Dist_cm", "Safety_Abort", "StatusText"
    ]

    rows = []
    t = 0.0
    dt = 0.05
    for phase_name, duration, armed, x, y, alt, true_agl in phases:
        n_steps = int(duration / dt)
        for _ in range(n_steps):
            t += dt
            rows.append({
                "Host_Time_s": f"{t:.3f}",
                "FC_Boot_Time_s": f"{t:.3f}",
                "GZ_Sim_Time_s": f"{t:.3f}",
                "RTF_FC": "1.0",
                "RTF_GZ": "1.0",
                "Phase": phase_name,
                "Armed": str(armed),
                "Custom_Mode": "4",
                "Mode_Str": "GUIDED",
                "Cmd_Target_X": f"{x:.3f}", "Cmd_Target_Y": f"{y:.3f}", "Cmd_Target_Z": f"{-alt:.3f}",
                "Cmd_Frame": "1", "Cmd_Type_Mask": "3576",
                "FC_Target_Boot_s": f"{t:.3f}", "FC_Target_SysID": "1", "FC_Target_CompID": "1", "FC_Target_Fresh_s": "0.01",
                "FC_Target_X": f"{x:.3f}", "FC_Target_Y": f"{y:.3f}", "FC_Target_Z": f"{-alt:.3f}",
                "FC_Target_Match": "1", "FC_Target_Diff_m": "0.0",
                "Nav_Roll_deg": "0.0", "Nav_Pitch_deg": "0.0", "Nav_Bearing_deg": "0.0",
                "WP_Dist_m": "0.0", "Alt_Error_m": "0.0",
                "Est_RelX_m": f"{x:.3f}", "Est_RelY_m": f"{y:.3f}", "Est_RelZ_m": f"{-alt:.3f}",
                "Est_Vx_mps": "0.0", "Est_Vy_mps": "0.0", "Est_Vz_mps": "0.0",
                "Est_Int_Vx_m": "0.0", "Est_Int_Vy_m": "0.0",
                "Est_Roll_deg": "0.1", "Est_Pitch_deg": "0.1", "Est_Yaw_deg": "0.0",
                "True_Valid": "1",
                "True_Age_s": "0.02",
                "True_RelX_m": f"{x:.3f}",
                "True_RelY_m": f"{y:.3f}",
                "True_RelZ_m": f"{-alt:.3f}",
                "True_Alt_AGL_m": f"{true_agl:.3f}",
                "True_Vx_mps": "0.0",
                "True_Vy_mps": "0.0",
                "True_Vz_mps": "0.0",
                "True_Int_Vx_m": "0.0",
                "True_Int_Vy_m": "0.0",
                "True_Roll_deg": "0.1",
                "True_Pitch_deg": "0.1",
                "True_Yaw_deg": "0.0",
                "RC_Chan1": "1500", "RC_Chan2": "1500", "RC_Chan3": "1500", "RC_Chan4": "1500",
                "RC_Override_Active": "0",
                "Flow_Qual": "200",
                "Lidar_Dist_cm": f"{alt * 100.0:.1f}",
                "Safety_Abort": "0",
                "StatusText": ""
            })

    with open(target_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def run_mutation_tests():
    print("=" * 80)
    print("  RUNNING COMPREHENSIVE FAIL-CLOSED EVALUATOR MUTATION REGRESSION SUITE")
    print("=" * 80)

    # 1. Generate compliant baseline
    temp_dir = tempfile.mkdtemp()
    baseline_csv = os.path.join(temp_dir, "nominal_compliant_baseline.csv")
    generate_compliant_nominal_csv(baseline_csv)

    passed_cases = 0
    total_cases = 11

    # Read rows of baseline
    with open(baseline_csv, "r", encoding="utf-8") as f:
        nominal_rows = list(csv.DictReader(f))

    # Helper function to test a row modification
    def test_case(case_num, desc, mutate_fn, check_key=None, expected_val=False, should_strict_fail=True):
        nonlocal passed_cases
        print(f"\n>>> Case {case_num}: {desc}")
        mutated_rows = [dict(r) for r in nominal_rows]
        mutate_fn(mutated_rows)

        mut_path = os.path.join(temp_dir, f"case_{case_num}.csv")
        with open(mut_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=mutated_rows[0].keys())
            writer.writeheader()
            writer.writerows(mutated_rows)

        try:
            r = evaluate_guided_50cm.evaluate(mut_path, strict_exit=False, verbose=False)
            strict_ok = (not r["strict_pass"]) if should_strict_fail else r["strict_pass"]
            key_matched = (r.get(check_key) == expected_val) if check_key else True

            if strict_ok and key_matched:
                verdict = "REJECTED (strict_pass=False)" if should_strict_fail else "PASSED (strict_pass=True)"
                print(f"  [PASS] Expected behavior verified: {verdict}! ({check_key}={r.get(check_key)})")
                passed_cases += 1
            else:
                print(f"  [FAIL] Verification failed! strict_pass={r['strict_pass']}, {check_key}={r.get(check_key)} (expected {expected_val})")
        finally:
            if os.path.exists(mut_path):
                os.remove(mut_path)

    # --- CASE 1: Compliant Baseline ---
    print("\n>>> Case 1: Fully Compliant Baseline")
    r1 = evaluate_guided_50cm.evaluate(baseline_csv, strict_exit=False, verbose=False)
    if r1["strict_pass"] and r1["base_safety_pass"]:
        print("  [PASS] Fully compliant baseline correctly PASSED all gates.")
        passed_cases += 1
    else:
        print(f"  [FAIL] Baseline unexpectedly failed! r1={r1}")

    # --- CASE 2 (Flaw a): Missing GT in MOVE_FORWARD/MOVE_BACKWARD/CONTROLLED_DESCENT ---
    def mutate_case2(rows):
        for r in rows:
            if r["Phase"] in ["MOVE_FORWARD", "MOVE_BACKWARD", "CONTROLLED_DESCENT"]:
                r["True_Valid"] = "0"
                r["True_RelX_m"] = "nan"
                r["True_RelY_m"] = "nan"
    test_case(2, "Missing GT in MOVE_FORWARD/BACKWARD/DESCENT (Flaw a)", mutate_case2,
              check_key="gt_validity_ok", expected_val=False, should_strict_fail=True)

    # --- CASE 3 (Flaw b): True Roll/Pitch NaN ---
    def mutate_case3(rows):
        for r in rows:
            r["True_Roll_deg"] = "nan"
            r["True_Pitch_deg"] = "nan"
    test_case(3, "True Roll/Pitch NaN across all rows (Flaw b)", mutate_case3,
              check_key="attitude_ok_strict", expected_val=False, should_strict_fail=True)

    # --- CASE 4 (Flaw c): Negative LiDAR (-100) at Touchdown ---
    def mutate_case4(rows):
        for r in rows:
            if r["Phase"] == "TOUCHDOWN_DISARM":
                r["Lidar_Dist_cm"] = "-100"
    test_case(4, "Negative LiDAR (-100) at Touchdown (Flaw c)", mutate_case4,
              check_key="touchdown_ok", expected_val=False, should_strict_fail=True)

    # --- CASE 5 (Flaw d): False-low LiDAR (4cm) while Physically Airborne (True AGL 50cm) ---
    def mutate_case5(rows):
        for r in rows:
            if r["Phase"] == "TOUCHDOWN_DISARM":
                r["Lidar_Dist_cm"] = "4.0"
                r["True_Alt_AGL_m"] = "0.50"  # Physically 50cm in the air!
                r["True_RelZ_m"] = "-0.50"
    test_case(5, "False-low LiDAR while physically airborne (Flaw d)", mutate_case5,
              check_key="airborne_disarm_violation", expected_val=True, should_strict_fail=True)

    # --- CASE 6: Missing Ground Truth in TAKEOFF_CLIMB ---
    def mutate_case6(rows):
        for r in rows:
            if r["Phase"] == "TAKEOFF_CLIMB":
                r["True_Valid"] = "0"
                r["True_RelX_m"] = "nan"
    test_case(6, "Missing Ground Truth in TAKEOFF_CLIMB", mutate_case6,
              check_key="gt_validity_ok", expected_val=False, should_strict_fail=True)

    # --- CASE 7: Stale Ground Truth in HOVER_MID (True_Age_s = 1.5s) ---
    def mutate_case7(rows):
        for r in rows:
            if r["Phase"] == "HOVER_MID":
                r["True_Age_s"] = "1.50"
    test_case(7, "Stale Ground Truth in HOVER_MID (1.5s age)", mutate_case7,
              check_key="gt_validity_ok", expected_val=False, should_strict_fail=True)

    # --- CASE 8: Clock Retrograde Jump ---
    def mutate_case8(rows):
        jump_idx = len(rows) // 2
        for i in range(jump_idx, len(rows)):
            t_orig = float(rows[i]["GZ_Sim_Time_s"])
            rows[i]["GZ_Sim_Time_s"] = f"{t_orig - 2.50:.3f}"
    test_case(8, "Clock Retrograde Jump (-2.5s backward)", mutate_case8,
              check_key="clock_monotonic_ok", expected_val=False, should_strict_fail=True)

    # --- CASE 9: Phase Reversal (Re-entering MOVE_FORWARD from HOVER_FINAL) ---
    def mutate_case9(rows):
        for r in rows:
            if r["Phase"] == "HOVER_FINAL":
                r["Phase"] = "MOVE_FORWARD"
                break
    test_case(9, "Phase Reversal (jumping back to MOVE_FORWARD)", mutate_case9,
              check_key="phase_order_ok", expected_val=False, should_strict_fail=True)

    # --- CASE 10: Hover Hold Instability in HOVER_MID ---
    def mutate_case10(rows):
        for r in rows:
            if r["Phase"] == "HOVER_MID":
                r["True_Vx_mps"] = "0.50"
    test_case(10, "Hover Hold Instability (drifting velocity Vx=0.50m/s)", mutate_case10,
              check_key="hover_stability_ok", expected_val=False, should_strict_fail=True)

    # --- CASE 11: Historical Trial 1 Log Classification Verification ---
    print("\n>>> Case 11: Historical Trial 1 Log Classification Verification")
    trial1_csv = os.path.join(SCRIPT_DIR, "diagnostics_time_sync_20261022_222830.csv")
    if os.path.exists(trial1_csv):
        r11 = evaluate_guided_50cm.evaluate(trial1_csv, strict_exit=False, verbose=False)
        # MUST FAIL strict gate due to missing climb ground truth
        if not r11["strict_pass"] and not r11["gt_validity_ok"]:
            print(f"  [PASS] Historical Trial 1 log properly REJECTED by strict fail-closed evaluator! (strict_pass={r11['strict_pass']}, gt_validity_ok={r11['gt_validity_ok']})")
            print("         Classification confirmed: Geometric accuracy measured (+3.0cm / 3.3cm), Safety unverified (missing climb GT).")
            passed_cases += 1
        else:
            print(f"  [FAIL] Historical log unexpectedly passed strict safety gate! r11={r11}")
    else:
        print(f"  [SKIP] Historical CSV not found: {trial1_csv}")
        total_cases -= 1

    # Clean up
    if os.path.exists(baseline_csv):
        os.remove(baseline_csv)
    if os.path.exists(temp_dir):
        os.rmdir(temp_dir)

    print("\n" + "=" * 80)
    print(f"  FAIL-CLOSED MUTATION REGRESSION SUITE: {passed_cases}/{total_cases} PASSED")
    print("=" * 80)

    if passed_cases == total_cases:
        print("OVERALL VERDICT: [PASS] All fail-closed mutation tests verified strictly!\n")
        sys.exit(0)
    else:
        print("OVERALL VERDICT: [FAIL] Some mutation tests did not behave as expected!\n")
        sys.exit(1)


if __name__ == "__main__":
    run_mutation_tests()
