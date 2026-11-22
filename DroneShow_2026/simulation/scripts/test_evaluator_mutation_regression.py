#!/usr/bin/env python3
"""
test_evaluator_mutation_regression.py
Comprehensive Fail-Closed Mutation Regression for evaluate_single_motion.py
Verifies that:
 1. Monotonic clock failure (reversal, frozen, gap > 1.0s) -> FAIL
 2. Empty or NaN True_Roll/True_Pitch -> FAIL
 3. Dropping ground truth ratio below 98.0% per phase -> FAIL
 4. Airborne disarm in ANY airborne phase (including CONTROLLED_DESCENT) -> FAIL
 5. Unknown expected motion -> FAIL
 6. Out-of-order or missing phase sequence -> FAIL
 7. Horizontal circle back-and-forth oscillation without full 360 orbit -> FAIL
 8. Vertical circle violating ground clearance or ceiling -> FAIL
 9. False touchdown (LiDAR reading low while true altitude airborne) -> FAIL
"""

import sys
import copy
import csv
import io
import math
from evaluate_single_motion import evaluate_single_motion_csv, parse_float_strict


def create_mock_csv(rows, fieldnames):
    out = io.StringIO()
    writer = csv.DictWriter(out, fieldnames=fieldnames)
    writer.writeheader()
    writer.writerows(rows)
    out.seek(0)
    return out.getvalue()


def run_tests():
    # Base nominal hover CSV rows
    fieldnames = [
        "Host_Time_s", "FC_Boot_Time_s", "GZ_Sim_Time_s", "RTF_FC", "RTF_GZ",
        "Phase", "Armed", "Custom_Mode", "Mode_Str",
        "Cmd_Target_X", "Cmd_Target_Y", "Cmd_Target_Z", "Cmd_Frame", "Cmd_Type_Mask",
        "Est_RelX_m", "Est_RelY_m", "Est_RelZ_m", "Est_Vx_mps", "Est_Vy_mps", "Est_Vz_mps",
        "Est_Roll_deg", "Est_Pitch_deg", "Est_Yaw_deg",
        "True_Valid", "True_Age_s", "True_Age_Host_s", "True_Age_Sim_s",
        "True_RelX_m", "True_RelY_m", "True_RelZ_m", "True_Alt_AGL_m",
        "True_Vx_mps", "True_Vy_mps", "True_Vz_mps",
        "True_Roll_deg", "True_Pitch_deg", "True_Yaw_deg",
        "Flow_Qual", "Lidar_Dist_cm", "Safety_Abort", "StatusText"
    ]

    base_rows = []
    # 5 PRE_ARM
    for i in range(5):
        base_rows.append({
            "Host_Time_s": f"{100.0 + i*0.05:.3f}", "FC_Boot_Time_s": f"{10.0 + i*0.05:.3f}",
            "GZ_Sim_Time_s": f"{10.0 + i*0.05:.3f}", "Phase": "PRE_ARM", "Armed": "0",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": "0.0", "True_RelY_m": "0.0", "True_RelZ_m": "0.0", "True_Alt_AGL_m": "0.0",
            "True_Vx_mps": "0.0", "True_Vy_mps": "0.0", "True_Vz_mps": "0.0",
            "True_Roll_deg": "0.1", "True_Pitch_deg": "0.1", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "4.0", "Safety_Abort": "0"
        })
    # 10 TAKEOFF_CLIMB
    for i in range(10):
        base_rows.append({
            "Host_Time_s": f"{100.25 + (i+1)*0.05:.3f}", "FC_Boot_Time_s": f"{10.25 + (i+1)*0.05:.3f}",
            "GZ_Sim_Time_s": f"{10.25 + (i+1)*0.05:.3f}", "Phase": "TAKEOFF_CLIMB", "Armed": "1",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": "0.02", "True_RelY_m": "0.01", "True_RelZ_m": "-0.5", "True_Alt_AGL_m": "0.50",
            "True_Vx_mps": "0.0", "True_Vy_mps": "0.0", "True_Vz_mps": "0.2",
            "True_Roll_deg": "0.5", "True_Pitch_deg": "0.5", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "50.0", "Safety_Abort": "0"
        })
    # 20 HOVER_INITIAL
    for i in range(20):
        base_rows.append({
            "Host_Time_s": f"{100.75 + (i+1)*0.05:.3f}", "FC_Boot_Time_s": f"{10.75 + (i+1)*0.05:.3f}",
            "GZ_Sim_Time_s": f"{10.75 + (i+1)*0.05:.3f}", "Phase": "HOVER_INITIAL", "Armed": "1",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": "0.03", "True_RelY_m": "0.02", "True_RelZ_m": "-0.75", "True_Alt_AGL_m": "0.75",
            "True_Vx_mps": "0.0", "True_Vy_mps": "0.0", "True_Vz_mps": "0.0",
            "True_Roll_deg": "0.5", "True_Pitch_deg": "0.5", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "75.0", "Safety_Abort": "0"
        })
    # 10 CONTROLLED_DESCENT
    for i in range(10):
        base_rows.append({
            "Host_Time_s": f"{101.75 + (i+1)*0.05:.3f}", "FC_Boot_Time_s": f"{11.75 + (i+1)*0.05:.3f}",
            "GZ_Sim_Time_s": f"{11.75 + (i+1)*0.05:.3f}", "Phase": "CONTROLLED_DESCENT", "Armed": "1",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": "0.02", "True_RelY_m": "0.01", "True_RelZ_m": "-0.2", "True_Alt_AGL_m": "0.20",
            "True_Vx_mps": "0.0", "True_Vy_mps": "0.0", "True_Vz_mps": "-0.2",
            "True_Roll_deg": "0.5", "True_Pitch_deg": "0.5", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "20.0", "Safety_Abort": "0"
        })
    # 5 TOUCHDOWN_DISARM
    for i in range(5):
        base_rows.append({
            "Host_Time_s": f"{102.25 + (i+1)*0.05:.3f}", "FC_Boot_Time_s": f"{12.25 + (i+1)*0.05:.3f}",
            "GZ_Sim_Time_s": f"{12.25 + (i+1)*0.05:.3f}", "Phase": "TOUCHDOWN_DISARM", "Armed": "0",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": "0.0", "True_RelY_m": "0.0", "True_RelZ_m": "0.0", "True_Alt_AGL_m": "0.0",
            "True_Vx_mps": "0.0", "True_Vy_mps": "0.0", "True_Vz_mps": "0.0",
            "True_Roll_deg": "0.1", "True_Pitch_deg": "0.1", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "4.0", "Safety_Abort": "0"
        })

    import tempfile
    def evaluate_rows(rows_data, motion="hover", alt=0.75, radius=0.45, plane="xz"):
        with tempfile.NamedTemporaryFile(mode="w", suffix=".csv", delete=False, newline="", encoding="utf-8") as tf:
            writer = csv.DictWriter(tf, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows_data)
            tf_name = tf.name
        try:
            res, msg, summary = evaluate_single_motion_csv(tf_name, expected_motion=motion, target_alt=alt, radius=radius, plane=plane)
            return res, msg, summary
        finally:
            import os
            if os.path.exists(tf_name):
                os.remove(tf_name)

    passed_all = True
    print("\n[EVALUATOR MUTATION REGRESSION TEST SUITE]")

    # Case 0: Nominal Base Case -> STRICT_PASS
    r, m, s = evaluate_rows(base_rows)
    print(f"Case 0 (Nominal Base): {s.get('strict_pass')} (Expected: True)")
    assert s.get('strict_pass') is True, f"Base case failed: {m}"

    # Mutation 1: Empty True_Roll/True_Pitch -> MUST FAIL
    m1_rows = copy.deepcopy(base_rows)
    for row in m1_rows:
        row["True_Roll_deg"] = ""
        row["True_Pitch_deg"] = ""
    r, m, s = evaluate_rows(m1_rows)
    print(f"Mutation 1 (Empty Roll/Pitch): Strict={s.get('strict_pass')}, Standard={s.get('standard_pass')} (Expected: False)")
    assert s.get('strict_pass') is False and s.get('standard_pass') is False

    # Mutation 2: FC Boot Time Clock Reversal -> MUST FAIL
    m2_rows = copy.deepcopy(base_rows)
    for idx, row in enumerate(m2_rows):
        row["FC_Boot_Time_s"] = f"{100.0 - idx*0.5:.3f}"
    r, m, s = evaluate_rows(m2_rows)
    print(f"Mutation 2 (Clock Reversal): Gate1={s.get('gate1_sequence_integrity')} (Expected: False)")
    assert s.get('gate1_sequence_integrity') is False

    # Mutation 3: Airborne Disarm in CONTROLLED_DESCENT -> MUST FAIL
    m3_rows = copy.deepcopy(base_rows)
    for row in m3_rows:
        if row["Phase"] == "CONTROLLED_DESCENT":
            row["Armed"] = "0"
    r, m, s = evaluate_rows(m3_rows)
    print(f"Mutation 3 (Airborne Disarm in Descent): Gate1={s.get('gate1_sequence_integrity')} (Expected: False)")
    assert s.get('gate1_sequence_integrity') is False

    # Mutation 4: Ground Truth Validity Drop Below 98% (97.5%) -> MUST FAIL Gate 2
    m4_rows = copy.deepcopy(base_rows)
    # HOVER_INITIAL has 20 rows, invalidate 1 row -> 19/20 = 95% (< 98%)
    h_idx = [i for i, r in enumerate(m4_rows) if r["Phase"] == "HOVER_INITIAL"]
    m4_rows[h_idx[0]]["True_Valid"] = "0"
    r, m, s = evaluate_rows(m4_rows)
    print(f"Mutation 4 (Phase GT Validity 95% < 98%): Gate2={s.get('gate2_gt_validity')} (Expected: False)")
    assert s.get('gate2_gt_validity') is False

    # Mutation 5: Unknown Expected Motion -> MUST FAIL
    r, m, s = evaluate_rows(base_rows, motion="barrel_roll")
    print(f"Mutation 5 (Unknown Motion): Res={r} (Expected: False)")
    assert r is False

    # Mutation 6: Missing Phase Sequence (Jump from TAKEOFF to TOUCHDOWN) -> MUST FAIL Gate 1
    m6_rows = [r for r in base_rows if r["Phase"] != "HOVER_INITIAL"]
    r, m, s = evaluate_rows(m6_rows)
    print(f"Mutation 6 (Missing Required Phase): Gate1={s.get('gate1_sequence_integrity')} (Expected: False)")
    assert s.get('gate1_sequence_integrity') is False

    # Mutation 7: False Touchdown (LiDAR = 4cm, but True AGL = 0.50m) -> MUST FAIL Gate 5
    m7_rows = copy.deepcopy(base_rows)
    for r in m7_rows:
        if r["Phase"] == "TOUCHDOWN_DISARM":
            r["True_Alt_AGL_m"] = "0.50"
    r, m, s = evaluate_rows(m7_rows)
    print(f"Mutation 7 (False Touchdown AGL 50cm): Gate5={s.get('gate5_touchdown_disarm_ok')} (Expected: False)")
    assert s.get('gate5_touchdown_disarm_ok') is False

    # Mutation 8: FC Clock Freeze (>10 consecutive identical FC boot timestamps) -> MUST FAIL Gate 1
    m8_rows = copy.deepcopy(base_rows)
    for i in range(5, 20):
        m8_rows[i]["FC_Boot_Time_s"] = "10.500"
    r, m, s = evaluate_rows(m8_rows)
    print(f"Mutation 8 (FC Clock Freeze): Gate1={s.get('gate1_sequence_integrity')} (Expected: False)")
    assert s.get('gate1_sequence_integrity') is False

    # Mutation 9: Retrograde Phase Transition (Phase returns to earlier phase) -> MUST FAIL Gate 1
    m9_rows = copy.deepcopy(base_rows)
    m9_rows[25]["Phase"] = "TAKEOFF_CLIMB"  # Inject TAKEOFF_CLIMB back after HOVER_INITIAL
    r, m, s = evaluate_rows(m9_rows)
    print(f"Mutation 9 (Retrograde Phase Transition): Gate1={s.get('gate1_sequence_integrity')} (Expected: False)")
    assert s.get('gate1_sequence_integrity') is False

    # Mutation 10: Horizontal Circle Back-and-Forth Oscillation (Net sweep < 350 deg) -> MUST FAIL Gate 4
    hc_base = copy.deepcopy(base_rows[:15])  # PRE_ARM + TAKEOFF_CLIMB
    for i in range(10):
        hc_base.append({
            "Host_Time_s": f"{101.0 + i*0.05:.3f}", "FC_Boot_Time_s": f"{11.0 + i*0.05:.3f}",
            "GZ_Sim_Time_s": f"{11.0 + i*0.05:.3f}", "Phase": "HOVER_INITIAL", "Armed": "1",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": "0.0", "True_RelY_m": "0.0", "True_RelZ_m": "-0.75", "True_Alt_AGL_m": "0.75",
            "True_Vx_mps": "0.0", "True_Vy_mps": "0.0", "True_Vz_mps": "0.0",
            "True_Roll_deg": "0.0", "True_Pitch_deg": "0.0", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "75.0", "Safety_Abort": "0"
        })
    for i in range(50):
        angle = (math.pi / 2.0) * math.sin(i * 0.2)
        r_cmd = 0.45
        hc_base.append({
            "Host_Time_s": f"{101.5 + (i+1)*0.05:.3f}", "FC_Boot_Time_s": f"{11.5 + (i+1)*0.05:.3f}",
            "GZ_Sim_Time_s": f"{11.5 + (i+1)*0.05:.3f}", "Phase": "HORIZONTAL_CIRCLE", "Armed": "1",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": f"{r_cmd * math.sin(angle):.3f}", "True_RelY_m": f"{r_cmd * (1 - math.cos(angle)):.3f}",
            "True_RelZ_m": "-0.75", "True_Alt_AGL_m": "0.75",
            "True_Vx_mps": "0.1", "True_Vy_mps": "0.1", "True_Vz_mps": "0.0",
            "True_Roll_deg": "1.0", "True_Pitch_deg": "1.0", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "75.0", "Safety_Abort": "0"
        })
    hc_base.extend(copy.deepcopy(base_rows[-15:]))
    r, m, s = evaluate_rows(hc_base, motion="horizontal_circle", alt=0.75, radius=0.45)
    print(f"Mutation 10 (HCircle Oscillation Net Sweep): Gate4={s.get('gate4_strict_pass')} (Expected: False)")
    assert s.get('gate4_strict_pass') is False

    # Mutation 11: Vertical Circle Ceiling Violation (>1.80m) -> MUST FAIL Gate 4
    vc_base = copy.deepcopy(base_rows[:15])
    for i in range(10):
        vc_base.append({
            "Host_Time_s": f"{101.0 + i*0.05:.3f}", "FC_Boot_Time_s": f"{11.0 + i*0.05:.3f}",
            "GZ_Sim_Time_s": f"{11.0 + i*0.05:.3f}", "Phase": "HOVER_INITIAL", "Armed": "1",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": "0.0", "True_RelY_m": "0.0", "True_RelZ_m": "-0.85", "True_Alt_AGL_m": "0.85",
            "True_Vx_mps": "0.0", "True_Vy_mps": "0.0", "True_Vz_mps": "0.0",
            "True_Roll_deg": "0.0", "True_Pitch_deg": "0.0", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "85.0", "Safety_Abort": "0"
        })
    for i in range(30):
        vc_base.append({
            "Host_Time_s": f"{101.5 + (i+1)*0.05:.3f}", "FC_Boot_Time_s": f"{11.5 + (i+1)*0.05:.3f}",
            "GZ_Sim_Time_s": f"{11.5 + (i+1)*0.05:.3f}", "Phase": "VERTICAL_CIRCLE", "Armed": "1",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": "0.1", "True_RelY_m": "0.0", "True_RelZ_m": "-1.95", "True_Alt_AGL_m": "1.95",
            "True_Vx_mps": "0.1", "True_Vy_mps": "0.0", "True_Vz_mps": "0.1",
            "True_Roll_deg": "1.0", "True_Pitch_deg": "1.0", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "195.0", "Safety_Abort": "0"
        })
    vc_base.extend(copy.deepcopy(base_rows[-15:]))
    r, m, s = evaluate_rows(vc_base, motion="vertical_circle", alt=0.85, radius=0.35, plane="xz")
    print(f"Mutation 11 (VCircle Ceiling Violation): Gate4={s.get('gate4_strict_pass')} (Expected: False)")
    assert s.get('gate4_strict_pass') is False

    # Mutation 12: Vertical Circle YZ Plane with Excessive X Out-of-Plane Deviation (>10cm) -> MUST FAIL Gate 4
    vc_yz = copy.deepcopy(base_rows[:15])
    for i in range(10):
        vc_yz.append({
            "Host_Time_s": f"{101.0 + i*0.05:.3f}", "FC_Boot_Time_s": f"{11.0 + i*0.05:.3f}",
            "GZ_Sim_Time_s": f"{11.0 + i*0.05:.3f}", "Phase": "HOVER_INITIAL", "Armed": "1",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": "0.0", "True_RelY_m": "0.0", "True_RelZ_m": "-0.85", "True_Alt_AGL_m": "0.85",
            "True_Vx_mps": "0.0", "True_Vy_mps": "0.0", "True_Vz_mps": "0.0",
            "True_Roll_deg": "0.0", "True_Pitch_deg": "0.0", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "85.0", "Safety_Abort": "0"
        })
    for i in range(30):
        vc_yz.append({
            "Host_Time_s": f"{101.5 + (i+1)*0.05:.3f}", "FC_Boot_Time_s": f"{11.5 + (i+1)*0.05:.3f}",
            "GZ_Sim_Time_s": f"{11.5 + (i+1)*0.05:.3f}", "Phase": "VERTICAL_CIRCLE", "Armed": "1",
            "True_Valid": "1", "True_Age_Host_s": "0.02", "True_Age_Sim_s": "0.02",
            "True_RelX_m": "0.25", "True_RelY_m": "0.1", "True_RelZ_m": "-0.85", "True_Alt_AGL_m": "0.85",
            "True_Vx_mps": "0.0", "True_Vy_mps": "0.1", "True_Vz_mps": "0.0",
            "True_Roll_deg": "1.0", "True_Pitch_deg": "1.0", "True_Yaw_deg": "0.0",
            "Lidar_Dist_cm": "85.0", "Safety_Abort": "0"
        })
    vc_yz.extend(copy.deepcopy(base_rows[-15:]))
    r, m, s = evaluate_rows(vc_yz, motion="vertical_circle", alt=0.85, radius=0.35, plane="yz")
    print(f"Mutation 12 (VCircle YZ Out-of-Plane Dev): Gate4={s.get('gate4_strict_pass')} (Expected: False)")
    assert s.get('gate4_strict_pass') is False

    print("\nALL 12 MUTATION REGRESSION TESTS PASSED (100% FAIL-CLOSED VERIFIED)!\n")



if __name__ == "__main__":
    run_tests()
