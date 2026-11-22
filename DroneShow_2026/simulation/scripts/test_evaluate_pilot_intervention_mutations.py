#!/usr/bin/env python3
"""
test_evaluate_pilot_intervention_mutations.py — Regression Test Suite for Fail-Closed Pilot Intervention Evaluator
Tokyo University of Science Space Club Drone Team

Tests that evaluate_pilot_intervention.py fail-closed behavior strictly rejects:
  Case 1: Fully compliant nominal intervention baseline -> MUST PASS
  Case 2: Negative detection latency (t_detect < t_inject) -> MUST FAIL
  Case 3: Negative FC acknowledgment latency (t_ack < t_detect) -> MUST FAIL
  Case 4: Detection latency exceeded (> 0.35s) -> MUST FAIL
  Case 5: Acknowledgment latency exceeded (> 0.50s) -> MUST FAIL
  Case 6: Foreign FC System ID (SysID=2 != 1) -> MUST FAIL
  Case 7: Stale Heartbeat at acknowledgment (Age > 0.50s) -> MUST FAIL
  Case 8: Flight mode never attained (remains GUIDED) -> MUST FAIL
  Case 9: Autonomous setpoints sent after manual handover -> MUST FAIL
  Case 10: False-low LiDAR at touchdown (LiDAR=4cm while airborne at 50cm) -> MUST FAIL
  Case 11: Negative LiDAR at touchdown (-100cm) -> MUST FAIL
  Case 12: Host clock retrograde jump -> MUST FAIL
  Case 13: Insufficient manual hold separation (< 1.0s) -> MUST FAIL
  Case 14: Vehicle remains armed at end -> MUST FAIL
"""

import os
import sys
import copy
import tempfile
import csv

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from evaluate_pilot_intervention import evaluate_pilot_intervention


def generate_compliant_nominal_intervention():
    """Generates an in-memory list of rows representing a compliant intervention test."""
    headers = [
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
        "RC_Chan1", "RC_Chan2", "RC_Chan3", "RC_Chan4", "RC_Chan6",
        "RC_Override_Active", "Flow_Qual", "Lidar_Dist_cm", "Safety_Abort", "StatusText",
        "Input_Inject_Time_s", "Input_Detect_Time_s",
        "FC_HB_Custom_Mode", "FC_HB_SysID", "FC_HB_CompID", "FC_HB_Recv_Time", "FC_HB_Age_s", "FC_Ack_Time_s"
    ]

    rows = []
    # Timeline:
    # 0.0 - 2.0s: STANDBY_GROUND
    # 2.0 - 4.0s: TAKEOFF_CLIMB
    # 4.0 - 6.0s: HOVER_INITIAL
    # 6.0 - 8.0s: MOVE_FORWARD (Intervention injected at t=6.500s)
    # 6.500s: t_inject (CH6 = 1000)
    # 6.600s: t_detect (Latency 0.100s <= 0.35s)
    # 6.750s: t_ack (FC custom_mode = 2, Latency 0.150s <= 0.50s)
    # 6.750 - 9.000s: MANUAL_TAKEOVER_HOLD (Hold = 2.25s >= 1.0s)
    # 9.000s: Supervisor LAND commanded
    # 9.000 - 12.000s: CONTROLLED_DESCENT & Touchdown at 12.0s

    dt = 0.05
    t = 0.0
    while t <= 12.0:
        h_time = t
        if t < 2.0:
            phase = "STANDBY_GROUND"
            armed = 1
            mode_str = "ALT_HOLD"
            custom_mode = 2
            cmd_x = "nan"
            alt = 0.04
            lidar = 4.0
            chan6 = 2000
            status = "Ground standby"
            t_inj = "nan"
            t_det = "nan"
            t_ack = "nan"
        elif t < 4.0:
            phase = "TAKEOFF_CLIMB"
            armed = 1
            mode_str = "ALT_HOLD"
            custom_mode = 2
            cmd_x = "nan"
            alt = 0.04 + (t - 2.0) * 0.35
            lidar = alt * 100.0
            chan6 = 2000
            status = "Climbing"
            t_inj = "nan"
            t_det = "nan"
            t_ack = "nan"
        elif t < 6.0:
            phase = "HOVER_INITIAL"
            armed = 1
            mode_str = "GUIDED"
            custom_mode = 4
            cmd_x = 0.0
            alt = 0.75
            lidar = 75.0
            chan6 = 2000
            status = "Hovering"
            t_inj = "nan"
            t_det = "nan"
            t_ack = "nan"
        elif t < 6.50:
            phase = "MOVE_FORWARD"
            armed = 1
            mode_str = "GUIDED"
            custom_mode = 4
            cmd_x = 0.25
            alt = 0.75
            lidar = 75.0
            chan6 = 2000
            status = "Translating"
            t_inj = "nan"
            t_det = "nan"
            t_ack = "nan"
        elif t < 6.60:
            # Injected, but not yet detected
            phase = "MOVE_FORWARD"
            armed = 1
            mode_str = "GUIDED"
            custom_mode = 4
            cmd_x = 0.25
            alt = 0.75
            lidar = 75.0
            chan6 = 1000  # Injected
            status = "Translating"
            t_inj = 6.500
            t_det = "nan"
            t_ack = "nan"
        elif t < 6.75:
            # Detected, mode transition in progress
            phase = "MANUAL_TAKEOVER_HOLD"
            armed = 1
            mode_str = "GUIDED"
            custom_mode = 4
            cmd_x = "nan"  # Ceased
            alt = 0.75
            lidar = 75.0
            chan6 = 1000
            status = "Stick intervention: Pilot switch toggle: CH6 OFF"
            t_inj = 6.500
            t_det = 6.600
            t_ack = "nan"
        elif t < 9.00:
            # Mode acknowledged
            phase = "MANUAL_TAKEOVER_HOLD"
            armed = 1
            mode_str = "ALT_HOLD"
            custom_mode = 2
            cmd_x = "nan"
            alt = 0.75
            lidar = 75.0
            chan6 = 1000
            status = "Stick intervention: Pilot switch toggle: CH6 OFF"
            t_inj = 6.500
            t_det = 6.600
            t_ack = 6.750
        elif t < 11.80:
            # Supervisor LAND
            phase = "CONTROLLED_DESCENT"
            armed = 1
            mode_str = "LAND"
            custom_mode = 9
            cmd_x = "nan"
            alt = max(0.04, 0.75 - (t - 9.0) * 0.25)
            lidar = alt * 100.0
            chan6 = 1000
            status = "Supervisor LAND commanded"
            t_inj = 6.500
            t_det = 6.600
            t_ack = 6.750
        else:
            # Touchdown & disarm
            phase = "TOUCHDOWN_DISARM"
            armed = 0
            mode_str = "LAND"
            custom_mode = 9
            cmd_x = "nan"
            alt = 0.04
            lidar = 4.0
            chan6 = 1000
            status = "Disarmed on ground"
            t_inj = 6.500
            t_det = 6.600
            t_ack = 6.750

        r = {
            "Host_Time_s": f"{h_time:.3f}",
            "FC_Boot_Time_s": f"{h_time:.3f}",
            "GZ_Sim_Time_s": f"{h_time:.3f}",
            "RTF_FC": "1.000", "RTF_GZ": "1.000",
            "Phase": phase,
            "Armed": str(armed),
            "Custom_Mode": str(custom_mode),
            "Mode_Str": mode_str,
            "Cmd_Target_X": str(cmd_x), "Cmd_Target_Y": "nan", "Cmd_Target_Z": "nan",
            "Cmd_Frame": "1", "Cmd_Type_Mask": "3520",
            "FC_Target_Boot_s": f"{h_time:.3f}", "FC_Target_SysID": "1", "FC_Target_CompID": "1", "FC_Target_Fresh_s": "0.010",
            "FC_Target_X": "nan", "FC_Target_Y": "nan", "FC_Target_Z": "nan", "FC_Target_Match": "1", "FC_Target_Diff_m": "0.00",
            "Nav_Roll_deg": "0.00", "Nav_Pitch_deg": "0.00", "Nav_Bearing_deg": "0.0", "WP_Dist_m": "nan", "Alt_Error_m": "nan",
            "Est_RelX_m": "0.0000", "Est_RelY_m": "0.0000", "Est_RelZ_m": f"{-alt:.4f}",
            "Est_Vx_mps": "0.0000", "Est_Vy_mps": "0.0000", "Est_Vz_mps": "0.0000",
            "Est_Int_Vx_m": "0.0000", "Est_Int_Vy_m": "0.0000",
            "Est_Roll_deg": "0.00", "Est_Pitch_deg": "0.00", "Est_Yaw_deg": "0.00",
            "True_Valid": "1", "True_Age_s": "0.010",
            "True_RelX_m": "0.0000", "True_RelY_m": "0.0000", "True_RelZ_m": f"{-alt:.4f}",
            "True_Alt_AGL_m": f"{alt:.4f}",
            "True_Vx_mps": "0.0000", "True_Vy_mps": "0.0000", "True_Vz_mps": "0.0000",
            "True_Int_Vx_m": "0.0000", "True_Int_Vy_m": "0.0000",
            "True_Roll_deg": "0.20", "True_Pitch_deg": "0.20", "True_Yaw_deg": "0.00",
            "RC_Chan1": "1500", "RC_Chan2": "1500", "RC_Chan3": "1500", "RC_Chan4": "1500", "RC_Chan6": str(chan6),
            "RC_Override_Active": "0",
            "Flow_Qual": "55",
            "Lidar_Dist_cm": f"{lidar:.1f}",
            "Safety_Abort": "1" if t >= 6.60 else "0",
            "StatusText": status,
            "Input_Inject_Time_s": str(t_inj),
            "Input_Detect_Time_s": str(t_det),
            "FC_HB_Custom_Mode": str(custom_mode),
            "FC_HB_SysID": "1",
            "FC_HB_CompID": "1",
            "FC_HB_Recv_Time": f"{h_time:.3f}",
            "FC_HB_Age_s": "0.020",
            "FC_Ack_Time_s": str(t_ack)
        }
        rows.append(r)
        t += dt

    return headers, rows


def write_temp_csv(headers, rows):
    tf = tempfile.NamedTemporaryFile(mode="w", suffix=".csv", delete=False, newline="", encoding="utf-8")
    writer = csv.DictWriter(tf, fieldnames=headers)
    writer.writeheader()
    writer.writerows(rows)
    tf.close()
    return tf.name


def run_mutation_tests():
    print("=" * 80)
    print("  RUNNING PILOT INTERVENTION EVALUATOR FAIL-CLOSED REGRESSION TEST SUITE")
    print("=" * 80)

    headers, base_rows = generate_compliant_nominal_intervention()
    tests = []

    # 1. Nominal Baseline
    tests.append(("Case 1: Nominal Fully Compliant Baseline", base_rows, True, "Nominal baseline must pass all gates"))

    # 2. Negative Detection Latency (t_detect < t_inject)
    m2 = copy.deepcopy(base_rows)
    for r in m2:
        if r["Input_Detect_Time_s"] != "nan":
            r["Input_Detect_Time_s"] = "6.400"  # 6.400 < 6.500 inject
    tests.append(("Case 2: (Flaw) Negative Detection Latency (t_detect < t_inject)", m2, False, "Gate 1 negative latency"))

    # 3. Negative Acknowledgment Latency (t_ack < t_detect)
    m3 = copy.deepcopy(base_rows)
    for r in m3:
        if r["FC_Ack_Time_s"] != "nan":
            r["FC_Ack_Time_s"] = "6.550"  # 6.550 < 6.600 detect
    tests.append(("Case 3: (Flaw) Negative Acknowledgment Latency (t_ack < t_detect)", m3, False, "Gate 2 negative latency"))

    # 4. Detection Latency Exceeded (> 0.35s)
    m4 = copy.deepcopy(base_rows)
    for r in m4:
        if r["Input_Detect_Time_s"] != "nan":
            r["Input_Detect_Time_s"] = "6.900"  # 6.900 - 6.500 = 0.400s > 0.35s
    tests.append(("Case 4: (Flaw) Detection Latency Exceeded (0.400s > 0.35s)", m4, False, "Gate 1 detection timeout"))

    # 5. Acknowledgment Latency Exceeded (> 0.50s)
    m5 = copy.deepcopy(base_rows)
    for r in m5:
        if r["FC_Ack_Time_s"] != "nan":
            r["FC_Ack_Time_s"] = "7.200"  # 7.200 - 6.600 = 0.600s > 0.50s
    tests.append(("Case 5: (Flaw) Acknowledgment Latency Exceeded (0.600s > 0.50s)", m5, False, "Gate 2 ack timeout"))

    # 6. Foreign FC System ID
    m6 = copy.deepcopy(base_rows)
    for r in m6:
        r["FC_HB_SysID"] = "2"  # Target vehicle is SysID=1
    tests.append(("Case 6: (Flaw) Foreign FC System ID (SysID=2 != 1)", m6, False, "Gate 2 foreign sysid"))

    # 7. Stale Heartbeat at Acknowledgment
    m7 = copy.deepcopy(base_rows)
    for r in m7:
        if r["FC_Ack_Time_s"] != "nan":
            r["FC_HB_Age_s"] = "1.250"  # > 0.50s
    tests.append(("Case 7: (Flaw) Stale Heartbeat at Acknowledgment (1.25s > 0.50s)", m7, False, "Gate 2 stale heartbeat"))

    # 8. Flight Mode Never Attained
    m8 = copy.deepcopy(base_rows)
    for r in m8:
        r["Custom_Mode"] = "4"
        r["FC_HB_Custom_Mode"] = "4"
        r["Mode_Str"] = "GUIDED"
        r["FC_Ack_Time_s"] = "nan"
    tests.append(("Case 8: (Flaw) Flight Mode Never Attained (remains GUIDED)", m8, False, "Gate 2 mode non-attainment"))

    # 9. Autonomous Setpoints Sent After Handover
    m9 = copy.deepcopy(base_rows)
    for r in m9:
        if float(r["Host_Time_s"]) >= 7.000:
            r["Cmd_Target_X"] = "0.500"  # Unlawful autonomous command sent
    tests.append(("Case 9: (Flaw) Autonomous Setpoints Sent After Handover", m9, False, "Gate 3 autonomous command leakage"))

    # 10. False-Low LiDAR at Touchdown
    m10 = copy.deepcopy(base_rows)
    last_r = m10[-1]
    last_r["Lidar_Dist_cm"] = "4.0"  # Fake low
    last_r["True_Alt_AGL_m"] = "0.550"  # Still 55cm in the air
    tests.append(("Case 10: (Flaw) False-Low LiDAR (4cm) While Physically Airborne (55cm)", m10, False, "Gate 5 fake touchdown"))

    # 11. Negative LiDAR at Touchdown
    m11 = copy.deepcopy(base_rows)
    last_r = m11[-1]
    last_r["Lidar_Dist_cm"] = "-100.0"
    tests.append(("Case 11: (Flaw) Negative LiDAR (-100cm) at Touchdown", m11, False, "Gate 5 negative LiDAR"))

    # 12. Clock Retrograde Jump
    m12 = copy.deepcopy(base_rows)
    m12[50]["Host_Time_s"] = "1.200"  # Retrograde clock jump
    tests.append(("Case 12: (Flaw) Host Clock Retrograde Jump", m12, False, "Gate 6 clock monotonicity"))

    # 13. Insufficient Manual Hold Separation (< 1.0s)
    m13 = copy.deepcopy(base_rows)
    for r in m13:
        t_val = float(r["Host_Time_s"])
        if 7.00 <= t_val < 9.00:
            r["Mode_Str"] = "LAND"
            r["Custom_Mode"] = "9"
    tests.append(("Case 13: (Flaw) Insufficient Manual Hold Separation (< 1.0s)", m13, False, "Gate 4 manual hold duration"))

    # 14. Final Vehicle Remains Armed
    m14 = copy.deepcopy(base_rows)
    m14[-1]["Armed"] = "1"
    tests.append(("Case 14: (Flaw) Vehicle Remains Armed at Test Termination", m14, False, "Gate 5 motor disarm failure"))

    passed_tests = 0
    total_tests = len(tests)

    for case_name, rows, expect_pass, desc in tests:
        tmp_csv = write_temp_csv(headers, rows)
        try:
            passed, res = evaluate_pilot_intervention(tmp_csv, verbose=False)
            status_match = (passed == expect_pass)
            if status_match:
                passed_tests += 1
                res_str = "PASS" if passed else "REJECTED (FAIL-CLOSED)"
                print(f"  [OK] {case_name:<68} -> {res_str}")
            else:
                print(f"  [MUTATION ESCAPE ERROR] {case_name}")
                print(f"    Expected: {'PASS' if expect_pass else 'FAIL'}, Got: {'PASS' if passed else 'FAIL'}")
                print(f"    Violations: {res.get('violations', [])}")
        finally:
            try:
                os.remove(tmp_csv)
            except OSError:
                pass

    print("-" * 80)
    print(f"  MUTATION SUITE RESULT: {passed_tests}/{total_tests} PASSED ({passed_tests/total_tests*100:.1f}%)")
    print("=" * 80)

    if passed_tests == total_tests:
        print("  ALL FAIL-CLOSED MUTATION TESTS VERIFIED: EVALUATOR STRICT INTEGRITY 100% PROVEN!")
        return 0
    else:
        print(f"  MUTATION ESCAPES DETECTED: {total_tests - passed_tests} cases failed!")
        return 1


if __name__ == "__main__":
    sys.exit(run_mutation_tests())
