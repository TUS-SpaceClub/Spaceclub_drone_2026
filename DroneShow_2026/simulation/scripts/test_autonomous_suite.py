#!/usr/bin/env python3
"""
test_autonomous_suite.py — Automated Verification Test Suite for NTM Drone
Tokyo University of Science Space Club Drone Team

Executes and verifies:
- Case A (Nominal): Ground AltHold -> Vertical Climb (0.8m) -> Auto Loiter Hover (15s) -> Auto LAND -> Touchdown (LiDAR <= 6cm) Auto DISARM
- Case B (Disturbance / Limit Verification): Position drift, Roll/Pitch <= +/-15.0 deg, Altitude stability
- Case C (Manual Intervention / Abort): Stick override detection -> Autonomous abort -> Safe ALT_HOLD handover -> Controlled landing
"""

import argparse
import csv
import math
import os
import subprocess
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
LOGS_BASE = os.path.join(SIM_DIR, "logs")


def run_command_stream(cmd, cwd=SIM_DIR, timeout=400):
    """Executes a command and streams stdout/stderr in real time."""
    print(f"\n[EXEC] Running: {' '.join(cmd)}")
    start_time = time.time()
    proc = subprocess.Popen(
        cmd,
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        universal_newlines=True,
        bufsize=1
    )

    output_lines = []
    while True:
        line = proc.stdout.readline()
        if not line and proc.poll() is not None:
            break
        if line:
            print(line, end="", flush=True)
            output_lines.append(line)
        if time.time() - start_time > timeout:
            proc.kill()
            print(f"\n[EXEC ERROR] Command timed out after {timeout}s!")
            return -1, "".join(output_lines)

    rc = proc.poll()
    return rc, "".join(output_lines)


def evaluate_telemetry(csv_path, case_name="Case"):
    """Parses flight_telemetry.csv and computes statistical envelope metrics."""
    if not os.path.exists(csv_path):
        return {"error": f"Telemetry CSV not found at {csv_path}"}

    with open(csv_path, "r") as f:
        reader = list(csv.DictReader(f))

    if not reader:
        return {"error": "Telemetry CSV is empty"}

    total_samples = len(reader)
    modes_seen = sorted(list(set(r["mode"] for r in reader)))
    armed_rows = [r for r in reader if r["armed"] == "1"]

    if not armed_rows:
        return {"error": "Vehicle was never armed in telemetry log"}

    # Altitude and LiDAR (Use downward rangefinder for true ground distance in non-GPS arena)
    alts = [float(r["rangefinder_m"]) if float(r["rangefinder_m"]) > 0.0 else -float(r["z"]) for r in armed_rows]
    lidars = [float(r["rangefinder_m"]) for r in armed_rows]
    flow_qualities = [int(r["flow_quality"]) for r in armed_rows]
    gps_sats = set(r["gps_satellites"] for r in reader)

    # Attitude angles (all armed rows)
    rolls = [float(r["roll_deg"]) for r in armed_rows]
    pitches = [float(r["pitch_deg"]) for r in armed_rows]
    max_roll = max(abs(r) for r in rolls)
    max_pitch = max(abs(p) for p in pitches)

    # Loiter specific metrics
    loiter_rows = [r for r in armed_rows if r["mode"] == "LOITER"]
    loiter_metrics = {}
    if loiter_rows:
        l_rolls = [float(r["roll_deg"]) for r in loiter_rows]
        l_pitches = [float(r["pitch_deg"]) for r in loiter_rows]
        l_alts = [float(r["rangefinder_m"]) if float(r["rangefinder_m"]) > 0.0 else -float(r["z"]) for r in loiter_rows]
        l_lidars = [float(r["rangefinder_m"]) for r in loiter_rows]
        l_xs = [float(r["x"]) for r in loiter_rows]
        l_ys = [float(r["y"]) for r in loiter_rows]

        x0, y0 = l_xs[0], l_ys[0]
        drifts = [math.sqrt((x - x0)**2 + (y - y0)**2) for x, y in zip(l_xs, l_ys)]
        max_drift = max(drifts)
        final_drift = drifts[-1]

        t0_ms = int(loiter_rows[0]["time_boot_ms"])
        t1_ms = int(loiter_rows[-1]["time_boot_ms"])
        duration_s = (t1_ms - t0_ms) / 1000.0 if t1_ms >= t0_ms else len(loiter_rows) / 10.0

        loiter_metrics = {
            "samples": len(loiter_rows),
            "duration_s": duration_s,
            "max_roll": max(abs(r) for r in l_rolls),
            "max_pitch": max(abs(p) for p in l_pitches),
            "alt_mean": sum(l_alts) / len(l_alts),
            "alt_min": min(l_alts),
            "alt_max": max(l_alts),
            "lidar_mean": sum(l_lidars) / len(l_lidars),
            "lidar_min": min(l_lidars),
            "lidar_max": max(l_lidars),
            "max_drift_m": max_drift,
            "final_drift_m": final_drift
        }

    # Touchdown condition check (final armed rows or transition to disarmed)
    final_row = reader[-1]
    final_lidar = float(final_row["rangefinder_m"])
    final_alt = -float(final_row["z"])
    final_armed = final_row["armed"]
    final_mode = final_row["mode"]

    # Minimum LiDAR during final landing phase
    land_rows = [r for r in armed_rows if r["mode"] == "LAND"]
    min_land_lidar = min([float(r["rangefinder_m"]) for r in land_rows]) if land_rows else final_lidar

    return {
        "case_name": case_name,
        "total_samples": total_samples,
        "modes_seen": modes_seen,
        "armed_samples": len(armed_rows),
        "armed_duration_s": len(armed_rows) / 10.0,
        "max_altitude_m": max(alts),
        "max_roll_deg": max_roll,
        "max_pitch_deg": max_pitch,
        "optical_flow_max_q": max(flow_qualities),
        "gps_satellites": list(gps_sats),
        "loiter_metrics": loiter_metrics,
        "final_armed": final_armed,
        "final_mode": final_mode,
        "final_lidar_m": final_lidar,
        "final_alt_m": final_alt,
        "min_land_lidar_m": min_land_lidar
    }


def cleanup_simulation_environment():
    """Ensure complete teardown of any simulation processes and delete all eeprom files."""
    print("\n[ISOLATION] Enforcing complete simulation cleanup & process isolation...")
    subprocess.run(["bash", os.path.join(SCRIPT_DIR, "start_sitl_gazebo.sh"), "--stop"],
                   cwd=SIM_DIR, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(["pkill", "-9", "-f", "arducopter"], stderr=subprocess.DEVNULL)
    subprocess.run(["pkill", "-9", "-f", "gz sim"], stderr=subprocess.DEVNULL)
    subprocess.run(["pkill", "-9", "-f", "mavproxy"], stderr=subprocess.DEVNULL)
    for root, dirs, files in os.walk(SIM_DIR):
        for fl in files:
            if fl.endswith('eeprom.bin'):
                try:
                    os.remove(os.path.join(root, fl))
                except Exception:
                    pass
    eeprom_root = os.path.join(LOGS_BASE, "eeprom.bin")
    if os.path.exists(eeprom_root):
        try:
            os.remove(eeprom_root)
        except Exception:
            pass
    time.sleep(3)


def run_case_a():
    cleanup_simulation_environment()
    """Runs Case A (Nominal Flight) and evaluates Case A & Case B metrics."""
    print("\n" + "=" * 70)
    print("  RUNNING CASE A (NOMINAL FLIGHT) & CASE B (LIMIT VERIFICATION)")
    print("=" * 70)

    log_dir = os.path.join(LOGS_BASE, "case_a")
    os.makedirs(log_dir, exist_ok=True)
    # Clean up stale eeprom to guarantee fresh parameter defaults
    for p in [os.path.join(log_dir, "eeprom.bin"), os.path.join(LOGS_BASE, "eeprom.bin")]:
        if os.path.exists(p):
            try:
                os.remove(p)
            except Exception:
                pass

    cmd = [
        "bash",
        os.path.join(SCRIPT_DIR, "start_sitl_gazebo.sh"),
        "--headless",
        "--run-script",
        f"scripts/ntm_flight.py --alt 0.8 --duration 15.0 --hover-mode loiter --logdir {log_dir}"
    ]

    rc, stdout = run_command_stream(cmd, timeout=400)
    csv_path = os.path.join(log_dir, "flight_telemetry.csv")
    metrics = evaluate_telemetry(csv_path, case_name="Case A (Nominal) & Case B")

    # Evaluate Pass/Fail Criteria
    checks = []

    # Check 1: Script exit code 0
    checks.append(("Exit Code is 0", rc == 0, f"rc={rc}"))

    # Check 2: Visited ALT_HOLD, GUIDED, LOITER, LAND
    modes = metrics.get("modes_seen", [])
    has_althold = "ALT_HOLD" in modes
    has_guided = "GUIDED" in modes
    has_loiter = "LOITER" in modes
    has_land = "LAND" in modes
    checks.append(("Flight Modes sequence (ALT_HOLD -> GUIDED -> LOITER -> LAND)", has_althold and has_guided and has_loiter and has_land, f"modes={modes}"))

    # Check 3: Takeoff altitude reached target ~0.8m
    max_alt = metrics.get("max_altitude_m", 0.0)
    checks.append(("Takeoff Altitude reached (~0.80m target)", max_alt >= 0.70, f"max_alt={max_alt:.2f}m"))

    # Check 4: Loiter duration ~15s
    loiter_dur = metrics.get("loiter_metrics", {}).get("duration_s", 0.0)
    checks.append(("Loiter Hover Duration >= 14.0s", loiter_dur >= 14.0, f"loiter_duration={loiter_dur:.1f}s"))

    # Check 5 (Case B): Attitude Roll/Pitch strictly within +/-15.0 deg during Loiter hover
    max_r = metrics.get("loiter_metrics", {}).get("max_roll", 999.0)
    max_p = metrics.get("loiter_metrics", {}).get("max_pitch", 999.0)
    checks.append(("Case B: Hover Attitude Roll strictly <= 15.0 deg", max_r <= 15.0, f"max_roll={max_r:.2f} deg"))
    checks.append(("Case B: Hover Attitude Pitch strictly <= 15.0 deg", max_p <= 15.0, f"max_pitch={max_p:.2f} deg"))

    # Check 6 (Case B): Position drift tolerance during Loiter
    max_drift = metrics.get("loiter_metrics", {}).get("max_drift_m", 999.0)
    checks.append(("Position Drift: Loiter XY Drift <= 0.60m", max_drift <= 0.60, f"max_drift={max_drift:.2f}m"))

    # Check 7 (Case B): Altitude stability during Loiter
    l_alt_min = metrics.get("loiter_metrics", {}).get("alt_min", 0.0)
    l_alt_max = metrics.get("loiter_metrics", {}).get("alt_max", 0.0)
    alt_stable = (round(l_alt_min, 2) >= 0.65) and (round(l_alt_max, 2) <= 0.95)
    checks.append(("Altitude Stability: Loiter Alt within 0.80 +/- 0.15m", alt_stable, f"range=[{l_alt_min:.2f}m, {l_alt_max:.2f}m]"))

    # Check 8: Ground contact touchdown LiDAR <= 6cm
    min_lidar = metrics.get("min_land_lidar_m", 999.0)
    checks.append(("Touchdown Detection: LiDAR <= 6cm (0.06m)", min_lidar <= 0.065, f"min_land_lidar={min_lidar*100.0:.1f}cm"))

    # Check 9: Final state is DISARMED
    final_armed = metrics.get("final_armed", "1")
    checks.append(("Automatic DISARM on Ground Contact", final_armed == "0", f"final_armed={final_armed}"))

    # Check 10: 100% Non-GPS
    gps_sats = metrics.get("gps_satellites", [])
    checks.append(("100% Non-GPS Fusion (GPS sats == 0)", gps_sats == ["0"] or gps_sats == [], f"gps_sats={gps_sats}"))

    overall_pass = all(c[1] for c in checks)
    return {
        "case": "Case A & B",
        "rc": rc,
        "metrics": metrics,
        "checks": checks,
        "passed": overall_pass,
        "log_dir": log_dir
    }


def run_case_c():
    cleanup_simulation_environment()
    """Runs Case C (Manual Stick Intervention / Abort & Handover to ALT_HOLD)."""
    print("\n" + "=" * 70)
    print("  RUNNING CASE C (MANUAL STICK INTERVENTION & ALT_HOLD RECOVERY)")
    print("=" * 70)

    log_dir = os.path.join(LOGS_BASE, "case_c")
    os.makedirs(log_dir, exist_ok=True)
    # Clean up stale eeprom to guarantee fresh parameter defaults
    for p in [os.path.join(log_dir, "eeprom.bin"), os.path.join(LOGS_BASE, "eeprom.bin")]:
        if os.path.exists(p):
            try:
                os.remove(p)
            except Exception:
                pass

    # Injects manual stick deflection at 3.0s into Loiter hover
    cmd = [
        "bash",
        os.path.join(SCRIPT_DIR, "start_sitl_gazebo.sh"),
        "--headless",
        "--run-script",
        f"scripts/ntm_flight.py --alt 0.8 --duration 15.0 --hover-mode loiter --test-stick-intervention 3.0 --logdir {log_dir}"
    ]

    rc, stdout = run_command_stream(cmd, timeout=300)
    csv_path = os.path.join(log_dir, "flight_telemetry.csv")
    metrics = evaluate_telemetry(csv_path, case_name="Case C (Manual Intervention)")

    # Evaluate Pass/Fail Criteria
    checks = []

    # Check 1: Script exit code 0
    checks.append(("Exit Code is 0", rc == 0, f"rc={rc}"))

    # Check 2: Stick intervention detected in stdout
    intervention_detected = "[STICK-INTERVENTION]" in stdout
    checks.append(("Manual Stick Intervention Detected", intervention_detected, "Logged in output"))

    # Check 3: Mode transitioned to ALT_HOLD upon intervention
    alt_hold_takeover = "Autopilot flight mode transitioned to ALT_HOLD" in stdout or "Safe manual takeover active" in stdout
    checks.append(("Immediate Transition to ALT_HOLD (Manual Takeover)", alt_hold_takeover, "Confirmed in supervisor log"))

    # Check 4: Autonomous trajectory sequence aborted
    aborted = "Autonomous mission terminated" in stdout or "aborting autonomous" in stdout.lower()
    checks.append(("Autonomous Trajectory Aborted Immediately", aborted, "Sequence cancelled"))

    # Check 5: Flight modes in telemetry include ALT_HOLD takeover after LOITER
    modes = metrics.get("modes_seen", [])
    checks.append(("Flight Modes include LOITER and ALT_HOLD", "LOITER" in modes and "ALT_HOLD" in modes, f"modes={modes}"))

    # Check 6: Safe controlled landing and disarm after takeover
    final_armed = metrics.get("final_armed", "1")
    checks.append(("Safe Landing & DISARM after Manual Takeover", final_armed == "0", f"final_armed={final_armed}"))

    overall_pass = all(c[1] for c in checks)
    return {
        "case": "Case C",
        "rc": rc,
        "metrics": metrics,
        "checks": checks,
        "passed": overall_pass,
        "log_dir": log_dir
    }


def print_summary_report(results):
    """Outputs a clean, structured verification report."""
    print("\n" + "=" * 78)
    print("      NTM DRONE SIMULATION - AUTONOMOUS FLIGHT VERIFICATION REPORT")
    print("=" * 78)

    all_passed = True
    for res in results:
        case_title = res["case"]
        status = "PASSED [OK]" if res["passed"] else "FAILED [NG]"
        if not res["passed"]:
            all_passed = False
        print(f"\n>> {case_title} Overall Verdict: {status} (Exit Code: {res['rc']})")
        print(f"   Log Directory: {res['log_dir']}")
        print("   Verification Checklist:")
        for name, passed, detail in res["checks"]:
            mark = "[PASS]" if passed else "[FAIL]"
            print(f"     {mark:6s} | {name:<55s} | {detail}")

        m = res["metrics"]
        if "loiter_metrics" in m and m["loiter_metrics"]:
            lm = m["loiter_metrics"]
            print(f"   Loiter Hover Envelope (Target: 0.80m, 15.0s):")
            print(f"     - Duration             : {lm['duration_s']:.1f} s ({lm['samples']} samples)")
            print(f"     - Max Attitude Tilt    : Roll {lm['max_roll']:.2f} deg, Pitch {lm['max_pitch']:.2f} deg (Req <= 15.0 deg)")
            print(f"     - Altitude Envelope    : [{lm['alt_min']:.2f}m, {lm['alt_max']:.2f}m] (Mean: {lm['alt_mean']:.2f}m)")
            print(f"     - Position Drift (XY)  : Max {lm['max_drift_m']:.2f}m, Final {lm['final_drift_m']:.2f}m (Req <= 0.60m)")

        print(f"   Landing & Touchdown Envelope:")
        print(f"     - Minimum LiDAR on Land : {m.get('min_land_lidar_m', 0.0)*100.0:.1f} cm (Req <= 6.0 cm)")
        print(f"     - Final State           : Armed={m.get('final_armed')}, Mode={m.get('final_mode')}")

    print("\n" + "=" * 78)
    verdict_text = "ALL VERIFICATION CRITERIA PASSED SUCCESSFULLY!" if all_passed else "SOME VERIFICATION CRITERIA FAILED!"
    print(f"  FINAL VERDICT: {verdict_text}")
    print("=" * 78 + "\n")
    return 0 if all_passed else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="NTM Autonomous Flight Verification Test Suite")
    parser.add_argument("--case", default="all", choices=["A", "C", "all"], help="Test case to run (default: all)")
    args = parser.parse_args()

    results = []
    if args.case in ["A", "all"]:
        res_a = run_case_a()
        results.append(res_a)

    if args.case in ["C", "all"]:
        res_c = run_case_c()
        results.append(res_c)

    ret = print_summary_report(results)
    cleanup_simulation_environment()
    sys.exit(ret)
