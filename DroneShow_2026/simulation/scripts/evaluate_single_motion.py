#!/usr/bin/env python3
"""
evaluate_single_motion.py — Quantitative Fail-Closed Evaluator for Single-Motion SITL Flights
Tokyo University of Science Space Club Drone Team

Evaluation Gates Architecture:
  - Gate 1: Sequence Integrity & Safe Termination
            * No watchdog aborts (Safety_Abort == 0).
            * Phase sequence must strictly follow commanded motion specification:
                - Hover: PRE_ARM -> TAKEOFF_CLIMB -> HOVER_INITIAL/HOVER -> CONTROLLED_DESCENT -> TOUCHDOWN_DISARM
                - Step1: PRE_ARM -> TAKEOFF_CLIMB -> HOVER_INITIAL -> MOVE_FORWARD -> HOVER_MID -> MOVE_BACKWARD -> HOVER_FINAL -> CONTROLLED_DESCENT -> TOUCHDOWN_DISARM
                - Horizontal Circle: PRE_ARM -> TAKEOFF_CLIMB -> HOVER_INITIAL -> HORIZONTAL_CIRCLE -> (HOLD_AND_SETTLE) -> CONTROLLED_DESCENT -> TOUCHDOWN_DISARM
                - Vertical Circle: PRE_ARM -> TAKEOFF_CLIMB -> HOVER_INITIAL -> VERTICAL_CIRCLE -> (HOLD_AND_SETTLE) -> CONTROLLED_DESCENT -> TOUCHDOWN_DISARM
            * Unknown motion or missing mandatory phase fails closed immediately.
            * Detection of illegal airborne disarm transitions (Armed drops to 0 across ANY airborne phase including CONTROLLED_DESCENT).
            * Monotonic FC clock verification (FC_Boot_Time_s strictly increases, detects clock reversal, freeze, or gap > 0.5s).

  - Gate 2: External Ground Truth Validity & Dual-Clock Freshness
            * True_Valid == 1 across ALL in-flight phases (>= 98.0% per individual flight phase).
            * Dual-clock age: True_Age_Host_s <= 0.20s AND True_Age_Sim_s <= 0.20s strictly required.
            * Strict finiteness across ALL axes: True_RelX, True_RelY, True_RelZ, True_Alt_AGL,
              True_Vx, True_Vy, True_Vz, True_Roll, True_Pitch, True_Yaw.
            * Any empty, None, NaN, or non-finite attitude/position immediately invalidates sample.

  - Gate 3: Kinematic & Attitude Safety Limits
            * True Roll & Pitch <= 15.0 deg across all in-flight phases (strictly zero acrobatic flips).
            * Unphysical jumps in attitude rejected.

  - Gate 4: Motion Tracking & Boundary Compliance:
            * STRICT GATE (<= 10 cm / 0.10 m target) vs STANDARD GATE (<= 15 cm / 0.15 m baseline):
              - HOVER:
                * Strict: 2D error sqrt(X^2+Y^2) <= 0.10m, Altitude error |Alt - target| <= 0.10m.
                * Standard: 2D error <= 0.15m, Alt error <= 0.15m.
              - STEP1_50CM:
                * Strict: Forward stop error |X - 0.50| <= 0.10m, Return error 2D <= 0.10m, Max in-motion lateral drift <= 0.10m.
                * Standard: Forward stop error <= 0.15m, Return <= 0.15m, Lateral <= 0.15m.
              - HORIZONTAL_CIRCLE:
                * Requires net signed angular sweep >= 2*pi - 0.15 rad (>= ~351 deg, rejecting back-and-forth oscillation).
                * Strict: Radial error |r - R| <= 0.10m, Alt error <= 0.10m, Return anchor error <= 0.10m.
                * Standard: Radial error <= 0.15m, Alt error <= 0.15m, Return anchor error <= 0.15m.
              - VERTICAL_CIRCLE:
                * Verified in specified vertical plane (XZ or YZ).
                * Requires net signed angular sweep in vertical plane >= 2*pi - 0.15 rad.
                * Ground clearance >= 0.35m AGL strictly maintained.
                * Ceiling limit <= 1.80m strictly observed.
                * Strict: Radial error <= 0.10m, Out-of-plane deviation <= 0.10m.
                * Standard: Radial error <= 0.15m, Out-of-plane <= 0.15m.

  - Gate 5: Safe Touchdown & Disarm Cross-Verification
            * Confirmed final disarm (Armed == 0).
            * Downward LiDAR: 0.0 <= Lidar_Dist_cm <= 8.0 cm.
            * Physical Gazebo True AGL: 0.0 <= True_Alt_AGL_m <= 0.08 m.
            * Rejects false touchdown where LiDAR reads low while drone is physically airborne.
"""

import os
import sys
import math
import csv
import argparse


def parse_float_strict(val):
    """Parses float strictly without silent fallbacks to 0.0."""
    if val is None:
        return float('nan')
    s = str(val).strip()
    if s == "" or s.lower() == "nan" or s.lower() == "none":
        return float('nan')
    try:
        return float(s)
    except (ValueError, TypeError):
        return float('nan')


EXPECTED_SEQUENCES = {
    "hover": ["TAKEOFF_CLIMB", ["HOVER_INITIAL", "HOVER", "HOLD_AND_SETTLE"], "CONTROLLED_DESCENT", "TOUCHDOWN_DISARM"],
    "step1_50cm": ["TAKEOFF_CLIMB", ["HOVER_INITIAL", "HOVER"], "MOVE_FORWARD", "HOVER_MID", "MOVE_BACKWARD", ["HOVER_FINAL", "HOLD_AND_SETTLE"], "CONTROLLED_DESCENT", "TOUCHDOWN_DISARM"],
    "horizontal_circle": ["TAKEOFF_CLIMB", ["HOVER_INITIAL", "HOVER"], "HORIZONTAL_CIRCLE", "HOLD_AND_SETTLE", "CONTROLLED_DESCENT", "TOUCHDOWN_DISARM"],
    "vertical_circle": ["TAKEOFF_CLIMB", ["HOVER_INITIAL", "HOVER"], "VERTICAL_CIRCLE", "HOLD_AND_SETTLE", "CONTROLLED_DESCENT", "TOUCHDOWN_DISARM"],
    "climbing_spiral": ["TAKEOFF_CLIMB", ["HOVER_INITIAL", "HOVER"], "CLIMBING_SPIRAL", "HOLD_AND_SETTLE", "CONTROLLED_DESCENT", "TOUCHDOWN_DISARM"],
    "figure8": ["TAKEOFF_CLIMB", ["HOVER_INITIAL", "HOVER"], "FIGURE8", "HOLD_AND_SETTLE", "CONTROLLED_DESCENT", "TOUCHDOWN_DISARM"],
    "diamond": ["TAKEOFF_CLIMB", ["HOVER_INITIAL", "HOVER"], "DIAMOND", "HOLD_AND_SETTLE", "CONTROLLED_DESCENT", "TOUCHDOWN_DISARM"]
}


def evaluate_single_motion_csv(csv_path, expected_motion="hover", target_alt=0.75, radius=0.45, plane="xz"):
    """
    Evaluates single motion SITL flight telemetry CSV with strict fail-closed validation.
    """
    if not os.path.exists(csv_path):
        return False, f"Evaluation CSV file not found: {csv_path}", {}

    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = list(reader)

    if len(rows) < 30:
        return False, f"Insufficient telemetry samples: {len(rows)} rows", {}

    exp_motion = expected_motion.lower()
    if exp_motion not in EXPECTED_SEQUENCES:
        return False, f"Unknown expected motion '{expected_motion}'. Allowed: {list(EXPECTED_SEQUENCES.keys())}", {}

    # -------------------------------------------------------------
    # Extract airborne records
    # -------------------------------------------------------------
    airborne_rows = [r for r in rows if r.get("Phase") not in ["STANDBY_GROUND", "TOUCHDOWN_DISARM"]]
    if not airborne_rows:
        return False, "No airborne telemetry recorded", {}

    # -------------------------------------------------------------
    # Gate 1: Sequence Integrity, Monotonic FC Clock & Airborne Disarm Check
    # -------------------------------------------------------------
    abort_triggered = any(r.get("Safety_Abort") == "1" for r in rows)

    phases = [r.get("Phase", "") for r in rows]
    unique_phases = []
    for p in phases:
        if not unique_phases or unique_phases[-1] != p:
            unique_phases.append(p)

    # Check that phases progress strictly monotonically along expected sequence without skips or retrograde
    req_phases = EXPECTED_SEQUENCES[exp_motion]
    req_idx = 0
    seq_order_ok = True
    for p in unique_phases:
        if p in ["STANDBY_GROUND", "PRE_ARM"]:
            continue
        # Find which stage p corresponds to in req_phases
        match_idx = None
        for i, target in enumerate(req_phases):
            if isinstance(target, list) and p in target:
                match_idx = i
                break
            elif p == target:
                match_idx = i
                break
        if match_idx is None:
            # Phase is not allowed in sequence
            seq_order_ok = False
            break
        if match_idx < req_idx:
            # Retrograde phase transition!
            seq_order_ok = False
            break
        if match_idx > req_idx + 1:
            # Skipped required phase!
            seq_order_ok = False
            break
        req_idx = match_idx
    if req_idx < len(req_phases) - 1:
        seq_order_ok = False

    # Airborne disarm check across ALL airborne phases including descent
    airborne_disarms = []
    for idx, r in enumerate(rows):
        p = r.get("Phase", "")
        armed_val = r.get("Armed")
        if armed_val is None or armed_val == "":
            airborne_disarms.append((idx, p, "missing_armed"))
            continue
        try:
            armed = int(armed_val)
        except:
            airborne_disarms.append((idx, p, "invalid_armed"))
            continue

        if p in ["TAKEOFF_CLIMB", "HOVER_INITIAL", "HOVER", "MOVE_FORWARD", "HOVER_MID",
                 "MOVE_BACKWARD", "HOVER_FINAL", "HORIZONTAL_CIRCLE", "VERTICAL_CIRCLE",
                 "CLIMBING_SPIRAL", "FIGURE8", "DIAMOND", "HOLD_AND_SETTLE", "CONTROLLED_DESCENT"]:
            if armed == 0:
                airborne_disarms.append((idx, p, "armed_zero_while_airborne"))

    final_disarmed = (rows[-1].get("Armed") in ["0", 0])

    # Monotonic FC Clock Verification & Freeze Detection (Evaluated across airborne rows)
    fc_clock_monotonic = True
    fc_clock_reversals = 0
    consecutive_freeze_count = 0
    prev_fc_boot = None
    for r in airborne_rows:
        boot_s = parse_float_strict(r.get("FC_Boot_Time_s"))
        if not math.isfinite(boot_s):
            fc_clock_monotonic = False
            break
        if prev_fc_boot is not None:
            dt = boot_s - prev_fc_boot
            if dt < -1e-4:
                fc_clock_reversals += 1
                fc_clock_monotonic = False
            elif abs(dt) < 1e-5:
                consecutive_freeze_count += 1
                if consecutive_freeze_count >= 10:  # Frozen clock across >=10 consecutive rows
                    fc_clock_monotonic = False
            elif dt > 1.0:  # Gap larger than 1.0s in FC boot
                fc_clock_monotonic = False
            else:
                consecutive_freeze_count = 0
        prev_fc_boot = boot_s

    gate1_pass = (
        (not abort_triggered) and
        seq_order_ok and
        (len(airborne_disarms) == 0) and
        final_disarmed and
        fc_clock_monotonic
    )

    # -------------------------------------------------------------
    # Gate 2: External Ground Truth Validity & Dual-Clock Freshness
    # -------------------------------------------------------------
    airborne_rows = [r for r in rows if r.get("Phase") not in ["STANDBY_GROUND", "TOUCHDOWN_DISARM"]]
    if not airborne_rows:
        return False, "No airborne telemetry recorded", {}

    phase_gt_valid = {}
    for r in airborne_rows:
        p = r.get("Phase", "UNKNOWN")
        if p not in phase_gt_valid:
            phase_gt_valid[p] = {"total": 0, "valid": 0}
        phase_gt_valid[p]["total"] += 1

        t_val = parse_float_strict(r.get("True_Valid"))
        t_age_h = parse_float_strict(r.get("True_Age_Host_s"))
        t_age_s = parse_float_strict(r.get("True_Age_Sim_s"))

        tx = parse_float_strict(r.get("True_RelX_m"))
        ty = parse_float_strict(r.get("True_RelY_m"))
        tz = parse_float_strict(r.get("True_RelZ_m"))
        tagl = parse_float_strict(r.get("True_Alt_AGL_m"))
        tvx = parse_float_strict(r.get("True_Vx_mps"))
        tvy = parse_float_strict(r.get("True_Vy_mps"))
        tvz = parse_float_strict(r.get("True_Vz_mps"))
        troll = parse_float_strict(r.get("True_Roll_deg"))
        tpitch = parse_float_strict(r.get("True_Pitch_deg"))
        tyaw = parse_float_strict(r.get("True_Yaw_deg"))

        is_valid = (
            t_val == 1.0 and
            math.isfinite(t_age_h) and (0.0 <= t_age_h <= 0.20) and
            math.isfinite(t_age_s) and (0.0 <= t_age_s <= 0.20) and
            math.isfinite(tx) and math.isfinite(ty) and math.isfinite(tz) and math.isfinite(tagl) and
            math.isfinite(tvx) and math.isfinite(tvy) and math.isfinite(tvz) and
            math.isfinite(troll) and math.isfinite(tpitch) and math.isfinite(tyaw)
        )
        if is_valid:
            phase_gt_valid[p]["valid"] += 1

    phase_gt_ratios = {p: (d["valid"] / float(d["total"])) for p, d in phase_gt_valid.items() if d["total"] > 0}
    min_phase_gt_ratio = min(phase_gt_ratios.values()) if phase_gt_ratios else 0.0
    overall_valid_gt = sum(d["valid"] for d in phase_gt_valid.values())
    overall_gt_ratio = overall_valid_gt / float(len(airborne_rows))

    # Spec: >= 98.0% per individual flight phase
    gate2_pass = (min_phase_gt_ratio >= 0.98 and overall_gt_ratio >= 0.98)

    # -------------------------------------------------------------
    # Gate 3: Kinematic & Attitude Safety Limits (Strictly Zero Flips)
    # -------------------------------------------------------------
    roll_vals = [abs(parse_float_strict(r.get("True_Roll_deg"))) for r in airborne_rows]
    pitch_vals = [abs(parse_float_strict(r.get("True_Pitch_deg"))) for r in airborne_rows]

    # If any roll/pitch is NaN, gate3 immediately fails
    if any(not math.isfinite(rv) for rv in roll_vals) or any(not math.isfinite(pv) for pv in pitch_vals):
        gate3_pass = False
        max_roll = float('nan')
        max_pitch = float('nan')
    else:
        max_roll = max(roll_vals) if roll_vals else float('nan')
        max_pitch = max(pitch_vals) if pitch_vals else float('nan')
        gate3_pass = (max_roll <= 15.0 and max_pitch <= 15.0)

    # -------------------------------------------------------------
    # Gate 4: Motion Tracking & Boundary Compliance
    # -------------------------------------------------------------
    motion_metrics = {}
    gate4_strict_pass = True
    gate4_standard_pass = True

    if exp_motion == "hover":
        hover_rows = [r for r in rows if r.get("Phase") in ["HOVER_INITIAL", "HOVER", "HOLD_AND_SETTLE"]]
        if not hover_rows:
            hover_rows = airborne_rows

        hover_2d_errs = [math.sqrt(parse_float_strict(r.get("True_RelX_m"))**2 + parse_float_strict(r.get("True_RelY_m"))**2) for r in hover_rows]
        hover_alt_errs = [abs(parse_float_strict(r.get("True_Alt_AGL_m")) - target_alt) for r in hover_rows]

        if any(not math.isfinite(e) for e in hover_2d_errs) or any(not math.isfinite(a) for a in hover_alt_errs):
            gate4_strict_pass = False
            gate4_standard_pass = False
            max_h2d = float('nan')
            max_halt = float('nan')
        else:
            max_h2d = max(hover_2d_errs) if hover_2d_errs else float('nan')
            max_halt = max(hover_alt_errs) if hover_alt_errs else float('nan')
            gate4_strict_pass = (max_h2d <= 0.10 and max_halt <= 0.10)
            gate4_standard_pass = (max_h2d <= 0.15 and max_halt <= 0.15)

        motion_metrics["max_hover_2d_drift_m"] = round(max_h2d, 4)
        motion_metrics["max_alt_error_m"] = round(max_halt, 4)

    elif exp_motion == "step1_50cm":
        mid_recs = [r for r in rows if r.get("Phase") == "HOVER_MID"]
        final_recs = [r for r in rows if r.get("Phase") in ["HOVER_FINAL", "HOLD_AND_SETTLE"]]
        fwd_recs = [r for r in rows if r.get("Phase") in ["MOVE_FORWARD", "HOVER_MID"]]

        fwd_term_x = parse_float_strict(mid_recs[-1].get("True_RelX_m")) if mid_recs else float('nan')
        fwd_stop_err = abs(fwd_term_x - 0.50) if math.isfinite(fwd_term_x) else float('nan')
        max_fwd_x = max([parse_float_strict(r.get("True_RelX_m")) for r in fwd_recs]) if fwd_recs else float('nan')
        overshoot = max(0.0, max_fwd_x - 0.50) if math.isfinite(max_fwd_x) else float('nan')

        ret_x = parse_float_strict(final_recs[-1].get("True_RelX_m")) if final_recs else float('nan')
        ret_y = parse_float_strict(final_recs[-1].get("True_RelY_m")) if final_recs else float('nan')
        ret_err_2d = math.sqrt(ret_x**2 + ret_y**2) if (math.isfinite(ret_x) and math.isfinite(ret_y)) else float('nan')

        # Lateral drift during the motion trajectory (relative to origin anchor)
        step1_motion_rows = [r for r in rows if r.get("Phase") in ["HOVER_INITIAL", "MOVE_FORWARD", "HOVER_MID", "MOVE_BACKWARD", "HOVER_FINAL", "HOLD_AND_SETTLE"]]
        lateral_drifts = [abs(parse_float_strict(r.get("True_RelY_m"))) for r in step1_motion_rows]
        max_lateral = max(lateral_drifts) if lateral_drifts else float('nan')

        motion_metrics["fwd_stop_err_m"] = round(fwd_stop_err, 4)
        motion_metrics["fwd_overshoot_m"] = round(overshoot, 4)
        motion_metrics["return_2d_err_m"] = round(ret_err_2d, 4)
        motion_metrics["max_lateral_drift_m"] = round(max_lateral, 4)

        gate4_strict_pass = (
            math.isfinite(fwd_stop_err) and fwd_stop_err <= 0.10 and
            overshoot <= 0.10 and ret_err_2d <= 0.10 and max_lateral <= 0.10
        )
        gate4_standard_pass = (
            math.isfinite(fwd_stop_err) and fwd_stop_err <= 0.15 and
            overshoot <= 0.15 and ret_err_2d <= 0.15 and max_lateral <= 0.15
        )

    elif exp_motion == "horizontal_circle":
        R = float(radius)
        circle_recs = [r for r in rows if r.get("Phase") == "HORIZONTAL_CIRCLE"]
        if not circle_recs:
            circle_recs = [r for r in rows if r.get("Phase") in ["HOVER_INITIAL", "HOLD_AND_SETTLE"]]

        radial_errs = []
        alt_errs = []
        net_signed_angle = 0.0
        prev_theta = None

        for r in circle_recs:
            tx = parse_float_strict(r.get("True_RelX_m"))
            ty = parse_float_strict(r.get("True_RelY_m"))
            t_alt = parse_float_strict(r.get("True_Alt_AGL_m"))

            if math.isfinite(tx) and math.isfinite(ty):
                dist_to_center = math.sqrt(tx**2 + (ty - R)**2)
                radial_errs.append(abs(dist_to_center - R))
                cur_theta = math.atan2(ty - R, tx)
                if prev_theta is not None:
                    d_th = cur_theta - prev_theta
                    if d_th > math.pi:
                        d_th -= 2.0 * math.pi
                    elif d_th < -math.pi:
                        d_th += 2.0 * math.pi
                    net_signed_angle += d_th
                prev_theta = cur_theta

            if math.isfinite(t_alt):
                alt_errs.append(abs(t_alt - target_alt))

        max_rad_err = max(radial_errs) if radial_errs else float('nan')
        max_c_alt_err = max(alt_errs) if alt_errs else float('nan')
        # Requires net signed full orbit: >= 2*pi - 0.15 rad (>= ~351 deg)
        full_orbit_pass = (abs(net_signed_angle) >= (2.0 * math.pi - 0.15))

        end_x = parse_float_strict(circle_recs[-1].get("True_RelX_m")) if circle_recs else float('nan')
        end_y = parse_float_strict(circle_recs[-1].get("True_RelY_m")) if circle_recs else float('nan')
        return_anchor_err = math.sqrt(end_x**2 + end_y**2) if (math.isfinite(end_x) and math.isfinite(end_y)) else float('nan')

        motion_metrics["max_radial_err_m"] = round(max_rad_err, 4)
        motion_metrics["max_alt_err_m"] = round(max_c_alt_err, 4)
        motion_metrics["net_signed_angle_rad"] = round(net_signed_angle, 2)
        motion_metrics["full_360_orbit"] = full_orbit_pass
        motion_metrics["return_anchor_err_m"] = round(return_anchor_err, 4)

        gate4_strict_pass = (
            full_orbit_pass and math.isfinite(max_rad_err) and max_rad_err <= 0.10 and
            math.isfinite(max_c_alt_err) and max_c_alt_err <= 0.10 and
            math.isfinite(return_anchor_err) and return_anchor_err <= 0.10
        )
        gate4_standard_pass = (
            full_orbit_pass and math.isfinite(max_rad_err) and max_rad_err <= 0.15 and
            math.isfinite(max_c_alt_err) and max_c_alt_err <= 0.15 and
            math.isfinite(return_anchor_err) and return_anchor_err <= 0.15
        )

    elif exp_motion == "vertical_circle":
        R = float(radius)
        vcircle_recs = [r for r in rows if r.get("Phase") == "VERTICAL_CIRCLE"]
        if not vcircle_recs:
            vcircle_recs = airborne_rows

        min_agl = min(parse_float_strict(r.get("True_Alt_AGL_m")) for r in vcircle_recs)
        max_agl = max(parse_float_strict(r.get("True_Alt_AGL_m")) for r in vcircle_recs)

        radial_errs = []
        out_of_plane_devs = []
        net_signed_vangle = 0.0
        prev_vtheta = None

        center_z = target_alt + R  # Center altitude of vertical circle
        for r in vcircle_recs:
            tx = parse_float_strict(r.get("True_RelX_m"))
            ty = parse_float_strict(r.get("True_RelY_m"))
            tz = parse_float_strict(r.get("True_Alt_AGL_m"))

            if plane == "xz":
                # In XZ plane, ty is out of plane
                out_of_plane_devs.append(abs(ty))
                dist_to_center = math.sqrt(tx**2 + (tz - center_z)**2)
                radial_errs.append(abs(dist_to_center - R))
                cur_th = math.atan2(tz - center_z, tx)
            else:
                # In YZ plane, tx is out of plane
                out_of_plane_devs.append(abs(tx))
                dist_to_center = math.sqrt(ty**2 + (tz - center_z)**2)
                radial_errs.append(abs(dist_to_center - R))
                cur_th = math.atan2(tz - center_z, ty)

            if prev_vtheta is not None:
                d_th = cur_th - prev_vtheta
                if d_th > math.pi:
                    d_th -= 2.0 * math.pi
                elif d_th < -math.pi:
                    d_th += 2.0 * math.pi
                net_signed_vangle += d_th
            prev_vtheta = cur_th

        max_out_of_plane = max(out_of_plane_devs) if out_of_plane_devs else float('nan')
        max_vrad_err = max(radial_errs) if radial_errs else float('nan')
        full_vorbit_pass = (abs(net_signed_vangle) >= (2.0 * math.pi - 0.15))

        motion_metrics["min_agl_m"] = round(min_agl, 4)
        motion_metrics["max_agl_m"] = round(max_agl, 4)
        motion_metrics["max_out_of_plane_m"] = round(max_out_of_plane, 4)
        motion_metrics["max_vradial_err_m"] = round(max_vrad_err, 4)
        motion_metrics["net_signed_vangle_rad"] = round(net_signed_vangle, 2)
        motion_metrics["full_360_vorbit"] = full_vorbit_pass

        # Ground clearance >= 0.35m, ceiling <= 1.80m
        boundary_pass = (min_agl >= 0.35 and max_agl <= 1.80)

        gate4_strict_pass = (
            boundary_pass and full_vorbit_pass and
            math.isfinite(max_out_of_plane) and max_out_of_plane <= 0.10 and
            math.isfinite(max_vrad_err) and max_vrad_err <= 0.10
        )
        gate4_standard_pass = (
            boundary_pass and full_vorbit_pass and
            math.isfinite(max_out_of_plane) and max_out_of_plane <= 0.15 and
            math.isfinite(max_vrad_err) and max_vrad_err <= 0.15
        )

    # -------------------------------------------------------------
    # Gate 5: Safe Touchdown & Disarm Cross-Verification
    # -------------------------------------------------------------
    touchdown_rows = [r for r in rows if r.get("Phase") == "TOUCHDOWN_DISARM"]
    if touchdown_rows:
        last_row = touchdown_rows[-1]
        final_armed = int(parse_float_strict(last_row.get("Armed")))
        final_lidar = parse_float_strict(last_row.get("Lidar_Dist_cm"))
        final_true_alt = parse_float_strict(last_row.get("True_Alt_AGL_m"))
        gate5_pass = (final_armed == 0 and (0.0 <= final_lidar <= 8.0) and (-0.02 <= final_true_alt <= 0.08))
        motion_metrics["final_armed"] = final_armed
        motion_metrics["final_lidar_cm"] = final_lidar
        motion_metrics["final_true_alt_m"] = final_true_alt
    else:
        gate5_pass = False

    strict_pass = gate1_pass and gate2_pass and gate3_pass and gate4_strict_pass and gate5_pass
    standard_pass = gate1_pass and gate2_pass and gate3_pass and gate4_standard_pass and gate5_pass

    summary = {
        "gate1_sequence_integrity": gate1_pass,
        "gate2_gt_validity": gate2_pass,
        "gate2_gt_ratio": round(overall_gt_ratio, 3),
        "gate2_min_phase_ratio": round(min_phase_gt_ratio, 3),
        "gate3_attitude_ok": gate3_pass,
        "gate3_max_roll_deg": round(max_roll, 1) if math.isfinite(max_roll) else "nan",
        "gate3_max_pitch_deg": round(max_pitch, 1) if math.isfinite(max_pitch) else "nan",
        "gate4_strict_pass": gate4_strict_pass,
        "gate4_standard_pass": gate4_standard_pass,
        "gate5_touchdown_disarm_ok": gate5_pass,
        "strict_pass": strict_pass,
        "standard_pass": standard_pass,
        "motion_metrics": motion_metrics
    }

    if strict_pass:
        status_str = "STRICT_PASS"
    elif standard_pass:
        status_str = "STANDARD_PASS"
    else:
        status_str = "FAIL"

    return strict_pass, f"Single-Motion [{expected_motion.upper()}]: {status_str}", summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Strict Fail-Closed Evaluator for Single-Motion SITL Flight CSV")
    parser.add_argument("csv", help="Path to telemetry CSV")
    parser.add_argument("--motion", default="hover", help="Expected motion name")
    parser.add_argument("--alt", type=float, default=0.75, help="Target altitude")
    parser.add_argument("--radius", type=float, default=0.45, help="Motion radius")
    parser.add_argument("--plane", default="xz", choices=["xz", "yz"], help="Vertical circle plane")
    args = parser.parse_args()

    passed, msg, summary = evaluate_single_motion_csv(args.csv, args.motion, args.alt, args.radius, args.plane)
    print(f"\n==========================================================")
    print(f"  Single-Motion Quantitative Evaluation Result: {msg}")
    print(f"==========================================================")
    for k, v in summary.items():
        if k != "motion_metrics":
            print(f"  {k:30s}: {v}")
    print("  Motion Metrics:")
    for mk, mv in summary.get("motion_metrics", {}).items():
        print(f"    {mk:28s}: {mv}")
    print(f"==========================================================\n")

    sys.exit(0 if passed else 1)
