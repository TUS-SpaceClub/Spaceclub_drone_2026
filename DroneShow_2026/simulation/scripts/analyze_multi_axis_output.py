#!/usr/bin/env python3
"""
analyze_multi_axis_output.py — Quantitative Analysis of Multi-Axis RC Response
Tokyo University of Science Space Club Drone Team

Analyzes diagnostics_multi_axis_rc_response.csv:
1. Validates Sign Consistency across Pitch and Roll axes (Attitude & Velocity)
2. Computes Scale Discrepancies (EKF Estimated vs Gazebo Ground Truth)
3. Computes Time Lags (Command Onset -> Attitude Peak -> Velocity Peak)
4. Evaluates Optical Flow & LiDAR correlation
"""

import os
import sys
import numpy as np
import pandas as pd

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
LOG_DIR = os.path.join(SIM_DIR, "logs")


def analyze_csv(csv_path):
    if not os.path.exists(csv_path):
        print(f"ERROR: CSV file not found: {csv_path}")
        return False

    df = pd.read_csv(csv_path)
    print("=" * 80)
    print(f"  QUANTITATIVE MULTI-AXIS DIAGNOSTIC REPORT: {os.path.basename(csv_path)}")
    print("=" * 80)
    print(f"Total Rows Logged: {len(df)}")

    valid_mask = (df["True_Valid"] == 1)
    df_valid = df[valid_mask].copy()
    valid_count = len(df_valid)
    print(f"Valid Ground Truth Rows: {valid_count} / {len(df)} ({valid_count/len(df)*100:.1f}%)")
    mean_host_age = df_valid["True_Host_Age_s"].mean()
    max_host_age = df_valid["True_Host_Age_s"].max()
    print(f"True Host Age: Mean = {mean_host_age:.3f}s | Max = {max_host_age:.3f}s")
    print("-" * 80)

    phases = df["Phase"].unique()

    # Table of Phase Metrics
    print(f"{'Phase':<22} | {'Dur(s)':<6} | {'Cmd P/R':<9} | {'Est Pit/Rll':<14} | {'True Pit/Rll':<14} | {'Est Vx/Vy (m/s)':<17} | {'True Vx/Vy (m/s)':<17}")
    print("-" * 110)

    phase_metrics = {}

    for p in phases:
        sub = df_valid[df_valid["Phase"] == p]
        if len(sub) == 0:
            continue
        dur = sub["Time_s"].iloc[-1] - sub["Time_s"].iloc[0]
        cmd_p = sub["Cmd_Pitch_PWM"].mean()
        cmd_r = sub["Cmd_Roll_PWM"].mean()
        est_pitch = sub["Est_Pitch_deg"].mean()
        est_roll = sub["Est_Roll_deg"].mean()
        true_pitch = sub["True_Pitch_deg"].mean()
        true_roll = sub["True_Roll_deg"].mean()
        est_vx = sub["Est_Vx_mps"].mean()
        est_vy = sub["Est_Vy_mps"].mean()
        true_vx = sub["True_Vx_mps"].mean()
        true_vy = sub["True_Vy_mps"].mean()

        phase_metrics[p] = {
            "sub": sub,
            "dur": dur,
            "cmd_p": cmd_p, "cmd_r": cmd_r,
            "est_pitch": est_pitch, "true_pitch": true_pitch,
            "est_roll": est_roll, "true_roll": true_roll,
            "est_vx": est_vx, "true_vx": true_vx,
            "est_vy": est_vy, "true_vy": true_vy,
            "peak_est_pitch": sub["Est_Pitch_deg"].min() if "FORWARD" in p else sub["Est_Pitch_deg"].max(),
            "peak_true_pitch": sub["True_Pitch_deg"].min() if "FORWARD" in p else sub["True_Pitch_deg"].max(),
            "peak_est_roll": sub["Est_Roll_deg"].max() if "RIGHT" in p else sub["Est_Roll_deg"].min(),
            "peak_true_roll": sub["True_Roll_deg"].max() if "RIGHT" in p else sub["True_Roll_deg"].min(),
            "peak_est_vx": sub["Est_Vx_mps"].max() if "FORWARD" in p else sub["Est_Vx_mps"].min(),
            "peak_true_vx": sub["True_Vx_mps"].max() if "FORWARD" in p else sub["True_Vx_mps"].min(),
            "peak_est_vy": sub["Est_Vy_mps"].max() if "RIGHT" in p else sub["Est_Vy_mps"].min(),
            "peak_true_vy": sub["True_Vy_mps"].max() if "RIGHT" in p else sub["True_Vy_mps"].min(),
        }

        print(f"{p:<22} | {dur:6.2f} | {cmd_p:4.0f}/{cmd_r:4.0f} | {est_pitch:+5.1f}°/{est_roll:+5.1f}° | {true_pitch:+5.1f}°/{true_roll:+5.1f}° | {est_vx:+6.3f} / {est_vy:+6.3f} | {true_vx:+6.3f} / {true_vy:+6.3f}")

    print("-" * 110)

    # 1. Sign Consistency Analysis
    print("\n1. SIGN CONSISTENCY EVALUATION")
    print("-" * 80)
    sign_evals = [
        ("PITCH_FORWARD_PULSE", "Cmd Pitch=1400us", "Pitch", "negative",
         lambda m: m["est_pitch"] < 0, lambda m: m["true_pitch"] < 0,
         "Vx (North)", "positive",
         lambda m: m["est_vx"] > 0, lambda m: m["true_vx"] > 0),

        ("PITCH_BACKWARD_PULSE", "Cmd Pitch=1600us", "Pitch", "positive",
         lambda m: m["est_pitch"] > 0, lambda m: m["true_pitch"] > 0,
         "Vx (North)", "negative",
         lambda m: m["est_vx"] < 0, lambda m: m["true_vx"] < 0),

        ("ROLL_RIGHT_PULSE", "Cmd Roll=1600us", "Roll", "positive",
         lambda m: m["est_roll"] > 0, lambda m: m["true_roll"] > 0,
         "Vy (East)", "positive",
         lambda m: m["est_vy"] > 0, lambda m: m["true_vy"] > 0),

        ("ROLL_LEFT_PULSE", "Cmd Roll=1400us", "Roll", "negative",
         lambda m: m["est_roll"] < 0, lambda m: m["true_roll"] < 0,
         "Vy (East)", "negative",
         lambda m: m["est_vy"] < 0, lambda m: m["true_vy"] < 0),
    ]

    for phase, desc, att_name, att_exp, att_ekf_fn, att_true_fn, vel_name, vel_exp, vel_ekf_fn, vel_true_fn in sign_evals:
        if phase in phase_metrics:
            m = phase_metrics[phase]
            att_ekf_ok = att_ekf_fn(m)
            att_true_ok = att_true_fn(m)
            vel_ekf_ok = vel_ekf_fn(m)
            vel_true_ok = vel_true_fn(m)

            print(f"[{phase}] ({desc}):")
            print(f"  - Attitude {att_name} (Expected {att_exp}): EKF={m['est_pitch' if 'Pitch' in att_name else 'est_roll']:+.2f}° ({'MATCH' if att_ekf_ok else 'REVERSED'}) | True={m['true_pitch' if 'Pitch' in att_name else 'true_roll']:+.2f}° ({'MATCH' if att_true_ok else 'REVERSED'})")
            print(f"  - Velocity {vel_name} (Expected {vel_exp}): EKF={m['est_vx' if 'Vx' in vel_name else 'est_vy']:+.3f}m/s ({'MATCH' if vel_ekf_ok else 'REVERSED'}) | True={m['true_vx' if 'Vx' in vel_name else 'true_vy']:+.3f}m/s ({'MATCH' if vel_true_ok else 'REVERSED'})")

    # 2. Scale Discrepancies
    print("\n2. SCALE DISCREPANCY EVALUATION")
    print("-" * 80)
    for p in ["PITCH_FORWARD_PULSE", "PITCH_BACKWARD_PULSE", "ROLL_RIGHT_PULSE", "ROLL_LEFT_PULSE"]:
        if p in phase_metrics:
            m = phase_metrics[p]
            if "PITCH" in p:
                ratio_att = (m["peak_est_pitch"] / m["peak_true_pitch"]) if abs(m["peak_true_pitch"]) > 0.1 else float('nan')
                ratio_vel = (m["peak_est_vx"] / m["peak_true_vx"]) if abs(m["peak_true_vx"]) > 0.01 else float('nan')
                print(f"[{p}]:")
                print(f"  Pitch Peak: EKF={m['peak_est_pitch']:+.2f}° | True={m['peak_true_pitch']:+.2f}° | Scale Ratio (EKF/True) = {ratio_att:.2f}")
                print(f"  Vx Peak   : EKF={m['peak_est_vx']:+.3f}m/s | True={m['peak_true_vx']:+.3f}m/s | Scale Ratio (EKF/True) = {ratio_vel:.2f}")
            else:
                ratio_att = (m["peak_est_roll"] / m["peak_true_roll"]) if abs(m["peak_true_roll"]) > 0.1 else float('nan')
                ratio_vel = (m["peak_est_vy"] / m["peak_true_vy"]) if abs(m["peak_true_vy"]) > 0.01 else float('nan')
                print(f"[{p}]:")
                print(f"  Roll Peak: EKF={m['peak_est_roll']:+.2f}° | True={m['peak_true_roll']:+.2f}° | Scale Ratio (EKF/True) = {ratio_att:.2f}")
                print(f"  Vy Peak  : EKF={m['peak_est_vy']:+.3f}m/s | True={m['peak_true_vy']:+.3f}m/s | Scale Ratio (EKF/True) = {ratio_vel:.2f}")

    # 3. Time Lag Evaluation
    print("\n3. TIME LAG EVALUATION")
    print("-" * 80)
    for p in ["PITCH_FORWARD_PULSE", "ROLL_RIGHT_PULSE"]:
        if p in phase_metrics:
            sub = phase_metrics[p]["sub"]
            t0 = sub["Time_s"].iloc[0]
            if "PITCH" in p:
                idx_est_att = sub["Est_Pitch_deg"].idxmin()
                idx_true_att = sub["True_Pitch_deg"].idxmin()
                idx_est_vel = sub["Est_Vx_mps"].idxmax()
                idx_true_vel = sub["True_Vx_mps"].idxmax()
            else:
                idx_est_att = sub["Est_Roll_deg"].idxmax()
                idx_true_att = sub["True_Roll_deg"].idxmax()
                idx_est_vel = sub["Est_Vy_mps"].idxmax()
                idx_true_vel = sub["True_Vy_mps"].idxmax()

            lag_est_att = sub.loc[idx_est_att, "Time_s"] - t0
            lag_true_att = sub.loc[idx_true_att, "Time_s"] - t0
            lag_est_vel = sub.loc[idx_est_vel, "Time_s"] - t0
            lag_true_vel = sub.loc[idx_true_vel, "Time_s"] - t0

            print(f"[{p}] Response Latency from Command Onset:")
            print(f"  - Attitude Peak Lag: EKF = {lag_est_att:.2f}s | True = {lag_true_att:.2f}s | Diff (EKF - True) = {lag_est_att - lag_true_att:+.2f}s")
            print(f"  - Velocity Peak Lag: EKF = {lag_est_vel:.2f}s | True = {lag_true_vel:.2f}s | Diff (EKF - True) = {lag_est_vel - lag_true_vel:+.2f}s")

    print("=" * 80)
    return True


if __name__ == "__main__":
    target_csv = sys.argv[1] if len(sys.argv) > 1 else os.path.join(LOG_DIR, "diagnostics_multi_axis_rc_response.csv")
    analyze_csv(target_csv)
