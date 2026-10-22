#!/usr/bin/env python3
"""
evaluate_step1_simulation.py — Statistical Evaluation and Graph Generator for Step 1
Tokyo University of Science Space Club Drone Team

Evaluates:
- Phase 1: Takeoff to 0.60m target
- Phase 2: Forward traverse (+0.50m along X)
- Phase 3: Mid hover position holding
- Phase 4: Backward traverse (-0.50m back to 0.00m)
- Phase 5: Origin settlement & touchdown disarm
"""

import os
import sys
import pandas as pd
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
DRONESHOW_DIR = os.path.abspath(os.path.join(SIM_DIR, ".."))
GCS_LOG_DIR = os.path.join(DRONESHOW_DIR, "gcs", "flight_logs")


def evaluate_sim_file(csv_path):
    print(f"=== Evaluating Step 1 Simulated Telemetry: {os.path.basename(csv_path)} ===")
    df = pd.read_csv(csv_path)

    # Relative time
    t0 = df["Time"].iloc[0]
    df["sec"] = df["Time"] - t0

    # Segments
    climb = df[df["Pattern"] == "Step1:TAKEOFF_CLIMB"]
    fwd = df[df["Pattern"] == "Step1:MOVE_FORWARD"]
    mid_hov = df[df["Pattern"] == "Step1:HOVER_MID"]
    bwd = df[df["Pattern"] == "Step1:MOVE_BACKWARD"]
    fin_hov = df[df["Pattern"] == "Step1:HOVER_FINAL"]
    land = df[df["Pattern"] == "Step1:CONTROLLED_DESCENT"]

    # Metrics
    max_alt = df["Alt_m"].max()
    takeoff_reach_alt = climb["Alt_m"].iloc[-1] if len(climb) > 0 else 0.0
    fwd_reach_x = mid_hov["Rel_X_m"].mean() if len(mid_hov) > 0 else 0.0
    bwd_return_x = fin_hov["Rel_X_m"].mean() if len(fin_hov) > 0 else 0.0
    land_touchdown_alt = land["Alt_m"].iloc[-1] if len(land) > 0 else 0.0

    max_roll = df["Roll_deg"].abs().max()
    max_pitch = df["Pitch_deg"].abs().max()
    min_flowq = df[df["Armed"] == 1]["FlowQual"].min()

    print("\n--- Key Performance Envelope (Simulated Step 1) ---")
    print(f"1. Takeoff Altitude Target (0.60m)    : Reached {takeoff_reach_alt:.2f} m (Peak: {max_alt:.2f} m)")
    print(f"2. Forward Traverse Target (+0.50m)   : Reached {fwd_reach_x:+.2f} m")
    print(f"3. Return to Origin Target (0.00m)    : Settled at {bwd_return_x:+.2f} m (Displacement error: {abs(bwd_return_x)*100:.1f} cm)")
    print(f"4. Attitude Stability Envelope        : Max Roll = {max_roll:.1f} deg, Max Pitch = {max_pitch:.1f} deg")
    print(f"5. Optical Flow Quality (Min/Avg)     : Min = {min_flowq}, Avg = {df['FlowQual'].mean():.1f}")
    print(f"6. Touchdown Ground Clearance         : {land_touchdown_alt:.2f} m -> Auto DISARM")

    # Plot
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle("Step 1 Simulated Telemetry: Forward 50cm -> Return -> Landing\n[SIMULATION / SYNTHETIC DATA]", fontsize=14, fontweight="bold")

    # 1. Trajectory (X vs Time and Y vs Time)
    ax1 = axes[0, 0]
    ax1.plot(df["sec"], df["Rel_X_m"], label="Rel X (m) [Forward/Back]", color="#0984E3", lw=2)
    ax1.plot(df["sec"], df["Rel_Y_m"], label="Rel Y (m) [Lateral Drift]", color="#00CEC9", lw=1.5, linestyle="--")
    ax1.axhline(0.50, color="#E17055", linestyle=":", label="Target Forward (+0.50m)")
    ax1.axhline(0.00, color="#636E72", linestyle=":", label="Origin (0.00m)")
    ax1.set_ylabel("Displacement (m)")
    ax1.set_xlabel("Time (s)")
    ax1.set_title("Horizontal Displacement Profile")
    ax1.legend(loc="upper right")
    ax1.grid(True, alpha=0.3)

    # 2. 2D Arena Top-Down Trajectory
    ax2 = axes[0, 1]
    ax2.plot(df["Rel_X_m"], df["Rel_Y_m"], color="#2ED573", lw=2, label="Flight Path")
    ax2.scatter([0.0], [0.0], color="#0984E3", s=100, label="Takeoff / Landing Pad (0, 0)", marker="s")
    ax2.scatter([0.5], [0.0], color="#E17055", s=100, label="Turnaround Target (0.5, 0)", marker="*")
    ax2.set_xlim(-0.3, 0.8)
    ax2.set_ylim(-0.5, 0.5)
    ax2.set_xlabel("X (m) [Forward]")
    ax2.set_ylabel("Y (m) [Right]")
    ax2.set_title("2D Arena Top-Down Trajectory")
    ax2.legend(loc="upper right")
    ax2.grid(True, alpha=0.3)

    # 3. Altitude Profile
    ax3 = axes[1, 0]
    ax3.plot(df["sec"], df["Alt_m"], color="#E67E22", lw=2, label="LiDAR AGL (m)")
    ax3.axhline(0.60, color="#27AE60", linestyle=":", label="Target Hover (0.60m)")
    ax3.axhline(0.06, color="#C0392B", linestyle=":", label="Touchdown Disarm (0.06m)")
    ax3.set_ylabel("Altitude (m)")
    ax3.set_xlabel("Time (s)")
    ax3.set_title("Vertical Profile (AltHold Climb -> Loiter -> Land)")
    ax3.legend(loc="upper right")
    ax3.grid(True, alpha=0.3)

    # 4. Pitch & Roll Attitude
    ax4 = axes[1, 1]
    ax4.plot(df["sec"], df["Pitch_deg"], color="#8E44AD", lw=2, label="Pitch (deg) [Tilt Cmd]")
    ax4.plot(df["sec"], df["Roll_deg"], color="#16A085", lw=1.5, linestyle="--", label="Roll (deg)")
    ax4.set_ylabel("Attitude (deg)")
    ax4.set_xlabel("Time (s)")
    ax4.set_title("Attitude Dynamics & Control Commands")
    ax4.legend(loc="upper right")
    ax4.grid(True, alpha=0.3)

    plt.tight_layout()
    out_png = os.path.join(GCS_LOG_DIR, "step1_simulated_telemetry_analysis.png")
    plt.savefig(out_png, dpi=150)
    plt.close()
    print(f"\n[GRAPH] Generated evaluation plot:\n  -> {out_png}")
    return out_png


if __name__ == "__main__":
    # Find latest sim file
    sim_files = sorted([
        os.path.join(GCS_LOG_DIR, f)
        for f in os.listdir(GCS_LOG_DIR)
        if f.startswith("droneshow_sim_step1_") and f.endswith(".csv")
    ])
    if sim_files:
        evaluate_sim_file(sim_files[-1])
    else:
        print("[ERROR] No simulated Step 1 telemetry file found.")
