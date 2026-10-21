#!/usr/bin/env python3
"""
plot_drone_show.py — Visualizes 3D Trajectory, 2D Horizontal Tracking & Musical Timeline for NTM Drone Show
"""

import os
import sys
import csv
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

def plot_show_trajectory(csv_path, output_png):
    if not os.path.exists(csv_path):
        print(f"[PLOT] Error: CSV not found at {csv_path}")
        return

    with open(csv_path, "r", encoding="utf-8") as f:
        reader = list(csv.DictReader(f))

    if not reader:
        print("[PLOT] Error: CSV is empty")
        return

    ts = [float(r["t_show_s"]) for r in reader]
    xs = [float(r["x"]) for r in reader]
    ys = [float(r["y"]) for r in reader]
    zs = [-float(r["z"]) for r in reader] # Convert to positive altitude
    xs_sp = [float(r["x_sp"]) for r in reader]
    ys_sp = [float(r["y_sp"]) for r in reader]
    zs_sp = [-float(r["z_sp"]) for r in reader]

    rgbs = [(float(r["led_r"])/255.0, float(r["led_g"])/255.0, float(r["led_b"])/255.0) for r in reader]

    # Calculate Tracking Metrics
    n = len(xs)
    err_x = [xs[i] - xs_sp[i] for i in range(n)]
    err_y = [ys[i] - ys_sp[i] for i in range(n)]
    err_z = [zs[i] - zs_sp[i] for i in range(n)]
    err_xy = [math.sqrt(err_x[i]**2 + err_y[i]**2) for i in range(n)]

    rmse_x = math.sqrt(sum(e**2 for e in err_x) / n)
    rmse_y = math.sqrt(sum(e**2 for e in err_y) / n)
    rmse_z = math.sqrt(sum(e**2 for e in err_z) / n)
    rmse_xy = math.sqrt(sum(e**2 for e in err_xy) / n)
    max_err_xy = max(err_xy)

    print(f"[METRICS] Tracking Evaluation:")
    print(f"  - X RMSE: {rmse_x:.3f} m")
    print(f"  - Y RMSE: {rmse_y:.3f} m")
    print(f"  - Horizontal (XY) RMSE: {rmse_xy:.3f} m (Max: {max_err_xy:.3f} m)")
    print(f"  - Altitude (Z) RMSE:    {rmse_z:.3f} m (Max: {max(abs(e) for e in err_z):.3f} m)")

    fig = plt.figure(figsize=(18, 10), facecolor="#0e1117")
    title_str = (
        "NTM Drone Show: 'Birth of a Star: Cosmic Ascent'\n"
        f"Autonomous 3D Trajectory & Tracking (Horiz RMSE: {rmse_xy:.2f}m | Alt RMSE: {rmse_z:.2f}m)"
    )
    fig.suptitle(title_str, fontsize=15, color="white", fontweight="bold", y=0.97)

    # 1. 3D Trajectory Subplot (Left Column)
    ax3d = fig.add_subplot(1, 2, 1, projection='3d', facecolor="#0e1117")
    ax3d.plot(xs_sp, ys_sp, zs_sp, label="Setpoint Path", color="#6b7c96", linestyle="--", linewidth=1.5, alpha=0.8)

    # Multi-color flight line based on LED
    step_plot = max(1, len(xs) // 350)
    for i in range(0, len(xs)-1, step_plot):
        ax3d.plot(xs[i:i+step_plot+1], ys[i:i+step_plot+1], zs[i:i+step_plot+1], color=rgbs[i], linewidth=2.5)

    ax3d.scatter([xs[0]], [ys[0]], [zs[0]], color="#00ff88", s=90, marker="o", label="Liftoff")
    ax3d.scatter([xs[-1]], [ys[-1]], [zs[-1]], color="#ff4444", s=90, marker="x", label="Touchdown")

    ax3d.set_xlabel("X (North) [m]", color="#cccccc", labelpad=8)
    ax3d.set_ylabel("Y (East) [m]", color="#cccccc", labelpad=8)
    ax3d.set_zlabel("Altitude (Up) [m]", color="#cccccc", labelpad=8)
    ax3d.tick_params(colors="#aaaaaa")
    ax3d.grid(True, color="#333333", linestyle=":")
    ax3d.legend(loc="upper right", facecolor="#1e222b", edgecolor="#444444", labelcolor="white")
    ax3d.set_title("3D Spatial Flight Trajectory (LED Color Coded)", color="white", fontsize=12, pad=10)

    # 2. 2D Top-Down View (Top Right)
    ax2d = fig.add_subplot(3, 2, 2, facecolor="#161b22")
    ax2d.plot(xs_sp, ys_sp, label="Target XY Path", color="#6b7c96", linestyle="--", linewidth=1.5)
    for i in range(0, len(xs)-1, step_plot):
        ax2d.plot(xs[i:i+step_plot+1], ys[i:i+step_plot+1], color=rgbs[i], linewidth=2.0)
    ax2d.scatter([xs[0]], [ys[0]], color="#00ff88", s=60, marker="o", label="Start")
    ax2d.scatter([xs[-1]], [ys[-1]], color="#ff4444", s=60, marker="x", label="End")

    # Safety boundary circle (r=1.5m)
    boundary = plt.Circle((0, 0), 1.5, color="#ff4444", fill=False, linestyle=":", alpha=0.5, label="Boundary (r=1.5m)")
    ax2d.add_patch(boundary)

    ax2d.set_xlabel("X (North) [m]", color="white")
    ax2d.set_ylabel("Y (East) [m]", color="white")
    ax2d.set_title(f"2D Top-Down Horizontal Tracking (XY RMSE = {rmse_xy:.2f}m)", color="white", fontsize=11)
    ax2d.tick_params(colors="#aaaaaa")
    ax2d.grid(True, color="#2d333b")
    ax2d.axis("equal")
    ax2d.legend(loc="upper right", facecolor="#1e222b", edgecolor="#444444", labelcolor="white", fontsize=8)

    # 3. Altitude Tracking Timeline (Middle Right)
    ax_alt = fig.add_subplot(3, 2, 4, facecolor="#161b22")
    ax_alt.plot(ts, zs_sp, label="Target Alt [m]", color="#8899aa", linestyle="--", linewidth=1.2)
    ax_alt.plot(ts, zs, label="Actual Alt [m]", color="#00d2ff", linewidth=2.0)
    ax_alt.set_ylabel("Altitude [m]", color="white")
    ax_alt.tick_params(colors="#aaaaaa")
    ax_alt.grid(True, color="#2d333b")
    ax_alt.legend(loc="upper right", facecolor="#1e222b", edgecolor="#444444", labelcolor="white", fontsize=8)
    ax_alt.set_title(f"Altitude Tracking Timeline (Z RMSE = {rmse_z:.2f}m)", color="white", fontsize=11)

    # Add section milestone lines
    for t_end, name in [(12.0, "Act 1"), (28.0, "Act 2"), (48.0, "Act 3"), (62.0, "Act 4"), (75.0, "Act 5")]:
        if t_end <= max(ts):
            ax_alt.axvline(x=t_end, color="#ffaa00", linestyle=":", alpha=0.6)
            ax_alt.text(t_end-2.0, max(zs)*0.9, name, color="#ffaa00", fontsize=8, alpha=0.8)

    # 4. Synchronized RGB LED Timeline (Bottom Right)
    ax_led = fig.add_subplot(3, 2, 6, facecolor="#161b22")
    bar_width = ts[1] - ts[0] if len(ts) > 1 else 0.1
    for i in range(len(ts)):
        ax_led.bar(ts[i], 1.0, width=bar_width*1.1, color=rgbs[i], edgecolor=rgbs[i])

    ax_led.set_xlabel("Show Timeline [s]", color="white")
    ax_led.set_yticks([])
    ax_led.tick_params(colors="#aaaaaa")
    ax_led.set_title("Synchronized RGB LED Lighting Spectrum", color="white", fontsize=11)
    ax_led.grid(False)

    plt.tight_layout()
    plt.savefig(output_png, dpi=160, facecolor=fig.get_facecolor())
    plt.close()
    print(f"[PLOT] Generated 3D & 2D show visualization at: {output_png}")


if __name__ == "__main__":
    csv_file = sys.argv[1] if len(sys.argv) > 1 else "Spaceclub_drone_show/DroneShow_2026/simulation/logs/drone_show_telemetry.csv"
    out_png = sys.argv[2] if len(sys.argv) > 2 else "Spaceclub_drone_show/DroneShow_2026/simulation/logs/drone_show_trajectory.png"
    plot_show_trajectory(csv_file, out_png)
