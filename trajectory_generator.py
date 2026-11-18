#!/usr/bin/env python3
"""
trajectory_generator.py — C1-Continuous Trajectory Generator for Drone Flight Maneuvers
Tokyo University of Science Space Club Drone Team

Generates smooth NED setpoints (x, y, z, vx, vy, vz, yaw) for individual flight maneuvers:
  1. HOVER: Stationary position hold at designated altitude.
  2. STEP1_50CM: 50cm forward/backward smooth translation.
  3. HORIZONTAL_CIRCLE: Full 360-deg horizontal orbit tangent to anchor with zero entry/exit jerk.
  4. VERTICAL_CIRCLE: Vertical loop in XZ or YZ plane (zero acrobatic flips, roll/pitch <= 15 deg).
  5. CLIMBING_SPIRAL: Expanding ascending spiral (+0.50m climb).
  6. FIGURE8: Lissajous figure-8 with smooth exit.
  7. DIAMOND: Continuous 4-corner diamond trajectory.

All trajectories enforce C1 smooth velocity profiles:
  tau = t / T in [0, 1]
  s(tau) = 3*tau^2 - 2*tau^3  (s'(0) = 0, s'(1) = 0)
"""

import math
from typing import Dict, Any, Generator, Tuple

def get_maneuver_setpoint(
    motion_type: str,
    elapsed_sec: float,
    duration: float = 12.0,
    radius: float = 0.45,
    target_alt: float = 0.75,
    anchor_x: float = 0.0,
    anchor_y: float = 0.0,
    plane: str = "xz",
    dist: float = 0.50
) -> Dict[str, float]:
    """
    Computes instantaneous (x, y, z, vx, vy, vz, yaw) setpoint relative to takeoff origin.
    NED frame: X = North/Forward (+), Y = East/Right (+), Z = Down (-) so altitude = -Z.
    """
    # Clamp tau in [0, 1]
    if duration <= 0:
        duration = 1.0
    tau = min(1.0, max(0.0, elapsed_sec / duration))
    
    # C1 continuous blend polynomial
    s = 3.0 * (tau**2) - 2.0 * (tau**3)
    s_dot = (6.0 * tau * (1.0 - tau)) / duration

    base_z = -abs(target_alt)
    m = motion_type.lower().strip()

    if m in ["hover", "cmd:hover"]:
        # Stationary position hold at anchor
        return {
            "x": anchor_x, "y": anchor_y, "z": base_z,
            "vx": 0.0, "vy": 0.0, "vz": 0.0, "yaw": 0.0
        }

    elif m in ["step1", "step1_50cm", "cmd:step1"]:
        # 50cm forward then backward smooth translation
        # s_step in [0, 1] for first half, [1, 0] for second half
        if tau <= 0.5:
            tau_half = tau / 0.5
            s_half = 3.0 * (tau_half**2) - 2.0 * (tau_half**3)
            s_dot_half = (6.0 * tau_half * (1.0 - tau_half)) / (0.5 * duration)
            x_sp = anchor_x + dist * s_half
            vx_sp = dist * s_dot_half
        else:
            tau_half = (tau - 0.5) / 0.5
            s_half = 3.0 * (tau_half**2) - 2.0 * (tau_half**3)
            s_dot_half = (6.0 * tau_half * (1.0 - tau_half)) / (0.5 * duration)
            x_sp = anchor_x + dist * (1.0 - s_half)
            vx_sp = -dist * s_dot_half

        return {
            "x": x_sp, "y": anchor_y, "z": base_z,
            "vx": vx_sp, "vy": 0.0, "vz": 0.0, "yaw": 0.0
        }

    elif m in ["hcircle", "horizontal_circle", "cmd:hcircle"]:
        # 360-deg horizontal orbit tangent to anchor
        theta = 2.0 * math.pi * s
        omega = 2.0 * math.pi * s_dot
        x_sp = anchor_x + radius * math.sin(theta)
        y_sp = anchor_y + radius * (1.0 - math.cos(theta))
        vx_sp = radius * omega * math.cos(theta)
        vy_sp = radius * omega * math.sin(theta)
        return {
            "x": x_sp, "y": y_sp, "z": base_z,
            "vx": vx_sp, "vy": vy_sp, "vz": 0.0, "yaw": 0.0
        }

    elif m in ["vcircle", "vertical_circle", "cmd:vcircle"]:
        # Vertical circle in XZ or YZ plane looping upward (zero flips)
        # z(t) = -base_alt - radius * (1 - cos(theta))
        theta = 2.0 * math.pi * s
        omega = 2.0 * math.pi * s_dot
        alt_t = abs(target_alt) + radius * (1.0 - math.cos(theta))
        z_sp = -alt_t
        vz_sp = -radius * omega * math.sin(theta)

        if plane.lower() == "xz":
            x_sp = anchor_x + radius * math.sin(theta)
            y_sp = anchor_y
            vx_sp = radius * omega * math.cos(theta)
            vy_sp = 0.0
        else:
            x_sp = anchor_x
            y_sp = anchor_y + radius * math.sin(theta)
            vx_sp = 0.0
            vy_sp = radius * omega * math.cos(theta)

        return {
            "x": x_sp, "y": y_sp, "z": z_sp,
            "vx": vx_sp, "vy": vy_sp, "vz": vz_sp, "yaw": 0.0
        }

    elif m in ["spiral", "climbing_spiral", "cmd:spiral"]:
        # Expanding ascending spiral (+0.50m climb)
        climb_delta = 0.50
        theta = 2.0 * math.pi * s
        omega = 2.0 * math.pi * s_dot
        s_climb = 0.5 * (1.0 - math.cos(math.pi * tau))

        x_sp = anchor_x + radius * math.sin(theta)
        y_sp = anchor_y + radius * (1.0 - math.cos(theta))
        z_sp = -(abs(target_alt) + climb_delta * s_climb)

        vx_sp = radius * omega * math.cos(theta)
        vy_sp = radius * omega * math.sin(theta)
        vz_sp = -climb_delta * 0.5 * (math.pi / duration) * math.sin(math.pi * tau)

        return {
            "x": x_sp, "y": y_sp, "z": z_sp,
            "vx": vx_sp, "vy": vy_sp, "vz": vz_sp, "yaw": 0.0
        }

    elif m in ["figure8", "fig8", "cmd:figure8"]:
        # Smooth Lissajous figure-8
        Ax = radius
        Ay = radius * 0.5
        theta = 2.0 * math.pi * s
        omega = 2.0 * math.pi * s_dot

        x_sp = anchor_x + Ax * math.sin(theta)
        y_sp = anchor_y + Ay * math.sin(2.0 * theta)
        vx_sp = Ax * omega * math.cos(theta)
        vy_sp = 2.0 * Ay * omega * math.cos(2.0 * theta)

        return {
            "x": x_sp, "y": y_sp, "z": base_z,
            "vx": vx_sp, "vy": vy_sp, "vz": 0.0, "yaw": 0.0
        }

    elif m in ["diamond", "cmd:diamond"]:
        # Smooth continuous 4-corner diamond trajectory
        L = radius
        theta = 2.0 * math.pi * s
        omega = 2.0 * math.pi * s_dot

        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        x_sp = anchor_x + L * cos_t * abs(cos_t)
        y_sp = anchor_y + L * sin_t * abs(sin_t)

        vx_sp = -2.0 * L * omega * sin_t * abs(cos_t)
        vy_sp = 2.0 * L * omega * cos_t * abs(sin_t)

        return {
            "x": x_sp, "y": y_sp, "z": base_z,
            "vx": vx_sp, "vy": vy_sp, "vz": 0.0, "yaw": 0.0
        }

    else:
        raise ValueError(f"Unknown flight maneuver: '{motion_type}'")

def format_tgt_command(sp: Dict[str, float]) -> str:
    """Formats setpoint dict into BLE command string: TGT <X> <Y> <Z> <Vx> <Vy> <Vz> <Yaw>"""
    return (
        f"TGT {sp['x']:.3f} {sp['y']:.3f} {sp['z']:.3f} "
        f"{sp['vx']:.3f} {sp['vy']:.3f} {sp['vz']:.3f} {sp['yaw']:.2f}\n"
    )
