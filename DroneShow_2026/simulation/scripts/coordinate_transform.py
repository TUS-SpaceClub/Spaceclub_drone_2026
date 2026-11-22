#!/usr/bin/env python3
"""
coordinate_transform.py — Coordinate and Attitude Transformations for Gazebo Harmonic & ArduPilot SITL
Tokyo University of Science Space Club Drone Team

Directly implements and tests the mathematical transformation specified in
model.sdf and ArduPilotPlugin.cc:
  Aligned configuration (Active):
    <gazeboXYZToNED degrees="true">0 0 0 180 0 0</gazeboXYZToNED>
    <modelXYZToAirplaneXForwardZDown degrees="true">0 0 0 180 0 0</modelXYZToAirplaneXForwardZDown>
  Legacy configuration (Preserved for backwards comparison):
    <gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>

Pure NumPy implementation: No dependency on scipy (avoids binary incompatibilities).
"""

import math
import numpy as np

# ---------------------------------------------------------------------------
# 1. World Frame Transformation: Gazebo ENU -> ArduPilot NED
# ---------------------------------------------------------------------------
# When gazeboXYZToNED is (180, 0, 0) [ALIGNED 0-DEG YAW]:
#   R_world = R_x(180deg)
#   [ 1  0  0]
#   [ 0 -1  0]
#   [ 0  0 -1]
#   Maps: X_ned = X_gz (North = Forward)
#         Y_ned = -Y_gz (East = Right)
#         Z_ned = -Z_gz (Down = -Up)
# Note: R_WLD_G_TO_A is symmetric and orthogonal (R = R^T = R^-1)
R_WLD_G_TO_A = np.array([
    [1.0,  0.0,  0.0],
    [0.0, -1.0,  0.0],
    [0.0,  0.0, -1.0]
], dtype=np.float64)

# Legacy 90-deg yaw matrix (used when gazeboXYZToNED is 180 0 90)
R_WLD_G_TO_A_LEGACY_90 = np.array([
    [0.0,  1.0,  0.0],
    [1.0,  0.0,  0.0],
    [0.0,  0.0, -1.0]
], dtype=np.float64)

# ---------------------------------------------------------------------------
# 2. Body Frame Transformation: Gazebo FLU -> ArduPilot FRD
# ---------------------------------------------------------------------------
# Rotation matrix for modelXYZToAirplaneXForwardZDown: roll=180 deg
# R_body = R_x(180deg)
# [1  0  0]
# [0 -1  0]
# [0  0 -1]
# Note: R_BDY_G_TO_A is symmetric and orthogonal (R = R^T = R^-1)
R_BDY_G_TO_A = np.array([
    [1.0,  0.0,  0.0],
    [0.0, -1.0,  0.0],
    [0.0,  0.0, -1.0]
], dtype=np.float64)


def gz_pos_to_ned(pos_gz, legacy_90=False):
    """
    Transforms position vector from Gazebo ENU to ArduPilot NED.
    pos_gz: [x_gz, y_gz, z_gz]
    Returns: numpy array [x_ned, y_ned, z_ned]
    """
    p = np.asarray(pos_gz, dtype=np.float64)
    R = R_WLD_G_TO_A_LEGACY_90 if legacy_90 else R_WLD_G_TO_A
    return R @ p


def gz_vel_to_ned(vel_gz, legacy_90=False):
    """
    Transforms velocity vector from Gazebo ENU to ArduPilot NED.
    vel_gz: [vx_gz, vy_gz, vz_gz]
    Returns: numpy array [vx_ned, vy_ned, vz_ned]
    """
    v = np.asarray(vel_gz, dtype=np.float64)
    R = R_WLD_G_TO_A_LEGACY_90 if legacy_90 else R_WLD_G_TO_A
    return R @ v


def quat_to_matrix(q):
    """
    Converts quaternion [x, y, z, w] to 3x3 rotation matrix.
    """
    x, y, z, w = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm > 1e-12:
        x /= norm
        y /= norm
        z /= norm
        w /= norm
    else:
        return np.eye(3, dtype=np.float64)

    return np.array([
        [1.0 - 2.0*(y*y + z*z), 2.0*(x*y - w*z),       2.0*(x*z + w*y)],
        [2.0*(x*y + w*z),       1.0 - 2.0*(x*x + z*z), 2.0*(y*z - w*x)],
        [2.0*(x*z - w*y),       2.0*(y*z + w*x),       1.0 - 2.0*(x*x + y*y)]
    ], dtype=np.float64)


def matrix_to_euler_zyx(R_mat):
    """
    Extracts intrinsic ZYX Euler angles [yaw, pitch, roll] from rotation matrix.
    Convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)
    Returns: (roll_deg, pitch_deg, yaw_deg)
    """
    sin_p = -R_mat[2, 0]
    sin_p = max(-1.0, min(1.0, sin_p))
    pitch = math.asin(sin_p)

    cos_p = math.cos(pitch)
    if abs(cos_p) > 1e-6:
        roll = math.atan2(R_mat[2, 1], R_mat[2, 2])
        yaw = math.atan2(R_mat[1, 0], R_mat[0, 0])
    else:
        # Gimbal lock at pitch = +-90 deg
        roll = 0.0
        yaw = math.atan2(-R_mat[0, 1], R_mat[1, 1])

    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def gz_quat_to_ned_matrix(q_gz, legacy_90=False):
    """
    Transforms vehicle attitude quaternion from Gazebo (wldG -> bdyG)
    to ArduPilot NED rotation matrix (wldA -> bdyA).
    q_gz: [x, y, z, w]
    """
    R_gz = quat_to_matrix(q_gz)
    R_wld = R_WLD_G_TO_A_LEGACY_90 if legacy_90 else R_WLD_G_TO_A
    return R_wld @ R_gz @ R_BDY_G_TO_A


def gz_quat_to_ned_euler_deg(q_gz, legacy_90=False):
    """
    Returns attitude in ArduPilot NED frame as (roll_deg, pitch_deg, yaw_deg).
    Euler convention: intrinsic ZYX (yaw, pitch, roll) in NED aerospace convention.
    """
    R_ned = gz_quat_to_ned_matrix(q_gz, legacy_90=legacy_90)
    return matrix_to_euler_zyx(R_ned)


def run_unit_tests():
    print("=" * 70)
    print("  RUNNING COORDINATE & ATTITUDE TRANSFORMATION UNIT TESTS (NUMPY)")
    print("=" * 70)

    tests_passed = 0
    total_tests = 7

    # Test 1: Aligned Position Vector Transformation (ENU -> NED, 0 deg yaw)
    p_gz = [1.0, 2.0, 3.0]
    p_ned = gz_pos_to_ned(p_gz, legacy_90=False)
    expected_p = np.array([1.0, -2.0, -3.0])
    np.testing.assert_allclose(p_ned, expected_p, atol=1e-7)
    print("  [PASS] Test 1: Aligned Position ENU -> NED correctly maps [X_fwd, Y_left, Z_up] to [X_north, -Y_east, -Z_down].")
    tests_passed += 1

    # Test 2: Aligned Velocity Vector Transformation (ENU -> NED, 0 deg yaw)
    v_gz = [0.5, -0.2, 0.8]
    v_ned = gz_vel_to_ned(v_gz, legacy_90=False)
    expected_v = np.array([0.5, 0.2, -0.8])
    np.testing.assert_allclose(v_ned, expected_v, atol=1e-7)
    print("  [PASS] Test 2: Aligned Velocity ENU -> NED correctly maps vector.")
    tests_passed += 1

    # Test 3: Aligned Zero Attitude in Gazebo (drone facing forward, level)
    # q = [0, 0, 0, 1]
    roll, pitch, yaw = gz_quat_to_ned_euler_deg([0, 0, 0, 1], legacy_90=False)
    assert abs(roll) < 1e-5, f"Expected roll=0, got {roll}"
    assert abs(pitch) < 1e-5, f"Expected pitch=0, got {pitch}"
    assert abs(yaw) < 1e-5, f"Expected yaw=0, got {yaw}"
    print(f"  [PASS] Test 3: Aligned Zero Gazebo attitude correctly maps to NED (Roll=0°, Pitch=0°, Yaw=0°).")
    tests_passed += 1

    # Test 4: Aligned Nose-down pitch by 5° in Gazebo FLU (+Y is left, right-hand thumb on +Y rotates +Z toward +X, which is nose-down)
    # q = [0, +sin(2.5deg), 0, cos(2.5deg)]
    half_ang = math.radians(2.5)
    q_pitch_down = [0, math.sin(half_ang), 0, math.cos(half_ang)]
    roll, pitch, yaw = gz_quat_to_ned_euler_deg(q_pitch_down, legacy_90=False)
    assert abs(roll) < 1e-5, f"Expected roll=0, got {roll}"
    assert abs(pitch - (-5.0)) < 1e-5, f"Expected pitch=-5.0, got {pitch}"
    assert abs(yaw) < 1e-5, f"Expected yaw=0, got {yaw}"
    print(f"  [PASS] Test 4: Aligned Nose-down pitch correctly maps to NED Pitch=-5.0°, Roll=0°, Yaw=0°.")
    tests_passed += 1

    # Test 5: Aligned Right-wing roll by 5° in Gazebo FLU (+X is fwd, roll right is around +X)
    q_roll_right = [math.sin(half_ang), 0, 0, math.cos(half_ang)]
    roll, pitch, yaw = gz_quat_to_ned_euler_deg(q_roll_right, legacy_90=False)
    assert abs(roll - 5.0) < 1e-5, f"Expected roll=+5.0, got {roll}"
    assert abs(pitch) < 1e-5, f"Expected pitch=0, got {pitch}"
    assert abs(yaw) < 1e-5, f"Expected yaw=0, got {yaw}"
    print(f"  [PASS] Test 5: Aligned Right-wing roll correctly maps to NED Roll=+5.0°, Pitch=0°, Yaw=0°.")
    tests_passed += 1

    # Test 6: Legacy 90-deg configuration Position test
    p_ned_90 = gz_pos_to_ned(p_gz, legacy_90=True)
    expected_p_90 = np.array([2.0, 1.0, -3.0])
    np.testing.assert_allclose(p_ned_90, expected_p_90, atol=1e-7)
    print("  [PASS] Test 6: Legacy 90-deg configuration Position test matches expected [2.0, 1.0, -3.0].")
    tests_passed += 1

    # Test 7: Legacy 90-deg configuration Zero attitude maps to Yaw=90°
    roll90, pitch90, yaw90 = gz_quat_to_ned_euler_deg([0, 0, 0, 1], legacy_90=True)
    assert abs(yaw90 - 90.0) < 1e-5, f"Expected yaw=90, got {yaw90}"
    print(f"  [PASS] Test 7: Legacy 90-deg configuration Zero attitude correctly maps to Yaw=+90°.")
    tests_passed += 1

    print("-" * 70)
    print(f"  SUMMARY: {tests_passed}/{total_tests} TRANSFORMATION TESTS PASSED (100%)")
    print("=" * 70)
    return True


if __name__ == "__main__":
    run_unit_tests()
