#!/usr/bin/env python3
"""
diagnose_multi_axis_rc_response.py — Controlled Diagnostic Multi-Axis Comparison Test
Tokyo University of Science Space Club Drone Team

Tests Neutral Hover -> Short Positive/Negative Pitch -> Short Positive/Negative Roll in SITL Loiter mode.
Simultaneously records:
1. Commanded RC Overrides (Roll, Pitch, Thr, Yaw)
2. ArduPilot RC_CHANNELS received values
3. EKF Estimated State: Position (NED), Velocity (NED), Attitude (Roll, Pitch, Yaw)
4. Gazebo Ground Truth (via gz.transport13):
   - Position transformed from ENU to NED (X_NED = Y_GZ, Y_NED = X_GZ, Z_NED = -Z_GZ)
   - Attitude transformed via R_NED = R_WLD_G_TO_A * R_GZ * R_BDY_G_TO_A (never raw Euler subtraction!)
   - Velocity transformed to NED
   - Host reception age (True_Host_Age_s) and validity flag (True_Valid)
5. Sensor Telemetry: Optical Flow (quality, comp_m_x, comp_m_y), LiDAR rangefinder distance
6. Residuals: Position residual, Velocity residual, Attitude residual

Quantifies:
- Sign agreement (Pitch vs Vx, Roll vs Vy)
- Scale discrepancies (EKF vs True ratios)
- Time lag / latency (onset to peak response)
Isolates discrepancies without jumping to conclusions.
Ground truth is strictly isolated for evaluation and never fed into flight control.
"""

import argparse
import math
import os
import sys
import time
import csv
import threading
import numpy as np
from pymavlink import mavutil

# Import coordinate transform library
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from coordinate_transform import (
    gz_pos_to_ned,
    gz_vel_to_ned,
    gz_quat_to_ned_euler_deg
)

# Gazebo Transport
GZ_AVAILABLE = False
try:
    import gz.transport13 as gz_transport
    from gz.msgs10 import pose_v_pb2
    GZ_AVAILABLE = True
except ImportError:
    pass

SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
LOG_DIR = os.path.join(SIM_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)


class DiagnosticMultiAxisExperiment:
    def __init__(self, endpoint="tcp:127.0.0.1:5762",
                 pulse_delta_pwm=100, pulse_duration=2.0,
                 brake_duration=2.5,
                 output_csv="diagnostics_multi_axis_rc_response.csv"):
        self.endpoint = endpoint
        self.pulse_delta_pwm = pulse_delta_pwm
        self.pulse_duration = pulse_duration
        self.brake_duration = brake_duration

        self.master = None
        self.target_system = 1
        self.target_component = 1

        # Commanded RC overrides
        self.cmd_roll = 1500
        self.cmd_pitch = 1500
        self.cmd_thr = 1500
        self.cmd_yaw = 1500
        self.rc_override_active = 0

        # Received RC channels
        self.rc_chan1 = 1500
        self.rc_chan2 = 1500
        self.rc_chan3 = 1000
        self.rc_chan4 = 1500
        self.rc_chan6 = 1000

        # EKF Estimated State
        self.est_x = 0.0
        self.est_y = 0.0
        self.est_z = 0.0
        self.est_vx = 0.0
        self.est_vy = 0.0
        self.est_vz = 0.0
        self.est_roll_deg = 0.0
        self.est_pitch_deg = 0.0
        self.est_yaw_deg = 0.0
        self.last_position_time = 0.0

        # Ground Truth State (Gazebo dynamic_pose)
        self.gz_pose_count = 0
        self.last_true_time = 0.0
        self.true_gz_x = 0.0
        self.true_gz_y = 0.0
        self.true_gz_z = 0.0
        self.true_ned_x = 0.0
        self.true_ned_y = 0.0
        self.true_ned_z = 0.0
        self.true_origin_ned_x = None
        self.true_origin_ned_y = None
        self.true_origin_ned_z = None
        self.true_roll_deg = 0.0
        self.true_pitch_deg = 0.0
        self.true_yaw_deg = 0.0
        self.true_vx = 0.0
        self.true_vy = 0.0
        self.true_vz = 0.0
        self.prev_true_ned = None
        self.prev_true_time = None

        # Sensors & Status
        self.is_armed = False
        self.custom_mode = 0
        self.current_mode_str = "STB"
        self.flow_quality = 0
        self.flow_comp_x = 0.0
        self.flow_comp_y = 0.0
        self.distance_cm = 4.0
        self.ekf_flags = 0
        self.last_lidar_time = 0.0

        # Origin reference for EKF
        self.origin_est_x = None
        self.origin_est_y = None
        self.origin_est_z = None

        # Touchdown detection
        self.consecutive_touchdown_samples = 0
        self.last_evaluated_lidar_time = 0.0

        # Experiment Phase
        self.phase_name = "STANDBY"
        self.phase_start_time = time.time()
        self.exp_start_time = None

        # Logging CSV
        self.csv_path = os.path.join(LOG_DIR, output_csv)
        self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time_s", "Phase", "Armed", "Mode",
            "Cmd_Roll_PWM", "Cmd_Pitch_PWM", "Cmd_Thr_PWM", "Cmd_Yaw_PWM", "Override_Active",
            "RC_Chan1_In", "RC_Chan2_In", "RC_Chan3_In", "RC_Chan4_In", "RC_Chan6_In",
            "Est_Roll_deg", "Est_Pitch_deg", "Est_Yaw_deg",
            "Est_RelX_m", "Est_RelY_m", "Est_RelZ_m",
            "Est_Vx_mps", "Est_Vy_mps", "Est_Vz_mps",
            "True_Time", "True_Host_Age_s", "True_Valid",
            "True_RelX_m", "True_RelY_m", "True_RelZ_m",
            "True_Roll_deg", "True_Pitch_deg", "True_Yaw_deg",
            "True_Vx_mps", "True_Vy_mps", "True_Vz_mps",
            "Resid_X_m", "Resid_Y_m", "Resid_Z_m",
            "Resid_Vx_mps", "Resid_Vy_mps", "Resid_Vz_mps",
            "Resid_Roll_deg", "Resid_Pitch_deg", "Resid_Yaw_deg",
            "FlowQual", "Flow_Comp_X", "Flow_Comp_Y",
            "Lidar_Dist_cm", "Config_Version"
        ])

        # Gazebo subscriber node
        self.gz_node = None
        if GZ_AVAILABLE:
            try:
                self.gz_node = gz_transport.Node()
                topic_pose = "/world/ntm_indoor_world/dynamic_pose/info"
                self.gz_node.subscribe(pose_v_pb2.Pose_V, topic_pose, self._on_gz_pose)
                print("[GZ TRANSPORT] Successfully subscribed to Gazebo ground truth dynamic_pose!")
            except Exception as e:
                print(f"[GZ TRANSPORT WARNING] Could not subscribe to Gazebo transport: {e}")

    def _on_gz_pose(self, msg: pose_v_pb2.Pose_V):
        for pose in msg.pose:
            if pose.name == "ntm_drone":
                now = time.time()
                px = pose.position.x  # Gazebo East (m)
                py = pose.position.y  # Gazebo North (m)
                pz = pose.position.z  # Gazebo Up (m)

                # Transform position from Gazebo ENU to ArduPilot World NED:
                p_ned = gz_pos_to_ned([px, py, pz])
                ned_x, ned_y, ned_z = p_ned[0], p_ned[1], p_ned[2]

                # Transform attitude quaternion to NED Euler angles
                qx = pose.orientation.x
                qy = pose.orientation.y
                qz = pose.orientation.z
                qw = pose.orientation.w
                roll_deg, pitch_deg, yaw_deg = gz_quat_to_ned_euler_deg([qx, qy, qz, qw])

                # Velocity via filtered differentiation
                if self.prev_true_ned is not None and self.prev_true_time is not None:
                    dt = now - self.prev_true_time
                    if 0.001 < dt < 0.2:
                        vx = (ned_x - self.prev_true_ned[0]) / dt
                        vy = (ned_y - self.prev_true_ned[1]) / dt
                        vz = (ned_z - self.prev_true_ned[2]) / dt
                        alpha = 0.35
                        self.true_vx = (1.0 - alpha) * self.true_vx + alpha * vx
                        self.true_vy = (1.0 - alpha) * self.true_vy + alpha * vy
                        self.true_vz = (1.0 - alpha) * self.true_vz + alpha * vz

                self.prev_true_ned = (ned_x, ned_y, ned_z)
                self.prev_true_time = now
                self.last_true_time = now
                self.gz_pose_count += 1
                self.true_gz_x = px
                self.true_gz_y = py
                self.true_gz_z = pz
                self.true_ned_x = ned_x
                self.true_ned_y = ned_y
                self.true_ned_z = ned_z
                self.true_roll_deg = roll_deg
                self.true_pitch_deg = pitch_deg
                self.true_yaw_deg = yaw_deg
                break

    def connect(self):
        endpoints = [self.endpoint, "tcp:127.0.0.1:5762", "udpin:127.0.0.1:14550", "tcp:127.0.0.1:5760"]
        endpoints = list(dict.fromkeys(endpoints))

        for ep in endpoints:
            print(f"[CONNECT] Trying MAVLink endpoint: {ep}...")
            try:
                conn = mavutil.mavlink_connection(ep, source_system=255, source_component=196)
                hb = conn.wait_heartbeat(timeout=3.0)
                if hb and hb.get_srcSystem() == 1:
                    self.master = conn
                    self.target_system = hb.get_srcSystem()
                    self.target_component = hb.get_srcComponent()
                    print(f"[CONNECT] Connected to System {self.target_system}, Component {self.target_component} on {ep}")
                    break
            except Exception as e:
                print(f"[CONNECT] Endpoint {ep} failed: {e}")

        if not self.master:
            raise ConnectionError("Could not connect to any MAVLink endpoint!")

        # Request high-frequency data streams
        self.master.mav.request_data_stream_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1
        )
        for msg_id in [30, 32, 65, 100, 108, 132]:
            self.master.mav.command_long_send(
                self.target_system, self.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, 50000, 0, 0, 0, 0, 0
            )

    def _pump(self):
        while True:
            msg = self.master.recv_match(blocking=False)
            if not msg:
                break
            if msg.get_srcSystem() != self.target_system:
                continue

            mtype = msg.get_type()
            now = time.time()

            if mtype == "HEARTBEAT":
                self.is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.custom_mode = msg.custom_mode
                mode_map = {0: "STB", 2: "ALT", 4: "GUD", 5: "LOIT", 9: "LAND"}
                self.current_mode_str = mode_map.get(self.custom_mode, f"M{self.custom_mode}")

            elif mtype == "LOCAL_POSITION_NED":
                self.est_x = msg.x
                self.est_y = msg.y
                self.est_z = msg.z
                self.est_vx = msg.vx
                self.est_vy = msg.vy
                self.est_vz = msg.vz
                self.last_position_time = now

            elif mtype == "ATTITUDE":
                self.est_roll_deg = math.degrees(msg.roll)
                self.est_pitch_deg = math.degrees(msg.pitch)
                self.est_yaw_deg = math.degrees(msg.yaw)

            elif mtype == "RC_CHANNELS":
                self.rc_chan1 = msg.chan1_raw
                self.rc_chan2 = msg.chan2_raw
                self.rc_chan3 = msg.chan3_raw
                self.rc_chan4 = msg.chan4_raw
                self.rc_chan6 = getattr(msg, "chan6_raw", 1000)

            elif mtype == "OPTICAL_FLOW":
                self.flow_quality = msg.quality
                self.flow_comp_x = msg.flow_comp_m_x
                self.flow_comp_y = msg.flow_comp_m_y

            elif mtype == "DISTANCE_SENSOR":
                dist = msg.current_distance
                if math.isfinite(dist) and 0 < dist < 4000:
                    self.distance_cm = dist
                    self.last_lidar_time = now

            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_flags = msg.flags

    def _send_rc(self, roll=1500, pitch=1500, thr=1500, yaw=1500, ch6=1800):
        self.cmd_roll = int(roll)
        self.cmd_pitch = int(pitch)
        self.cmd_thr = int(thr)
        self.cmd_yaw = int(yaw)
        self.rc_override_active = 1
        self.master.mav.rc_channels_override_send(
            self.target_system, self.target_component,
            self.cmd_roll, self.cmd_pitch, self.cmd_thr, self.cmd_yaw,
            0, int(ch6), 0, 0
        )

    def _release_rc(self):
        self.cmd_roll = 1500
        self.cmd_pitch = 1500
        self.cmd_thr = 1500
        self.cmd_yaw = 1500
        self.rc_override_active = 0
        self.master.mav.rc_channels_override_send(
            self.target_system, self.target_component,
            0, 0, 0, 0, 0, 1800, 0, 0
        )

    def _log_state(self):
        now = time.time()
        t_rel = (now - self.exp_start_time) if self.exp_start_time else 0.0

        # Relative EKF Position
        est_rel_x = (self.est_x - self.origin_est_x) if self.origin_est_x is not None else 0.0
        est_rel_y = (self.est_y - self.origin_est_y) if self.origin_est_y is not None else 0.0
        est_rel_z = (self.est_z - self.origin_est_z) if self.origin_est_z is not None else 0.0

        # Ground truth validity & host age
        true_age = now - self.last_true_time
        true_valid = 1 if (self.gz_pose_count > 0 and true_age <= 0.35) else 0

        # Relative True Position
        true_rel_x = (self.true_ned_x - self.true_origin_ned_x) if self.true_origin_ned_x is not None else 0.0
        true_rel_y = (self.true_ned_y - self.true_origin_ned_y) if self.true_origin_ned_y is not None else 0.0
        true_rel_z = (self.true_ned_z - self.true_origin_ned_z) if self.true_origin_ned_z is not None else 0.0

        # Residuals (Est - True)
        resid_x = est_rel_x - true_rel_x if true_valid else float('nan')
        resid_y = est_rel_y - true_rel_y if true_valid else float('nan')
        resid_z = est_rel_z - true_rel_z if true_valid else float('nan')
        resid_vx = self.est_vx - self.true_vx if true_valid else float('nan')
        resid_vy = self.est_vy - self.true_vy if true_valid else float('nan')
        resid_vz = self.est_vz - self.true_vz if true_valid else float('nan')
        resid_roll = self.est_roll_deg - self.true_roll_deg if true_valid else float('nan')
        resid_pitch = self.est_pitch_deg - self.true_pitch_deg if true_valid else float('nan')
        resid_yaw = self.est_yaw_deg - self.true_yaw_deg if true_valid else float('nan')

        self.csv_writer.writerow([
            f"{t_rel:.3f}", self.phase_name, 1 if self.is_armed else 0, self.current_mode_str,
            self.cmd_roll, self.cmd_pitch, self.cmd_thr, self.cmd_yaw, self.rc_override_active,
            self.rc_chan1, self.rc_chan2, self.rc_chan3, self.rc_chan4, self.rc_chan6,
            f"{self.est_roll_deg:.2f}", f"{self.est_pitch_deg:.2f}", f"{self.est_yaw_deg:.2f}",
            f"{est_rel_x:.4f}", f"{est_rel_y:.4f}", f"{est_rel_z:.4f}",
            f"{self.est_vx:.4f}", f"{self.est_vy:.4f}", f"{self.est_vz:.4f}",
            f"{self.last_true_time:.3f}", f"{true_age:.3f}", true_valid,
            f"{true_rel_x:.4f}", f"{true_rel_y:.4f}", f"{true_rel_z:.4f}",
            f"{self.true_roll_deg:.2f}", f"{self.true_pitch_deg:.2f}", f"{self.true_yaw_deg:.2f}",
            f"{self.true_vx:.4f}", f"{self.true_vy:.4f}", f"{self.true_vz:.4f}",
            f"{resid_x:.4f}", f"{resid_y:.4f}", f"{resid_z:.4f}",
            f"{resid_vx:.4f}", f"{resid_vy:.4f}", f"{resid_vz:.4f}",
            f"{resid_roll:.2f}", f"{resid_pitch:.2f}", f"{resid_yaw:.2f}",
            self.flow_quality, f"{self.flow_comp_x:.4f}", f"{self.flow_comp_y:.4f}",
            f"{self.distance_cm:.1f}", "v4_aligned_0deg"
        ])

    def set_mode(self, mode_name="ALT_HOLD", timeout=5.0):
        mode_map = {"STABILIZE": 0, "ALT_HOLD": 2, "GUIDED": 4, "LOITER": 5, "LAND": 9}
        mid = mode_map.get(mode_name, 2)
        print(f"[MODE] Switching to {mode_name}...")
        start = time.time()
        while time.time() - start < timeout:
            self._pump()
            if self.current_mode_str == mode_name[:4].upper():
                return True
            self.master.mav.command_long_send(
                self.target_system, self.target_component,
                mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mid,
                0, 0, 0, 0, 0
            )
            time.sleep(0.15)
        return False

    def arm(self):
        print("[ARM] Arming motors...")
        for _ in range(10):
            self._pump()
            if self.is_armed:
                print("[ARM] Armed successfully!")
                return True
            self.master.mav.command_long_send(
                self.target_system, self.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1.0, 21196.0, 0, 0, 0, 0, 0
            )
            time.sleep(0.2)
        return False

    def preflight_wait(self, timeout=30.0):
        print("\n[PREFLIGHT] Waiting for Optical Flow, LiDAR, and EKF3 convergence...")
        start = time.time()
        origin_set = False

        while time.time() - start < timeout:
            self._pump()
            flow_ok = self.flow_quality >= 30
            lidar_ok = 2.0 <= self.distance_cm <= 35.0
            ekf_ok = bool(self.ekf_flags & 2)

            if not origin_set and flow_ok and lidar_ok:
                lat, lon, alt = 35.6895, 139.6917, 50.0
                self.master.mav.set_gps_global_origin_send(
                    self.target_system, int(lat * 1e7), int(lon * 1e7), int(alt * 1000)
                )
                origin_set = True

            print(
                f"\r[PREFLIGHT] FlowQ: {self.flow_quality}/30 | Lidar: {self.distance_cm:.0f}cm | "
                f"EKF: {self.ekf_flags} (vel={ekf_ok}) | GZ Poses: {self.gz_pose_count}",
                end="", flush=True
            )

            if flow_ok and lidar_ok and ekf_ok and (self.gz_pose_count >= 5) and (time.time() - start >= 2.5):
                print("\n[PREFLIGHT] Sensors and ground truth converged!")
                # Capture initial origin
                self.origin_est_x = self.est_x
                self.origin_est_y = self.est_y
                self.origin_est_z = self.est_z
                self.true_origin_ned_x = self.true_ned_x
                self.true_origin_ned_y = self.true_ned_y
                self.true_origin_ned_z = self.true_ned_z
                print(f"[ORIGIN] EKF Origin: ({self.origin_est_x:.3f}, {self.origin_est_y:.3f}, {self.origin_est_z:.3f})")
                print(f"[ORIGIN] True NED Origin: ({self.true_origin_ned_x:.3f}, {self.true_origin_ned_y:.3f}, {self.true_origin_ned_z:.3f})")
                return True

            time.sleep(0.05)
        raise TimeoutError("Preflight sensor check timed out!")

    def takeoff(self, target_alt=0.70, timeout=15.0):
        print(f"\n[TAKEOFF] Climbing to {target_alt:.2f}m in ALT_HOLD...")
        self.set_mode("ALT_HOLD")
        if not self.arm():
            raise RuntimeError("Failed to arm vehicle!")

        start = time.time()
        climb_thr = 1630
        curr_thr = 1520

        while time.time() - start < timeout:
            self._pump()
            curr_alt = self.distance_cm / 100.0 if self.distance_cm > 0 else -self.est_z
            self._log_state()

            if curr_alt >= (target_alt - 0.05):
                print(f"\n[TAKEOFF] Target altitude reached ({curr_alt:.2f}m). Leveling...")
                self._send_rc(thr=1500)
                time.sleep(0.5)
                return True

            if curr_thr < climb_thr:
                curr_thr = min(climb_thr, curr_thr + 15)
            self._send_rc(thr=curr_thr)
            time.sleep(0.03)

        raise TimeoutError("Takeoff climb timed out!")

    def run_phase(self, phase_name, duration, roll=1500, pitch=1500, thr=1500, yaw=1500):
        print(f"\n[PHASE] >>> {phase_name} (Duration: {duration:.1f}s | Roll: {roll} | Pitch: {pitch})")
        self.phase_name = phase_name
        self.phase_start_time = time.time()

        while time.time() - self.phase_start_time < duration:
            self._send_rc(roll=roll, pitch=pitch, thr=thr, yaw=yaw)
            self._pump()
            self._log_state()

            cur_alt = self.distance_cm / 100.0
            print(
                f"\r[{phase_name}] Pitch: {self.est_pitch_deg:+.1f}° (True: {self.true_pitch_deg:+.1f}°) | "
                f"Roll: {self.est_roll_deg:+.1f}° (True: {self.true_roll_deg:+.1f}°) | "
                f"Vx: {self.est_vx:+.2f}m/s (True: {self.true_vx:+.2f}m/s) | "
                f"Vy: {self.est_vy:+.2f}m/s (True: {self.true_vy:+.2f}m/s)",
                end="", flush=True
            )
            time.sleep(0.02)

    def land_and_disarm(self, timeout=15.0):
        print("\n[LANDING] Commanding LAND mode and executing verified touchdown disarm...")
        self.phase_name = "LANDING"
        self._release_rc()
        self.set_mode("LAND")

        self.consecutive_touchdown_samples = 0
        self.last_evaluated_lidar_time = 0.0
        start = time.time()

        while time.time() - start < timeout:
            self._pump()
            now = time.time()
            self._log_state()

            if not self.is_armed:
                print("\n[LANDING] Confirmed DISARMED on ground!")
                return True

            is_new = (self.last_lidar_time > self.last_evaluated_lidar_time)
            lidar_fresh = (0.0 <= (now - self.last_lidar_time) < 0.50) if self.last_lidar_time > 0 else False
            pos_fresh = (0.0 <= (now - self.last_position_time) < 0.50) if self.last_position_time > 0 else False
            not_future = (self.last_lidar_time <= now + 0.05) and (self.last_position_time <= now + 0.05)
            lidar_m = self.distance_cm / 100.0
            ekf_alt = -self.est_z

            lidar_touch = (0.01 <= lidar_m <= 0.070)
            ekf_touch = (ekf_alt <= 0.085)

            if is_new:
                self.last_evaluated_lidar_time = self.last_lidar_time
                if lidar_fresh and pos_fresh and not_future and lidar_touch and ekf_touch:
                    self.consecutive_touchdown_samples += 1
                else:
                    self.consecutive_touchdown_samples = 0

            if self.consecutive_touchdown_samples >= 2:
                print(f"\n[LANDING] Touchdown verified across >=2 frames (LiDAR={self.distance_cm:.1f}cm). Sending DISARM...")
                self._release_rc()
                self.master.mav.command_long_send(
                    self.target_system, self.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    0.0, 21196.0, 0, 0, 0, 0, 0
                )
                for _ in range(5):
                    time.sleep(0.05)
                    self._pump()
                    if not self.is_armed:
                        return True

            time.sleep(0.02)

        print("\n[LANDING TIMEOUT] Checking proximity...")
        if self.consecutive_touchdown_samples >= 2 and (self.distance_cm <= 7.0):
            self.master.mav.command_long_send(
                self.target_system, self.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                0.0, 21196.0, 0, 0, 0, 0, 0
            )
            time.sleep(0.2)
            self._pump()
        return not self.is_armed

    def run_experiment(self):
        self.connect()
        self.preflight_wait(timeout=35.0)

        self.exp_start_time = time.time()
        self.takeoff(target_alt=0.70)

        # Switch to LOITER for controlled diagnostic inputs
        self.set_mode("LOITER")
        time.sleep(1.0)

        # Multi-Axis Sequence
        # 1. Neutral baseline
        self.run_phase("BASELINE_HOVER", duration=3.0, roll=1500, pitch=1500)

        # 2. Forward pitch pulse (1400us = nose down / forward)
        p_fwd = 1500 - self.pulse_delta_pwm
        self.run_phase("PITCH_FORWARD_PULSE", duration=self.pulse_duration, roll=1500, pitch=p_fwd)

        # 3. Brake hover
        self.run_phase("PITCH_BRAKE_HOVER", duration=self.brake_duration, roll=1500, pitch=1500)

        # 4. Backward pitch pulse (1600us = nose up / backward)
        p_back = 1500 + self.pulse_delta_pwm
        self.run_phase("PITCH_BACKWARD_PULSE", duration=self.pulse_duration, roll=1500, pitch=p_back)

        # 5. Recovery hover
        self.run_phase("PITCH_RECOVERY_HOVER", duration=self.brake_duration, roll=1500, pitch=1500)

        # 6. Right roll pulse (1600us = right wing down / roll right)
        r_right = 1500 + self.pulse_delta_pwm
        self.run_phase("ROLL_RIGHT_PULSE", duration=self.pulse_duration, roll=r_right, pitch=1500)

        # 7. Brake hover
        self.run_phase("ROLL_BRAKE_HOVER", duration=self.brake_duration, roll=1500, pitch=1500)

        # 8. Left roll pulse (1400us = left wing down / roll left)
        r_left = 1500 - self.pulse_delta_pwm
        self.run_phase("ROLL_LEFT_PULSE", duration=self.pulse_duration, roll=r_left, pitch=1500)

        # 9. Final hover
        self.run_phase("FINAL_BRAKE_HOVER", duration=self.brake_duration, roll=1500, pitch=1500)

        # 10. Land and disarm
        ok_land = self.land_and_disarm(timeout=15.0)

        self.csv_file.close()
        print(f"\n[DONE] Experiment completed! Raw telemetry saved to: {self.csv_path}")
        return ok_land


if __name__ == "__main__":
    exp = DiagnosticMultiAxisExperiment()
    ok = exp.run_experiment()
    sys.exit(0 if ok else 1)
