#!/usr/bin/env python3
"""
diagnose_pitch_rc_response.py — Controlled Diagnostic Comparison Test for Pitch RC Response
Tokyo University of Science Space Club Drone Team

Tests positive and negative pitch RC overrides in ArduPilot SITL / Loiter mode,
simultaneously recording:
1. Commanded RC Override PWM (Pitch, Roll, Throttle, Yaw)
2. ArduPilot RC_CHANNELS actual received values (chan1 to chan6)
3. Attitude (Roll, Pitch, Yaw from ATTITUDE)
4. EKF State (LOCAL_POSITION_NED: x, y, z, vx, vy, vz)
5. Ground Truth (SIM_STATE / Gazebo: true x, y, z, roll, pitch, yaw, vx, vy)
6. Sensor telemetry (OPTICAL_FLOW, DISTANCE_SENSOR)

Earth-frame vs Body-frame transforms and Estimation vs Ground Truth residuals
are explicitly computed and logged.
Ground truth is strictly isolated for evaluation and never fed into flight control.
"""

import argparse
import math
import os
import sys
import time
import csv
import threading
from pymavlink import mavutil

# Try importing Gazebo transport for direct pose logging if available
GZ_AVAILABLE = False
try:
    import gz.transport13 as gz_transport
    from gz.msgs10 import pose_v_pb2, pose_pb2
    GZ_AVAILABLE = True
except ImportError:
    pass

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
LOG_DIR = os.path.join(SIM_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)


class DiagnosticPitchExperiment:
    def __init__(self, endpoint="tcp:127.0.0.1:5762",
                 fwd_pitch_pwm=1400, fwd_duration=2.5,
                 back_pitch_pwm=1600, back_duration=2.5,
                 brake_duration=3.0,
                 output_csv="diagnostics_pitch_rc_response.csv"):
        self.endpoint = endpoint
        self.fwd_pitch_pwm = fwd_pitch_pwm
        self.fwd_duration = fwd_duration
        self.back_pitch_pwm = back_pitch_pwm
        self.back_duration = back_duration
        self.brake_duration = brake_duration

        self.master = None
        self.target_system = 1
        self.target_component = 1

        # Current commanded values
        self.cmd_roll = 1500
        self.cmd_pitch = 1500
        self.cmd_thr = 1500
        self.cmd_yaw = 1500
        self.rc_override_active = 0

        # Received RC_CHANNELS
        self.rc_chan1 = 1500
        self.rc_chan2 = 1500
        self.rc_chan3 = 1000
        self.rc_chan4 = 1500
        self.rc_chan6 = 1000

        # EKF Estimated State (LOCAL_POSITION_NED & ATTITUDE)
        self.est_x = 0.0
        self.est_y = 0.0
        self.est_z = 0.0
        self.est_vx = 0.0
        self.est_vy = 0.0
        self.est_vz = 0.0
        self.est_roll_deg = 0.0
        self.est_pitch_deg = 0.0
        self.est_yaw_deg = 0.0

        # Ground Truth State (Gazebo dynamic_pose / SIM_STATE)
        self.gz_pose_count = 0
        self.sim_state_count = 0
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

        # Sensors & Status
        self.is_armed = False
        self.custom_mode = 0
        self.current_mode_str = "STB"
        self.flow_quality = 0
        self.distance_cm = 4
        self.ekf_flags = 0
        self.last_lidar_time = time.time()

        # Origin reference for EKF
        self.origin_est_x = None
        self.origin_est_y = None

        # Experiment Phase
        self.phase_name = "STANDBY"
        self.phase_start_time = time.time()

        # CSV Logging
        self.csv_path = os.path.join(LOG_DIR, output_csv)
        self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time", "Phase", "Armed", "Mode",
            "Cmd_Roll_PWM", "Cmd_Pitch_PWM", "Cmd_Thr_PWM", "Cmd_Yaw_PWM", "Override_Active",
            "RC_Chan1_In", "RC_Chan2_In", "RC_Chan3_In", "RC_Chan4_In", "RC_Chan6_In",
            "Est_Roll_deg", "Est_Pitch_deg", "Est_Yaw_deg",
            "Est_RelX_m", "Est_RelY_m", "Est_Alt_m",
            "Est_Vx_mps", "Est_Vy_mps", "Est_Vz_mps",
            "True_Time", "True_Age_s", "True_Valid",
            "True_RelX_m", "True_RelY_m", "True_Alt_m",
            "True_Roll_deg", "True_Pitch_deg", "True_Yaw_deg",
            "True_Vx_mps", "True_Vy_mps",
            "Residual_X_m", "Residual_Y_m", "Residual_Pitch_deg",
            "FlowQual", "Lidar_Dist_cm"
        ])

        # Gazebo subscriber node
        self.gz_node = None
        if GZ_AVAILABLE:
            try:
                self.gz_node = gz_transport.Node()
                # Subscribe to model pose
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

                # Rigorous Coordinate Transformation from Gazebo ENU to ArduPilot World NED:
                # Verified from model.sdf: <gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>
                # Matrix: R = Rz(90deg) * Rx(180deg) = [[0, 1, 0], [1, 0, 0], [0, 0, -1]]
                # Thus:
                # X_NED = py (North)
                # Y_NED = px (East)
                # Z_NED = -pz (Down)
                ned_x = py
                ned_y = px
                ned_z = -pz

                self.last_true_time = now
                self.gz_pose_count += 1
                self.true_gz_x = px
                self.true_gz_y = py
                self.true_gz_z = pz
                self.true_ned_x = ned_x
                self.true_ned_y = ned_y
                self.true_ned_z = ned_z

                # Convert quaternion to euler
                qx = pose.orientation.x
                qy = pose.orientation.y
                qz = pose.orientation.z
                qw = pose.orientation.w

                sinr_cosp = 2 * (qw * qx + qy * qz)
                cosr_cosp = 1 - 2 * (qx * qx + qy * qy)
                roll = math.atan2(sinr_cosp, cosr_cosp)

                sinp = 2 * (qw * qy - qz * qx)
                if abs(sinp) >= 1:
                    pitch = math.copysign(math.pi / 2, sinp)
                else:
                    pitch = math.asin(sinp)

                siny_cosp = 2 * (qw * qz + qx * qy)
                cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
                yaw = math.atan2(siny_cosp, cosy_cosp)

                self.true_roll_deg = math.degrees(roll)
                self.true_pitch_deg = math.degrees(pitch)
                self.true_yaw_deg = math.degrees(yaw)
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

        # Explicit message intervals (20 Hz = 50,000 us)
        # 30: ATTITUDE, 32: LOCAL_POSITION_NED, 65: RC_CHANNELS, 108: SIM_STATE, 164: SIMSTATE, 100: OPTICAL_FLOW, 132: DISTANCE_SENSOR
        for msg_id in [30, 32, 65, 100, 108, 132, 164]:
            self.master.mav.command_long_send(
                self.target_system, self.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, 50000, 0, 0, 0, 0, 0
            )

    def set_ekf_origin(self, lat=35.6895, lon=139.6917, alt=50.0):
        self.master.mav.set_gps_global_origin_send(
            self.target_system,
            int(lat * 1e7), int(lon * 1e7), int(alt * 1000)
        )

    def send_mode(self, mode_num, label):
        print(f"[MODE REQUEST] {label} ({mode_num})")
        self.master.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            float(mode_num), 0, 0, 0, 0, 0
        )

    def send_arm(self):
        print("[PREFLIGHT] Sending ARM command...")
        self.master.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1.0, 21196.0, 0, 0, 0, 0, 0
        )

    def send_disarm(self):
        print("[SAFETY] Sending DISARM command...")
        self.master.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            0.0, 21196.0, 0, 0, 0, 0, 0
        )

    def send_rc_override(self, roll=1500, pitch=1500, thr=1500, yaw=1500):
        self.cmd_roll = roll
        self.cmd_pitch = pitch
        self.cmd_thr = thr
        self.cmd_yaw = yaw
        self.rc_override_active = 1
        self.master.mav.rc_channels_override_send(
            self.target_system, self.target_component,
            roll, pitch, thr, yaw,
            65535, 65535, 65535, 65535
        )

    def release_rc_override(self):
        self.rc_override_active = 0
        self.cmd_roll = 0
        self.cmd_pitch = 0
        self.cmd_thr = 0
        self.cmd_yaw = 0
        self.master.mav.rc_channels_override_send(
            self.target_system, self.target_component,
            0, 0, 0, 0, 0, 0, 0, 0
        )

    def pump(self):
        while True:
            msg = self.master.recv_match(blocking=False)
            if not msg:
                break
            if msg.get_srcSystem() != self.target_system:
                continue

            mtype = msg.get_type()
            if mtype == "HEARTBEAT":
                self.is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.custom_mode = msg.custom_mode
                mode_map = {0: "STB", 2: "ALT", 4: "GUI", 5: "LOI", 9: "LND"}
                self.current_mode_str = mode_map.get(self.custom_mode, "UNK")
            elif mtype == "RC_CHANNELS":
                self.rc_chan1 = msg.chan1_raw
                self.rc_chan2 = msg.chan2_raw
                self.rc_chan3 = msg.chan3_raw
                self.rc_chan4 = msg.chan4_raw
                self.rc_chan6 = msg.chan6_raw
            elif mtype == "ATTITUDE":
                self.est_roll_deg = math.degrees(msg.roll)
                self.est_pitch_deg = math.degrees(msg.pitch)
                self.est_yaw_deg = math.degrees(msg.yaw)
            elif mtype == "LOCAL_POSITION_NED":
                self.est_x = msg.x
                self.est_y = msg.y
                self.est_z = msg.z
                self.est_vx = msg.vx
                self.est_vy = msg.vy
                self.est_vz = msg.vz
            elif mtype == "SIM_STATE":
                self.sim_state_count += 1
                self.true_vx = msg.vn
                self.true_vy = msg.ve
                self.true_vz = msg.vd
            elif mtype == "DISTANCE_SENSOR":
                self.distance_cm = int(msg.current_distance)
                self.last_lidar_time = time.time()
            elif mtype == "OPTICAL_FLOW":
                self.flow_quality = msg.quality
            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_flags = msg.flags

    def log_sample(self, now):
        est_rx = (self.est_x - self.origin_est_x) if self.origin_est_x is not None else 0.0
        est_ry = (self.est_y - self.origin_est_y) if self.origin_est_y is not None else 0.0
        est_alt = self.distance_cm / 100.0 if self.distance_cm > 0 else -self.est_z

        true_age = (now - self.last_true_time) if self.last_true_time > 0 else 999.0
        true_valid = 1 if (self.gz_pose_count > 0 and true_age <= 0.35) else 0

        if true_valid and (self.true_origin_ned_x is not None):
            true_rx = self.true_ned_x - self.true_origin_ned_x
            true_ry = self.true_ned_y - self.true_origin_ned_y
            true_alt = -(self.true_ned_z - self.true_origin_ned_z)
            resid_x = est_rx - true_rx
            resid_y = est_ry - true_ry
            resid_pitch = self.est_pitch_deg - self.true_pitch_deg
            true_rx_str = f"{true_rx:.3f}"
            true_ry_str = f"{true_ry:.3f}"
            true_alt_str = f"{true_alt:.3f}"
            resid_x_str = f"{resid_x:.3f}"
            resid_y_str = f"{resid_y:.3f}"
            resid_pitch_str = f"{resid_pitch:.2f}"
        else:
            true_rx_str = "NaN"
            true_ry_str = "NaN"
            true_alt_str = "NaN"
            resid_x_str = "NaN"
            resid_y_str = "NaN"
            resid_pitch_str = "NaN"

        self.csv_writer.writerow([
            f"{now:.3f}", self.phase_name, "1" if self.is_armed else "0", self.current_mode_str,
            str(self.cmd_roll), str(self.cmd_pitch), str(self.cmd_thr), str(self.cmd_yaw), str(self.rc_override_active),
            str(self.rc_chan1), str(self.rc_chan2), str(self.rc_chan3), str(self.rc_chan4), str(self.rc_chan6),
            f"{self.est_roll_deg:.2f}", f"{self.est_pitch_deg:.2f}", f"{self.est_yaw_deg:.2f}",
            f"{est_rx:.3f}", f"{est_ry:.3f}", f"{est_alt:.3f}",
            f"{self.est_vx:.3f}", f"{self.est_vy:.3f}", f"{self.est_vz:.3f}",
            f"{self.last_true_time:.3f}", f"{true_age:.3f}", str(true_valid),
            true_rx_str, true_ry_str, true_alt_str,
            f"{self.true_roll_deg:.2f}", f"{self.true_pitch_deg:.2f}", f"{self.true_yaw_deg:.2f}",
            f"{self.true_vx:.3f}", f"{self.true_vy:.3f}",
            resid_x_str, resid_y_str, resid_pitch_str,
            str(self.flow_quality), str(self.distance_cm)
        ])
        self.csv_file.flush()

    def change_phase(self, new_phase):
        self.phase_name = new_phase
        self.phase_start_time = time.time()
        print(f"\n[DIAGNOSTIC PHASE] -> {new_phase}")

    def execute_controlled_test(self):
        print("=" * 70)
        print("  STARTING CONTROLLED PITCH RC RESPONSE COMPARISON TEST")
        print("  - Forward Pulse  : Pitch = 1400us for 2.5s (<1500)")
        print("  - Mid Brake      : Pitch = 1500us for 3.0s (Neutral)")
        print("  - Backward Pulse : Pitch = 1600us for 2.5s (>1500)")
        print("  - Final Brake    : Pitch = 1500us for 3.0s (Neutral)")
        print("=" * 70)

        # 1. Preflight Convergence
        print("\n[PREFLIGHT] Waiting for sensors, EKF convergence, and Gazebo ground truth...")
        start_wait = time.time()
        while time.time() - start_wait < 30.0:
            now = time.time()
            self.pump()
            if now - start_wait > 1.5:
                self.set_ekf_origin()
            flow_ok = self.flow_quality >= 30
            lidar_ok = 1 <= self.distance_cm <= 35
            ekf_ok = bool(self.ekf_flags & 2)
            gz_ok = (self.gz_pose_count >= 5) and (now - self.last_true_time <= 0.35)
            if flow_ok and lidar_ok and ekf_ok and gz_ok and (now - start_wait >= 3.0):
                print(f"[PREFLIGHT OK] FlowQ: {self.flow_quality}, LiDAR: {self.distance_cm}cm, EKF: {self.ekf_flags}, GZ Poses: {self.gz_pose_count}")
                break
            time.sleep(0.05)

        if self.gz_pose_count < 5:
            raise RuntimeError(f"Gazebo ground truth dynamic_pose stream missing! Count={self.gz_pose_count}. Aborting diagnostic test.")

        # 2. Arm in ALT_HOLD
        self.change_phase("STANDBY_GROUND")
        self.send_mode(2, "ALT_HOLD")
        time.sleep(0.4)
        self.send_arm()

        arm_start = time.time()
        while time.time() - arm_start < 5.0:
            self.pump()
            if self.is_armed:
                print("[PREFLIGHT] Vehicle Armed in ALT_HOLD!")
                break
            time.sleep(0.2)

        if not self.is_armed:
            raise RuntimeError("Failed to ARM vehicle!")

        # Log ground standby
        last_log = time.time()
        while time.time() - self.phase_start_time < 2.0:
            now = time.time()
            self.pump()
            if now - last_log >= 0.05:
                self.log_sample(now)
                last_log = now
            time.sleep(0.01)

        self.origin_est_x = self.est_x
        self.origin_est_y = self.est_y
        if self.gz_pose_count > 0 and (time.time() - self.last_true_time <= 0.35):
            self.true_origin_ned_x = self.true_ned_x
            self.true_origin_ned_y = self.true_ned_y
            self.true_origin_ned_z = self.true_ned_z
            print(f"[ORIGIN CAPTURED] EKF NED Origin: ({self.origin_est_x:.3f}, {self.origin_est_y:.3f}) | GZ NED Origin: ({self.true_origin_ned_x:.3f}, {self.true_origin_ned_y:.3f}, {self.true_origin_ned_z:.3f})")
        else:
            raise RuntimeError("Failed to capture valid Gazebo ground truth origin! Ground truth is stale or absent.")

        # 3. Takeoff Climb to 0.70m
        self.change_phase("TAKEOFF_CLIMB")
        last_cmd_send = 0
        while time.time() - self.phase_start_time < 12.0:
            now = time.time()
            self.pump()
            if now - last_cmd_send >= 0.05:
                self.send_rc_override(roll=1500, pitch=1500, thr=1650, yaw=1500)
                last_cmd_send = now

            if now - last_log >= 0.05:
                self.log_sample(now)
                last_log = now

            if self.distance_cm >= 65:
                print(f"[TAKEOFF REACHED] Altitude {self.distance_cm}cm >= 65cm! Leveling throttle to 1500 & switching to LOITER...")
                self.send_mode(5, "LOITER")
                self.send_rc_override(roll=1500, pitch=1500, thr=1500, yaw=1500)
                break
            time.sleep(0.01)

        # 4. Phase: BASELINE_HOVER (3.0s)
        self.change_phase("BASELINE_HOVER")
        while time.time() - self.phase_start_time < 3.0:
            now = time.time()
            self.pump()
            if now - last_cmd_send >= 0.05:
                self.send_rc_override(roll=1500, pitch=1500, thr=1500, yaw=1500)
                last_cmd_send = now
            if now - last_log >= 0.05:
                self.log_sample(now)
                last_log = now
            time.sleep(0.01)

        # Print state at end of baseline
        rx_b = self.est_x - self.origin_est_x
        print(f"[*] Baseline Complete: EstRelX = {rx_b:+.3f}m, Yaw = {self.est_yaw_deg:.1f}°, RC2 = {self.rc_chan2}us")

        # 5. Phase: TEST_FORWARD_PULSE (Pitch = 1400us for 2.5s)
        self.change_phase("TEST_FORWARD_PULSE")
        while time.time() - self.phase_start_time < self.fwd_duration:
            now = time.time()
            self.pump()
            if now - last_cmd_send >= 0.05:
                self.send_rc_override(roll=1500, pitch=self.fwd_pitch_pwm, thr=1500, yaw=1500)
                last_cmd_send = now
            if now - last_log >= 0.05:
                self.log_sample(now)
                last_log = now
            time.sleep(0.01)

        rx_fwd = self.est_x - self.origin_est_x
        print(f"[*] Forward Pulse End: EstRelX = {rx_fwd:+.3f}m, EstPitch = {self.est_pitch_deg:.1f}°, RC2 = {self.rc_chan2}us")

        # 6. Phase: MID_BRAKE_HOVER (Pitch = 1500us for 3.0s)
        self.change_phase("MID_BRAKE_HOVER")
        while time.time() - self.phase_start_time < self.brake_duration:
            now = time.time()
            self.pump()
            if now - last_cmd_send >= 0.05:
                self.send_rc_override(roll=1500, pitch=1500, thr=1500, yaw=1500)
                last_cmd_send = now
            if now - last_log >= 0.05:
                self.log_sample(now)
                last_log = now
            time.sleep(0.01)

        rx_mid = self.est_x - self.origin_est_x
        print(f"[*] Mid Brake Settled: EstRelX = {rx_mid:+.3f}m, EstPitch = {self.est_pitch_deg:.1f}°, RC2 = {self.rc_chan2}us")

        # 7. Phase: TEST_BACKWARD_PULSE (Pitch = 1600us for 2.5s)
        self.change_phase("TEST_BACKWARD_PULSE")
        while time.time() - self.phase_start_time < self.back_duration:
            now = time.time()
            self.pump()
            if now - last_cmd_send >= 0.05:
                self.send_rc_override(roll=1500, pitch=self.back_pitch_pwm, thr=1500, yaw=1500)
                last_cmd_send = now
            if now - last_log >= 0.05:
                self.log_sample(now)
                last_log = now
            time.sleep(0.01)

        rx_back = self.est_x - self.origin_est_x
        print(f"[*] Backward Pulse End: EstRelX = {rx_back:+.3f}m, EstPitch = {self.est_pitch_deg:.1f}°, RC2 = {self.rc_chan2}us")

        # 8. Phase: FINAL_BRAKE_HOVER (Pitch = 1500us for 3.0s)
        self.change_phase("FINAL_BRAKE_HOVER")
        while time.time() - self.phase_start_time < self.brake_duration:
            now = time.time()
            self.pump()
            if now - last_cmd_send >= 0.05:
                self.send_rc_override(roll=1500, pitch=1500, thr=1500, yaw=1500)
                last_cmd_send = now
            if now - last_log >= 0.05:
                self.log_sample(now)
                last_log = now
            time.sleep(0.01)

        rx_final = self.est_x - self.origin_est_x
        print(f"[*] Final Brake Settled: EstRelX = {rx_final:+.3f}m, EstPitch = {self.est_pitch_deg:.1f}°, RC2 = {self.rc_chan2}us")

        # 9. Phase: CONTROLLED_DESCENT & TOUCHDOWN
        self.change_phase("CONTROLLED_DESCENT")
        self.release_rc_override()
        self.send_mode(9, "LAND")

        descent_start = time.time()
        consecutive_touch = 0
        while time.time() - descent_start < 15.0:
            now = time.time()
            self.pump()
            if now - last_log >= 0.05:
                self.log_sample(now)
                last_log = now

            if 0 < self.distance_cm <= 7:
                consecutive_touch += 1
            else:
                consecutive_touch = 0

            if consecutive_touch >= 2 or not self.is_armed:
                print(f"[TOUCHDOWN DETECTED] LiDAR: {self.distance_cm}cm. Disarming...")
                self.send_disarm()
                self.change_phase("TOUCHDOWN_DISARM")
                break
            time.sleep(0.02)

        # Log tail
        for _ in range(10):
            now = time.time()
            self.pump()
            self.log_sample(now)
            time.sleep(0.05)

        self.csv_file.close()
        print(f"\n[COMPLETE] Controlled diagnostic experiment logged to:\n  -> {self.csv_path}")
        return self.csv_path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Controlled Diagnostic Test for Pitch RC Response")
    parser.add_argument("--endpoint", default="tcp:127.0.0.1:5762")
    parser.add_argument("--fwd-pitch", type=int, default=1400)
    parser.add_argument("--fwd-sec", type=float, default=2.5)
    parser.add_argument("--back-pitch", type=int, default=1600)
    parser.add_argument("--back-sec", type=float, default=2.5)
    parser.add_argument("--brake-sec", type=float, default=3.0)
    parser.add_argument("--output", default="diagnostics_pitch_rc_response.csv")
    args = parser.parse_args()

    diag = DiagnosticPitchExperiment(
        endpoint=args.endpoint,
        fwd_pitch_pwm=args.fwd_pitch,
        fwd_duration=args.fwd_sec,
        back_pitch_pwm=args.back_pitch,
        back_duration=args.back_sec,
        brake_duration=args.brake_sec,
        output_csv=args.output
    )
    try:
        diag.connect()
        diag.execute_controlled_test()
    except Exception as e:
        print(f"[DIAGNOSTIC ERROR] {e}")
        diag.release_rc_override()
        if diag.csv_file:
            diag.csv_file.close()
        sys.exit(1)
