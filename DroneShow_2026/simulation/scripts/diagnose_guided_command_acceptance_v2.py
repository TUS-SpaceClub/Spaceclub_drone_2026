#!/usr/bin/env python3
"""
diagnose_guided_command_acceptance_v2.py — Rigorous Time-Synchronized Verification Harness
Tokyo University of Science Space Club Drone Team

Addresses all requirements from 2026-10-22 review:
1. Strict multi-clock recording:
   - FC internal time: time_boot_ms (from LOCAL_POSITION_NED, POSITION_TARGET_LOCAL_NED)
   - Gazebo simulation time: sim_time_s (from Gazebo header.stamp sec + nsec)
   - Host reception timestamp and age/freshness (host_recv_time, data_age)
   - Origin timestamps (origin_fc_boot_s, origin_gz_sim_s, origin_host_s)
2. Numerical verification on the SAME clocks:
   - FC consistency: Delta_Est_Pos vs Integral(Est_Vel * dt_fc)
   - Gazebo consistency: Delta_True_Pos vs Integral(True_Vel * dt_gz)
   - Real Time Factor (RTF) tracking: RTF_FC and RTF_GZ
3. Strict True_Valid flag:
   - True_Valid=1 ONLY if true_origin is set, True_RelX is finite, and gz_age <= 0.35s.
4. Programmatic FC target verification:
   - Tracks fc_target_x, fc_target_time_boot_ms, sysid, compid, freshness, and diff across all phases.
5. Conservative Simulation Safety Harness (Watchdog):
   - Aborts if |True_RelX| > 2.0m, |True_RelY| > 1.0m, True_Alt not in [0.20, 1.30]m, |Attitude| > 20 deg.
   - Ground truth is strictly used for safety watchdog and evaluation, NEVER fed into flight control logic.
6. Phase duration governed by SIMULATION TIME, eliminating wall-clock speedup/slowdown skew.
"""

import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime

from pymavlink import mavutil

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
LOG_DIR = os.path.join(SIM_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)

sys.path.insert(0, SCRIPT_DIR)
try:
    from coordinate_transform import (
        gz_pos_to_ned,
        gz_quat_to_ned_euler_deg,
        gz_vel_to_ned,
    )
    TRANSFORM_AVAILABLE = True
except ImportError:
    TRANSFORM_AVAILABLE = False


class TimeSynchronizedGuidedDiagnostics:
    def __init__(self, endpoint="tcp:127.0.0.1:5762", target_dist=0.50):
        self.endpoint = endpoint
        self.target_dist = target_dist
        self.master = None
        self.target_system = 1
        self.target_component = 1

        # Host Wall Clock
        self.host_start_time = time.time()

        # FC Telemetry & Internal Clocks
        self.fc_boot_time_ms = 0
        self.prev_fc_boot_time_ms = None
        self.prev_fc_host_time = None
        self.fc_rtf = 1.0
        self.is_armed = False
        self.custom_mode = -1
        self.mode_str = "UNK"
        self.last_heartbeat_host_time = 0.0

        # EKF Estimated States
        self.est_x = 0.0
        self.est_y = 0.0
        self.est_z = 0.0
        self.est_vx = 0.0
        self.est_vy = 0.0
        self.est_vz = 0.0
        self.est_roll = 0.0
        self.est_pitch = 0.0
        self.est_yaw = 0.0
        self.last_pos_host_time = 0.0

        # EKF Internal Numerical Integration on FC clock
        self.ekf_int_vx_m = 0.0
        self.ekf_int_vy_m = 0.0
        self.prev_ekf_calc_boot_ms = None

        # Sensors
        self.lidar_cm = 4.0
        self.flow_quality = 0
        self.ekf_flags = 0
        self.last_lidar_host_time = 0.0

        # RC Inputs
        self.rc_chan1 = 1500
        self.rc_chan2 = 1500
        self.rc_chan3 = 1000
        self.rc_chan4 = 1500
        self.rc_chan6 = 1000
        self.rc_override_active = 0

        # Commanded Target (What we sent)
        self.cmd_time_boot_ms = 0
        self.cmd_frame = 0
        self.cmd_type_mask = 0
        self.cmd_x = 0.0
        self.cmd_y = 0.0
        self.cmd_z = 0.0

        # FC Returned Target (POSITION_TARGET_LOCAL_NED)
        self.fc_target_boot_ms = 0
        self.fc_target_sysid = 0
        self.fc_target_compid = 0
        self.fc_target_x = float('nan')
        self.fc_target_y = float('nan')
        self.fc_target_z = float('nan')
        self.fc_target_vx = float('nan')
        self.fc_target_vy = float('nan')
        self.fc_target_vz = float('nan')
        self.fc_type_mask = 0
        self.last_fc_target_host_time = 0.0
        self.fc_target_match = False
        self.fc_target_diff_m = float('nan')

        # Nav Controller Output (NAV_CONTROLLER_OUTPUT)
        self.nav_roll = 0.0
        self.nav_pitch = 0.0
        self.nav_bearing = 0.0
        self.target_bearing = 0.0
        self.wp_dist = 0.0
        self.alt_error = 0.0
        self.last_nav_host_time = 0.0

        # STATUSTEXT messages
        self.latest_statustext = ""

        # Gazebo Ground Truth & Simulation Clocks
        self.gz_sim_time_s = 0.0
        self.prev_gz_sim_time_s = None
        self.prev_gz_host_time = None
        self.gz_rtf = 1.0
        self.gz_host_recv_time = 0.0
        self.true_x = 0.0
        self.true_y = 0.0
        self.true_z = 0.0
        self.true_vx = 0.0
        self.true_vy = 0.0
        self.true_vz = 0.0
        self.true_roll = 0.0
        self.true_pitch = 0.0
        self.true_yaw = 0.0
        self.prev_true_pos = None
        self.gz_pose_count = 0

        # Gazebo Internal Numerical Integration on Gazebo clock
        self.gz_int_vx_m = 0.0
        self.gz_int_vy_m = 0.0
        self.prev_gz_calc_sim_s = None

        # Origins (Set at start of HOVER_INITIAL)
        self.origin_set = False
        self.origin_est_x = None
        self.origin_est_y = None
        self.origin_est_z = None
        self.origin_true_x = None
        self.origin_true_y = None
        self.origin_true_z = None
        self.origin_fc_boot_s = None
        self.origin_gz_sim_s = None
        self.origin_host_s = None

        # Experiment metadata & Safety Harness
        self.phase_name = "STANDBY"
        self.phase_start_fc_boot_s = 0.0
        self.phase_start_gz_sim_s = 0.0
        self.safety_abort_triggered = False
        self.safety_abort_reason = ""

        # Setup Timestamped CSV
        now_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = os.path.join(LOG_DIR, f"diagnostics_time_sync_{now_str}.csv")
        self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            # Clocks & Freshness
            "Host_Time_s", "FC_Boot_Time_s", "GZ_Sim_Time_s", "RTF_FC", "RTF_GZ",
            "Phase", "Armed", "Custom_Mode", "Mode_Str",
            # Commanded Target
            "Cmd_Target_X", "Cmd_Target_Y", "Cmd_Target_Z", "Cmd_Frame", "Cmd_Type_Mask",
            # FC Returned Target & Match Verification
            "FC_Target_Boot_s", "FC_Target_SysID", "FC_Target_CompID", "FC_Target_Fresh_s",
            "FC_Target_X", "FC_Target_Y", "FC_Target_Z", "FC_Target_Match", "FC_Target_Diff_m",
            # Nav Controller Output
            "Nav_Roll_deg", "Nav_Pitch_deg", "Nav_Bearing_deg", "WP_Dist_m", "Alt_Error_m",
            # EKF Estimated State & FC Clock Integration
            "Est_RelX_m", "Est_RelY_m", "Est_RelZ_m",
            "Est_Vx_mps", "Est_Vy_mps", "Est_Vz_mps",
            "Est_Int_Vx_m", "Est_Int_Vy_m",
            "Est_Roll_deg", "Est_Pitch_deg", "Est_Yaw_deg",
            # Gazebo True State & Gazebo Clock Integration
            "True_Valid", "True_Age_s",
            "True_RelX_m", "True_RelY_m", "True_RelZ_m",
            "True_Vx_mps", "True_Vy_mps", "True_Vz_mps",
            "True_Int_Vx_m", "True_Int_Vy_m",
            "True_Roll_deg", "True_Pitch_deg", "True_Yaw_deg",
            # Sensors & RC
            "RC_Chan1", "RC_Chan2", "RC_Chan3", "RC_Chan4", "RC_Override_Active",
            "Flow_Qual", "Lidar_Dist_cm", "Safety_Abort", "StatusText"
        ])

        self._setup_gz_transport()

    def _setup_gz_transport(self):
        try:
            import gz.transport13 as gz_transport
            from gz.msgs10 import pose_v_pb2

            self.gz_node = gz_transport.Node()
            topic = "/world/ntm_indoor_world/dynamic_pose/info"

            def cb(msg: pose_v_pb2.Pose_V):
                now_host = time.time()
                # 1. Extract Gazebo exact simulation time from header
                gz_sim_s = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9

                for pose in msg.pose:
                    if pose.name == "ntm_drone":
                        px = pose.position.x
                        py = pose.position.y
                        pz = pose.position.z

                        if TRANSFORM_AVAILABLE:
                            p_ned = gz_pos_to_ned([px, py, pz], legacy_90=False)
                            ned_x, ned_y, ned_z = p_ned[0], p_ned[1], p_ned[2]
                            r, p, y = gz_quat_to_ned_euler_deg([
                                pose.orientation.x, pose.orientation.y,
                                pose.orientation.z, pose.orientation.w
                            ], legacy_90=False)
                        else:
                            ned_x, ned_y, ned_z = px, py, -pz
                            r, p, y = 0.0, 0.0, 0.0

                        # Calculate true velocity on GAZEBO SIMULATION CLOCK (not host clock)
                        if self.prev_true_pos is not None and self.prev_gz_sim_time_s is not None:
                            dt_gz = gz_sim_s - self.prev_gz_sim_time_s
                            if 0.001 <= dt_gz <= 0.20:
                                vx = (ned_x - self.prev_true_pos[0]) / dt_gz
                                vy = (ned_y - self.prev_true_pos[1]) / dt_gz
                                vz = (ned_z - self.prev_true_pos[2]) / dt_gz
                                # Mild smoothing to filter out discrete physics stepping jitter
                                alpha = 0.30
                                self.true_vx = (1.0 - alpha) * self.true_vx + alpha * vx
                                self.true_vy = (1.0 - alpha) * self.true_vy + alpha * vy
                                self.true_vz = (1.0 - alpha) * self.true_vz + alpha * vz

                                # Cumulative integration on Gazebo clock once origin is established
                                if self.origin_set:
                                    self.gz_int_vx_m += self.true_vx * dt_gz
                                    self.gz_int_vy_m += self.true_vy * dt_gz

                        # Calculate Gazebo Real-Time Factor (RTF)
                        if self.prev_gz_host_time is not None and self.prev_gz_sim_time_s is not None:
                            dt_host = now_host - self.prev_gz_host_time
                            dt_sim = gz_sim_s - self.prev_gz_sim_time_s
                            if dt_host > 0.01:
                                self.gz_rtf = dt_sim / dt_host

                        self.prev_true_pos = (ned_x, ned_y, ned_z)
                        self.prev_gz_sim_time_s = gz_sim_s
                        self.prev_gz_host_time = now_host
                        self.gz_sim_time_s = gz_sim_s
                        self.gz_host_recv_time = now_host
                        self.true_x = ned_x
                        self.true_y = ned_y
                        self.true_z = ned_z
                        self.true_roll = r
                        self.true_pitch = p
                        self.true_yaw = y
                        self.gz_pose_count += 1
                        break

            if self.gz_node.subscribe(pose_v_pb2.Pose_V, topic, cb):
                print(f"[GZ TRANSPORT] Subscribed to {topic}")
            else:
                print(f"[GZ TRANSPORT WARNING] Failed to subscribe to {topic}")
        except Exception as e:
            print(f"[GZ TRANSPORT WARNING] Could not initialize gz.transport: {e}")

    def connect(self):
        endpoints = [self.endpoint, "tcp:127.0.0.1:5762", "udpin:127.0.0.1:14550", "tcp:127.0.0.1:5760"]
        endpoints = list(dict.fromkeys(endpoints))

        for ep in endpoints:
            print(f"[CONNECT] Trying {ep}...")
            try:
                conn = mavutil.mavlink_connection(ep, source_system=255, source_component=196)
                hb = conn.wait_heartbeat(timeout=3.0)
                if hb and hb.get_srcSystem() == self.target_system:
                    self.master = conn
                    print(f"[CONNECT] Connected to System {self.target_system} on {ep}")
                    break
            except Exception:
                pass

        if not self.master:
            raise ConnectionError("Failed to connect to SITL!")

        # Request high-frequency data streams
        self.master.mav.request_data_stream_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1
        )
        for msg_id in [0, 30, 32, 62, 65, 85, 132]:
            self.master.mav.command_long_send(
                self.target_system, self.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, 50000, 0, 0, 0, 0, 0
            )

    def pump(self):
        now_host = time.time()
        while True:
            msg = self.master.recv_match(blocking=False)
            if not msg:
                break
            # STRICT FILTERING BY TARGET SYSTEM AND COMPONENT
            if msg.get_srcSystem() != self.target_system or msg.get_srcComponent() != self.target_component:
                continue

            mtype = msg.get_type()

            if mtype == "HEARTBEAT":
                self.is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.custom_mode = msg.custom_mode
                mode_map = {0: "STABILIZE", 2: "ALT_HOLD", 4: "GUIDED", 5: "LOITER", 9: "LAND"}
                self.mode_str = mode_map.get(self.custom_mode, f"MODE_{self.custom_mode}")
                self.last_heartbeat_host_time = now_host

            elif mtype == "LOCAL_POSITION_NED":
                self.fc_boot_time_ms = msg.time_boot_ms
                boot_s = msg.time_boot_ms * 1e-3

                # Track FC Real Time Factor (RTF)
                if self.prev_fc_boot_time_ms is not None and self.prev_fc_host_time is not None:
                    dt_host = now_host - self.prev_fc_host_time
                    dt_fc = (msg.time_boot_ms - self.prev_fc_boot_time_ms) * 1e-3
                    if dt_host > 0.01:
                        self.fc_rtf = dt_fc / dt_host

                # Cumulative integration of Est_Vx on FC clock
                if self.origin_set and self.prev_fc_boot_time_ms is not None:
                    dt_fc = (msg.time_boot_ms - self.prev_fc_boot_time_ms) * 1e-3
                    if 0.001 <= dt_fc <= 0.50:
                        self.ekf_int_vx_m += self.est_vx * dt_fc
                        self.ekf_int_vy_m += self.est_vy * dt_fc

                self.prev_fc_boot_time_ms = msg.time_boot_ms
                self.prev_fc_host_time = now_host

                self.est_x = msg.x
                self.est_y = msg.y
                self.est_z = msg.z
                self.est_vx = msg.vx
                self.est_vy = msg.vy
                self.est_vz = msg.vz
                self.last_pos_host_time = now_host

            elif mtype == "ATTITUDE":
                self.est_roll = math.degrees(msg.roll)
                self.est_pitch = math.degrees(msg.pitch)
                self.est_yaw = math.degrees(msg.yaw)

            elif mtype == "POSITION_TARGET_LOCAL_NED":
                self.fc_target_boot_ms = msg.time_boot_ms
                self.fc_target_sysid = msg.get_srcSystem()
                self.fc_target_compid = msg.get_srcComponent()
                self.fc_target_x = msg.x
                self.fc_target_y = msg.y
                self.fc_target_z = msg.z
                self.fc_target_vx = msg.vx
                self.fc_target_vy = msg.vy
                self.fc_target_vz = msg.vz
                self.fc_type_mask = msg.type_mask
                self.last_fc_target_host_time = now_host

                # Evaluate target match
                if self.phase_name in ["HOVER_INITIAL", "MOVE_FORWARD", "HOVER_MID", "MOVE_BACKWARD", "HOVER_FINAL"]:
                    diff = abs(self.fc_target_x - self.cmd_x)
                    self.fc_target_diff_m = diff
                    self.fc_target_match = (diff <= 0.05) and (self.fc_target_sysid == self.target_system)
                else:
                    self.fc_target_diff_m = float('nan')
                    self.fc_target_match = False

            elif mtype == "NAV_CONTROLLER_OUTPUT":
                self.nav_roll = msg.nav_roll
                self.nav_pitch = msg.nav_pitch
                self.nav_bearing = msg.nav_bearing
                self.target_bearing = msg.target_bearing
                self.wp_dist = msg.wp_dist
                self.alt_error = msg.alt_error
                self.last_nav_host_time = now_host

            elif mtype == "STATUSTEXT":
                text = msg.text
                self.latest_statustext = text
                print(f"\n[FC STATUSTEXT] {text}")

            elif mtype == "RC_CHANNELS":
                self.rc_chan1 = msg.chan1_raw
                self.rc_chan2 = msg.chan2_raw
                self.rc_chan3 = msg.chan3_raw
                self.rc_chan4 = msg.chan4_raw
                self.rc_chan6 = getattr(msg, "chan6_raw", 1000)

            elif mtype == "DISTANCE_SENSOR":
                dist = msg.current_distance
                if math.isfinite(dist) and 0 < dist < 4000:
                    self.lidar_cm = dist
                    self.last_lidar_host_time = now_host

            elif mtype == "OPTICAL_FLOW":
                self.flow_quality = msg.quality

            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_flags = msg.flags

    def check_safety_harness(self):
        """
        Conservative Simulation Safety Watchdog Harness.
        Aborts simulation trial immediately if thresholds are exceeded.
        Ground truth is strictly used for this watchdog check, NEVER for control.
        """
        if self.phase_name in ["STANDBY", "STANDBY_GROUND", "CONTROLLED_DESCENT", "TOUCHDOWN_DISARM", "SAFETY_ABORT"]:
            return True

        if not self.origin_set:
            return True

        trx = self.true_x - self.origin_true_x
        try_ = self.true_y - self.origin_true_y
        true_alt = -self.true_z

        # 1. Horizontal deviation limit
        if abs(trx) > 2.00:
            self.safety_abort_triggered = True
            self.safety_abort_reason = f"Horizontal X deviation {trx:.3f}m exceeds limit (+/-2.00m)"
            return False
        if abs(try_) > 1.00:
            self.safety_abort_triggered = True
            self.safety_abort_reason = f"Horizontal Y deviation {try_:.3f}m exceeds limit (+/-1.00m)"
            return False

        # 2. Altitude bounds
        if self.phase_name != "TAKEOFF_CLIMB":
            if true_alt < 0.20:
                self.safety_abort_triggered = True
                self.safety_abort_reason = f"Altitude {true_alt:.3f}m dropped below minimum (0.20m)"
                return False
            if true_alt > 1.30:
                self.safety_abort_triggered = True
                self.safety_abort_reason = f"Altitude {true_alt:.3f}m exceeded ceiling (1.30m)"
                return False

        # 3. Attitude limits (<= 20 deg)
        if abs(self.true_roll) > 20.0 or abs(self.true_pitch) > 20.0:
            self.safety_abort_triggered = True
            self.safety_abort_reason = f"Attitude roll={self.true_roll:.1f} / pitch={self.true_pitch:.1f} exceeded 20 deg"
            return False

        return True

    def log_state(self):
        now_host = time.time()
        fc_boot_s = self.fc_boot_time_ms * 1e-3

        # EKF relative position
        if self.origin_est_x is not None:
            rx = self.est_x - self.origin_est_x
            ry = self.est_y - self.origin_est_y
            rz = self.est_z - self.origin_est_z
        else:
            rx, ry, rz = float('nan'), float('nan'), float('nan')

        # Gazebo relative position & strict validity check
        gz_age_s = (now_host - self.gz_host_recv_time) if self.gz_host_recv_time > 0 else float('nan')
        if self.origin_true_x is not None and gz_age_s <= 0.35:
            trx = self.true_x - self.origin_true_x
            try_ = self.true_y - self.origin_true_y
            trz = self.true_z - self.origin_true_z
            true_valid = 1 if (math.isfinite(trx) and math.isfinite(try_) and math.isfinite(trz)) else 0
        else:
            trx, try_, trz = float('nan'), float('nan'), float('nan')
            true_valid = 0

        # FC Target freshness
        fc_tgt_fresh = (now_host - self.last_fc_target_host_time) if self.last_fc_target_host_time > 0 else float('nan')

        self.csv_writer.writerow([
            # Clocks & Freshness
            f"{now_host:.3f}", f"{fc_boot_s:.3f}", f"{self.gz_sim_time_s:.3f}",
            f"{self.fc_rtf:.3f}", f"{self.gz_rtf:.3f}",
            self.phase_name, 1 if self.is_armed else 0, self.custom_mode, self.mode_str,
            # Commanded Target
            f"{self.cmd_x:.4f}", f"{self.cmd_y:.4f}", f"{self.cmd_z:.4f}", self.cmd_frame, self.cmd_type_mask,
            # FC Returned Target & Match Verification
            f"{self.fc_target_boot_ms*1e-3:.3f}", self.fc_target_sysid, self.fc_target_compid, f"{fc_tgt_fresh:.3f}",
            f"{self.fc_target_x:.4f}", f"{self.fc_target_y:.4f}", f"{self.fc_target_z:.4f}",
            1 if self.fc_target_match else 0, f"{self.fc_target_diff_m:.4f}",
            # Nav Controller Output
            f"{self.nav_roll:.2f}", f"{self.nav_pitch:.2f}", f"{self.nav_bearing:.1f}",
            f"{self.wp_dist:.3f}", f"{self.alt_error:.3f}",
            # EKF Estimated State & FC Clock Integration
            f"{rx:.4f}", f"{ry:.4f}", f"{rz:.4f}",
            f"{self.est_vx:.4f}", f"{self.est_vy:.4f}", f"{self.est_vz:.4f}",
            f"{self.ekf_int_vx_m:.4f}", f"{self.ekf_int_vy_m:.4f}",
            f"{self.est_roll:.2f}", f"{self.est_pitch:.2f}", f"{self.est_yaw:.2f}",
            # Gazebo True State & Gazebo Clock Integration
            true_valid, f"{gz_age_s:.3f}",
            f"{trx:.4f}", f"{try_:.4f}", f"{trz:.4f}",
            f"{self.true_vx:.4f}", f"{self.true_vy:.4f}", f"{self.true_vz:.4f}",
            f"{self.gz_int_vx_m:.4f}", f"{self.gz_int_vy_m:.4f}",
            f"{self.true_roll:.2f}", f"{self.true_pitch:.2f}", f"{self.true_yaw:.2f}",
            # Sensors & RC
            self.rc_chan1, self.rc_chan2, self.rc_chan3, self.rc_chan4, self.rc_override_active,
            self.flow_quality, f"{self.lidar_cm:.1f}", 1 if self.safety_abort_triggered else 0, self.latest_statustext
        ])
        self.csv_file.flush()

    def set_mode(self, mode_name, timeout_sim_s=5.0):
        mode_map = {"STABILIZE": 0, "ALT_HOLD": 2, "GUIDED": 4, "LOITER": 5, "LAND": 9}
        target_custom = mode_map.get(mode_name, 0)
        print(f"[MODE REQUEST] Switching to {mode_name} (Mode {target_custom})...")

        start_boot_s = self.fc_boot_time_ms * 1e-3
        while (self.fc_boot_time_ms * 1e-3 - start_boot_s) < timeout_sim_s:
            self.pump()
            if self.custom_mode == target_custom:
                print(f"[MODE CONFIRMED] Vehicle confirmed in {mode_name} (Mode {self.custom_mode}) from FC HEARTBEAT!")
                return True
            self.master.mav.command_long_send(
                self.target_system, self.target_component,
                mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                target_custom, 0, 0, 0, 0, 0
            )
            time.sleep(0.05)
        return False

    def send_position_target(self, x, y, z, coordinate_frame=mavutil.mavlink.MAV_FRAME_LOCAL_NED):
        # Type mask 3576: Use Pos only (ignore vel, acc, yaw, yaw_rate)
        type_mask = 0b0000110111111000
        time_boot_ms = self.fc_boot_time_ms

        self.cmd_time_boot_ms = time_boot_ms
        self.cmd_frame = coordinate_frame
        self.cmd_type_mask = type_mask
        self.cmd_x = x
        self.cmd_y = y
        self.cmd_z = z

        self.master.mav.set_position_target_local_ned_send(
            time_boot_ms, self.target_system, self.target_component,
            coordinate_frame, type_mask,
            x, y, z,
            0, 0, 0,
            0, 0, 0,
            0, 0
        )

    def release_rc_overrides(self):
        print("[RC OVERRIDE] Releasing all RC overrides (sending zeros)...")
        self.rc_override_active = 0
        self.master.mav.rc_channels_override_send(
            self.target_system, self.target_component,
            0, 0, 0, 0, 0, 0, 0, 0
        )

    def land_and_disarm(self, timeout_sim_s=15.0):
        print("\n[LANDING] Commanding LAND mode and executing verified touchdown disarm...")
        if not self.safety_abort_triggered:
            self.phase_name = "CONTROLLED_DESCENT"
        self.release_rc_overrides()
        self.set_mode("LAND")

        consecutive_touchdown = 0
        last_eval_time = 0.0
        start_boot_s = self.fc_boot_time_ms * 1e-3

        while (self.fc_boot_time_ms * 1e-3 - start_boot_s) < timeout_sim_s:
            self.pump()
            now = time.time()
            self.log_state()

            if not self.is_armed:
                print("\n[LANDING] Confirmed DISARMED on ground!")
                if not self.safety_abort_triggered:
                    self.phase_name = "TOUCHDOWN_DISARM"
                self.log_state()
                return True

            is_new = (self.last_lidar_host_time > last_eval_time)
            lidar_fresh = (0.0 <= now - self.last_lidar_host_time < 0.50) if self.last_lidar_host_time > 0 else False
            pos_fresh = (0.0 <= now - self.last_pos_host_time < 0.50) if self.last_pos_host_time > 0 else False
            lidar_m = self.lidar_cm / 100.0
            ekf_alt = -self.est_z

            lidar_touch = (0.01 <= lidar_m <= 0.070)
            ekf_touch = (ekf_alt <= 0.085)

            if is_new:
                last_eval_time = self.last_lidar_host_time
                if lidar_fresh and pos_fresh and lidar_touch and ekf_touch:
                    consecutive_touchdown += 1
                else:
                    consecutive_touchdown = 0

            if consecutive_touchdown >= 2:
                print(f"\n[LANDING] Touchdown verified across >=2 frames (LiDAR={self.lidar_cm:.1f}cm). Sending DISARM...")
                self.master.mav.command_long_send(
                    self.target_system, self.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    0.0, 21196.0, 0, 0, 0, 0, 0
                )
                time.sleep(0.05)

            time.sleep(0.02)

        return not self.is_armed

    def run(self):
        self.connect()

        print("[PREFLIGHT] Waiting for convergence...")
        start_host = time.time()
        while time.time() - start_host < 35.0:
            self.pump()
            gz_ok = (self.gz_pose_count > 5) if (hasattr(self, "gz_node") and self.gz_node is not None) else True
            print(
                f"\r[PREFLIGHT] FlowQ: {self.flow_quality}/30 | LiDAR: {self.lidar_cm:.0f}cm | "
                f"EKF: {self.ekf_flags} | GZ Poses: {self.gz_pose_count}",
                end="", flush=True
            )
            if self.flow_quality >= 30 and 1.0 <= self.lidar_cm <= 35.0 and (self.ekf_flags & 2) and gz_ok:
                print("\n[PREFLIGHT] Convergence verified!")
                break
            time.sleep(0.05)

        # 1. STANDBY_GROUND
        self.phase_name = "STANDBY_GROUND"
        self.set_mode("ALT_HOLD")
        time.sleep(0.3)

        print("[ARMING] Arming in ALT_HOLD...")
        self.master.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1.0, 21196.0, 0, 0, 0, 0, 0
        )
        t0 = time.time()
        while time.time() - t0 < 5.0:
            self.pump()
            if self.is_armed:
                print("[ARMED] Motors armed!")
                break
            time.sleep(0.05)

        # Log standby ground
        t_standby = time.time()
        while time.time() - t_standby < 1.5:
            self.pump()
            self.log_state()
            time.sleep(0.02)

        # 2. TAKEOFF_CLIMB (AltHold)
        self.phase_name = "TAKEOFF_CLIMB"
        print(f"\n[TAKEOFF] Climbing to ~70cm in ALT_HOLD...")
        self.rc_override_active = 1
        t_climb = time.time()
        while time.time() - t_climb < 12.0:
            self.pump()
            self.master.mav.rc_channels_override_send(
                self.target_system, self.target_component,
                65535, 65535, 1650, 65535, 65535, 65535, 65535, 65535
            )
            self.log_state()
            if self.lidar_cm >= 68.0:
                print(f"[TAKEOFF COMPLETE] Reached {self.lidar_cm:.1f}cm!")
                break
            time.sleep(0.02)

        # 3. TRANSITION TO GUIDED & VERIFY COMPLETE RC OVERRIDE CLEARANCE
        self.phase_name = "TRANSITION_TO_GUIDED"
        self.release_rc_overrides()
        time.sleep(0.3)

        ok_mode = self.set_mode("GUIDED", timeout_sim_s=5.0)
        if not ok_mode or self.custom_mode != 4:
            print("[ERROR] Failed to switch to Mode 4 (GUIDED)!")
            self.land_and_disarm()
            return False

        # Establish synchronous origin at hover
        self.origin_set = True
        self.origin_est_x = self.est_x
        self.origin_est_y = self.est_y
        self.origin_est_z = self.est_z
        self.origin_true_x = self.true_x
        self.origin_true_y = self.true_y
        self.origin_true_z = self.true_z
        self.origin_fc_boot_s = self.fc_boot_time_ms * 1e-3
        self.origin_gz_sim_s = self.gz_sim_time_s
        self.origin_host_s = time.time()
        self.ekf_int_vx_m = 0.0
        self.ekf_int_vy_m = 0.0
        self.gz_int_vx_m = 0.0
        self.gz_int_vy_m = 0.0
        target_z = self.est_z

        print(
            f"[ORIGIN ESTABLISHED] EstOrigin: ({self.origin_est_x:.3f}, {self.origin_est_y:.3f}, {self.origin_est_z:.3f}) | "
            f"TrueOrigin: ({self.origin_true_x:.3f}, {self.origin_true_y:.3f}, {self.origin_true_z:.3f}) | "
            f"FC Boot: {self.origin_fc_boot_s:.3f}s | GZ Sim: {self.origin_gz_sim_s:.3f}s"
        )

        # 4. HOVER_INITIAL (Governed by FC simulation time: 3.0s sim)
        self.phase_name = "HOVER_INITIAL"
        print(f"\n[PHASE] >>> HOVER_INITIAL (3.0s SIM TIME, holding origin)...")
        start_sim = self.fc_boot_time_ms * 1e-3
        while (self.fc_boot_time_ms * 1e-3 - start_sim) < 3.0:
            self.pump()
            if not self.check_safety_harness():
                print(f"\n[SAFETY ABORT] {self.safety_abort_reason}")
                self.phase_name = "SAFETY_ABORT"
                self.land_and_disarm()
                return False
            self.send_position_target(self.origin_est_x, self.origin_est_y, target_z)
            self.log_state()
            time.sleep(0.02)

        # 5. MOVE_FORWARD (+0.50m Target, Governed by FC simulation time: 6.0s sim)
        self.phase_name = "MOVE_FORWARD"
        fwd_target_x = self.origin_est_x + self.target_dist
        print(f"\n[PHASE] >>> MOVE_FORWARD (+{self.target_dist:.2f}m Target: X={fwd_target_x:.3f}, 6.0s SIM TIME)...")
        start_sim = self.fc_boot_time_ms * 1e-3
        all_targets_matched = True

        while (self.fc_boot_time_ms * 1e-3 - start_sim) < 6.0:
            self.pump()
            if not self.check_safety_harness():
                print(f"\n[SAFETY ABORT] {self.safety_abort_reason}")
                self.phase_name = "SAFETY_ABORT"
                self.land_and_disarm()
                return False

            self.send_position_target(fwd_target_x, self.origin_est_y, target_z)
            self.log_state()

            if not self.fc_target_match:
                all_targets_matched = False

            cur_rel_x = self.est_x - self.origin_est_x
            cur_true_rel_x = self.true_x - self.origin_true_x
            sim_elapsed = self.fc_boot_time_ms * 1e-3 - start_sim
            print(
                f"\r[MOVE_FORWARD] SimT: {sim_elapsed:.2f}/6.0s (RTF={self.fc_rtf:.2f}) | "
                f"FC_TargetX: {self.fc_target_x:.3f} (Match: {self.fc_target_match}) | "
                f"NavPitch: {self.nav_pitch:+.1f}° | EstX: {cur_rel_x:+.3f}m | TrueX: {cur_true_rel_x:+.3f}m",
                end="", flush=True
            )
            time.sleep(0.02)

        print(f"\n[MOVE_FORWARD COMPLETE] Target match consistent: {all_targets_matched}")

        # 6. HOVER_MID (3.0s SIM TIME)
        self.phase_name = "HOVER_MID"
        print(f"\n[PHASE] >>> HOVER_MID (3.0s SIM TIME)...")
        start_sim = self.fc_boot_time_ms * 1e-3
        while (self.fc_boot_time_ms * 1e-3 - start_sim) < 3.0:
            self.pump()
            if not self.check_safety_harness():
                print(f"\n[SAFETY ABORT] {self.safety_abort_reason}")
                self.phase_name = "SAFETY_ABORT"
                self.land_and_disarm()
                return False
            self.send_position_target(fwd_target_x, self.origin_est_y, target_z)
            self.log_state()
            time.sleep(0.02)

        # 7. MOVE_BACKWARD (Return to Origin, 6.0s SIM TIME)
        self.phase_name = "MOVE_BACKWARD"
        print(f"\n[PHASE] >>> MOVE_BACKWARD (Target Origin: X={self.origin_est_x:.3f}, 6.0s SIM TIME)...")
        start_sim = self.fc_boot_time_ms * 1e-3
        while (self.fc_boot_time_ms * 1e-3 - start_sim) < 6.0:
            self.pump()
            if not self.check_safety_harness():
                print(f"\n[SAFETY ABORT] {self.safety_abort_reason}")
                self.phase_name = "SAFETY_ABORT"
                self.land_and_disarm()
                return False
            self.send_position_target(self.origin_est_x, self.origin_est_y, target_z)
            self.log_state()
            cur_rel_x = self.est_x - self.origin_est_x
            cur_true_rel_x = self.true_x - self.origin_true_x
            sim_elapsed = self.fc_boot_time_ms * 1e-3 - start_sim
            print(
                f"\r[MOVE_BACKWARD] SimT: {sim_elapsed:.2f}/6.0s | FC_TargetX: {self.fc_target_x:.3f} | "
                f"NavPitch: {self.nav_pitch:+.1f}° | EstX: {cur_rel_x:+.3f}m | TrueX: {cur_true_rel_x:+.3f}m",
                end="", flush=True
            )
            time.sleep(0.02)

        # 8. HOVER_FINAL (3.0s SIM TIME)
        self.phase_name = "HOVER_FINAL"
        print(f"\n[PHASE] >>> HOVER_FINAL (3.0s SIM TIME)...")
        start_sim = self.fc_boot_time_ms * 1e-3
        while (self.fc_boot_time_ms * 1e-3 - start_sim) < 3.0:
            self.pump()
            if not self.check_safety_harness():
                print(f"\n[SAFETY ABORT] {self.safety_abort_reason}")
                self.phase_name = "SAFETY_ABORT"
                self.land_and_disarm()
                return False
            self.send_position_target(self.origin_est_x, self.origin_est_y, target_z)
            self.log_state()
            time.sleep(0.02)

        # 9. CONTROLLED_DESCENT & Touchdown Disarm
        ok_land = self.land_and_disarm(timeout_sim_s=15.0)

        self.csv_file.close()
        print(f"\n[DONE] Time-synchronized diagnostic run finished! CSV saved to: {self.csv_path}")

        return {
            "csv_path": self.csv_path,
            "all_targets_matched": all_targets_matched,
            "safety_abort": self.safety_abort_triggered,
            "ok_land": ok_land,
        }


if __name__ == "__main__":
    diag = TimeSynchronizedGuidedDiagnostics()
    res = diag.run()
    sys.exit(0 if res and res["ok_land"] and not res["safety_abort"] else 1)
