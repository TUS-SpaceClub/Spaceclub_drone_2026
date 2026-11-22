#!/usr/bin/env python3
"""
diagnose_guided_command_acceptance.py — Disentangle Command Acceptance vs Physical Response
Tokyo University of Science Space Club Drone Team

Verifies:
1. Genuine FC HEARTBEAT: Confirms armed=True and custom_mode=4 (GUIDED) filtered by sysid/compid.
2. Actual transmitted SET_POSITION_TARGET_LOCAL_NED content (time_boot_ms, frame, type_mask, xyz).
3. FC returned POSITION_TARGET_LOCAL_NED (verifies if FC internal target updated to 50cm).
4. FC NAV_CONTROLLER_OUTPUT (nav_roll, nav_pitch, nav_bearing, wp_dist, alt_error).
5. FC STATUSTEXT messages.
6. EKF LOCAL_POSITION_NED (est_x, est_y, est_z, est_vx, est_vy, est_vz).
7. RC_CHANNELS and active RC overrides (ensures RC override does not inhibit position control).
8. Common NED transformed Gazebo Ground Truth (true_x, true_y, true_z, true_vx, true_vy, true_vz).

Saves to timestamped CSV in logs/ directory.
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


class GuidedAcceptanceDiagnostics:
    def __init__(self, endpoint="tcp:127.0.0.1:5762", target_dist=0.50):
        self.endpoint = endpoint
        self.target_dist = target_dist
        self.master = None
        self.target_system = 1
        self.target_component = 1

        # FC Telemetry States
        self.is_armed = False
        self.custom_mode = -1
        self.mode_str = "UNK"
        self.last_heartbeat_time = 0.0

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
        self.last_pos_time = 0.0

        # Sensors
        self.lidar_cm = 4.0
        self.flow_quality = 0
        self.ekf_flags = 0
        self.last_lidar_time = 0.0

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

        # FC Internal Target (POSITION_TARGET_LOCAL_NED returned by FC)
        self.fc_target_x = float('nan')
        self.fc_target_y = float('nan')
        self.fc_target_z = float('nan')
        self.fc_target_vx = float('nan')
        self.fc_target_vy = float('nan')
        self.fc_target_vz = float('nan')
        self.fc_type_mask = 0
        self.last_fc_target_time = 0.0
        self.fc_target_received_count = 0

        # Nav Controller Output (NAV_CONTROLLER_OUTPUT returned by FC)
        self.nav_roll = 0.0
        self.nav_pitch = 0.0
        self.nav_bearing = 0.0
        self.target_bearing = 0.0
        self.wp_dist = 0.0
        self.alt_error = 0.0
        self.last_nav_time = 0.0

        # STATUSTEXT messages
        self.latest_statustext = ""
        self.statustext_log = []

        # Ground Truth from Gazebo
        self.true_valid = 0
        self.true_age_s = float('nan')
        self.true_time = 0.0
        self.true_x = 0.0
        self.true_y = 0.0
        self.true_z = 0.0
        self.true_vx = 0.0
        self.true_vy = 0.0
        self.true_vz = 0.0
        self.true_roll = 0.0
        self.true_pitch = 0.0
        self.true_yaw = 0.0
        self.prev_true_p = None
        self.prev_true_t = None
        self.gz_pose_count = 0

        # Experiment metadata
        self.phase_name = "STANDBY"
        self.phase_start_time = time.time()
        self.origin_x = None
        self.origin_y = None
        self.origin_z = None
        self.true_origin_x = None
        self.true_origin_y = None
        self.true_origin_z = None

        # Setup Timestamped CSV
        now_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = os.path.join(LOG_DIR, f"diagnostics_guided_acceptance_{now_str}.csv")
        self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time_s", "Phase", "Armed", "Custom_Mode", "Mode_Str",
            "Cmd_Target_X", "Cmd_Target_Y", "Cmd_Target_Z", "Cmd_Frame", "Cmd_Type_Mask",
            "FC_Target_X", "FC_Target_Y", "FC_Target_Z", "FC_Target_Vx", "FC_Target_Vy", "FC_Target_Vz", "FC_Type_Mask",
            "Nav_Roll_deg", "Nav_Pitch_deg", "Nav_Bearing_deg", "Target_Bearing_deg", "WP_Dist_m", "Alt_Error_m",
            "Est_RelX_m", "Est_RelY_m", "Est_RelZ_m", "Est_Vx_mps", "Est_Vy_mps", "Est_Vz_mps",
            "Est_Roll_deg", "Est_Pitch_deg", "Est_Yaw_deg",
            "True_Valid", "True_Age_s",
            "True_RelX_m", "True_RelY_m", "True_RelZ_m", "True_Vx_mps", "True_Vy_mps", "True_Vz_mps",
            "True_Roll_deg", "True_Pitch_deg", "True_Yaw_deg",
            "RC_Chan1", "RC_Chan2", "RC_Chan3", "RC_Chan4", "RC_Override_Active",
            "Flow_Qual", "Lidar_Dist_cm", "StatusText"
        ])

        self._setup_gz_transport()

    def _setup_gz_transport(self):
        try:
            import gz.transport13 as gz_transport
            from gz.msgs10 import pose_v_pb2

            self.gz_node = gz_transport.Node()
            topic = "/world/ntm_indoor_world/dynamic_pose/info"

            def cb(msg: pose_v_pb2.Pose_V):
                now = time.time()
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

                        if self.prev_true_p is not None and self.prev_true_t is not None:
                            dt = now - self.prev_true_t
                            if 0.001 < dt < 0.2:
                                vx = (ned_x - self.prev_true_p[0]) / dt
                                vy = (ned_y - self.prev_true_p[1]) / dt
                                vz = (ned_z - self.prev_true_p[2]) / dt
                                alpha = 0.35
                                self.true_vx = (1.0 - alpha) * self.true_vx + alpha * vx
                                self.true_vy = (1.0 - alpha) * self.true_vy + alpha * vy
                                self.true_vz = (1.0 - alpha) * self.true_vz + alpha * vz

                        self.prev_true_p = (ned_x, ned_y, ned_z)
                        self.prev_true_t = now
                        self.true_time = now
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
            except Exception as e:
                pass

        if not self.master:
            raise ConnectionError("Failed to connect to SITL!")

        # Request high-frequency data streams
        self.master.mav.request_data_stream_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1
        )
        # Message intervals (microseconds):
        # 0: HEARTBEAT (50ms)
        # 30: ATTITUDE (50ms)
        # 32: LOCAL_POSITION_NED (50ms)
        # 62: NAV_CONTROLLER_OUTPUT (50ms)
        # 65: RC_CHANNELS (50ms)
        # 85: POSITION_TARGET_LOCAL_NED (50ms)
        # 132: DISTANCE_SENSOR (50ms)
        for msg_id in [0, 30, 32, 62, 65, 85, 132]:
            self.master.mav.command_long_send(
                self.target_system, self.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, 50000, 0, 0, 0, 0, 0
            )

    def pump(self):
        now = time.time()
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
                self.last_heartbeat_time = now

            elif mtype == "LOCAL_POSITION_NED":
                self.est_x = msg.x
                self.est_y = msg.y
                self.est_z = msg.z
                self.est_vx = msg.vx
                self.est_vy = msg.vy
                self.est_vz = msg.vz
                self.last_pos_time = now

            elif mtype == "ATTITUDE":
                self.est_roll = math.degrees(msg.roll)
                self.est_pitch = math.degrees(msg.pitch)
                self.est_yaw = math.degrees(msg.yaw)

            elif mtype == "POSITION_TARGET_LOCAL_NED":
                self.fc_target_x = msg.x
                self.fc_target_y = msg.y
                self.fc_target_z = msg.z
                self.fc_target_vx = msg.vx
                self.fc_target_vy = msg.vy
                self.fc_target_vz = msg.vz
                self.fc_type_mask = msg.type_mask
                self.last_fc_target_time = now
                self.fc_target_received_count += 1

            elif mtype == "NAV_CONTROLLER_OUTPUT":
                self.nav_roll = msg.nav_roll
                self.nav_pitch = msg.nav_pitch
                self.nav_bearing = msg.nav_bearing
                self.target_bearing = msg.target_bearing
                self.wp_dist = msg.wp_dist
                self.alt_error = msg.alt_error
                self.last_nav_time = now

            elif mtype == "STATUSTEXT":
                text = msg.text
                self.latest_statustext = text
                self.statustext_log.append(f"[{now:.2f}] {text}")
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
                    self.last_lidar_time = now

            elif mtype == "OPTICAL_FLOW":
                self.flow_quality = msg.quality

            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_flags = msg.flags

        # Update true validity and age
        if self.true_time > 0:
            self.true_age_s = now - self.true_time
            self.true_valid = 1 if self.true_age_s <= 0.35 else 0
        else:
            self.true_age_s = float('nan')
            self.true_valid = 0

    def log_state(self):
        now = time.time()
        rx = (self.est_x - self.origin_x) if self.origin_x is not None else 0.0
        ry = (self.est_y - self.origin_y) if self.origin_y is not None else 0.0
        rz = (self.est_z - self.origin_z) if self.origin_z is not None else 0.0

        if self.true_origin_x is not None and self.true_valid:
            trx = self.true_x - self.true_origin_x
            try_ = self.true_y - self.true_origin_y
            trz = self.true_z - self.true_origin_z
        else:
            trx, try_, trz = float('nan'), float('nan'), float('nan')

        self.csv_writer.writerow([
            f"{now:.3f}", self.phase_name, 1 if self.is_armed else 0, self.custom_mode, self.mode_str,
            f"{self.cmd_x:.4f}", f"{self.cmd_y:.4f}", f"{self.cmd_z:.4f}", self.cmd_frame, self.cmd_type_mask,
            f"{self.fc_target_x:.4f}", f"{self.fc_target_y:.4f}", f"{self.fc_target_z:.4f}",
            f"{self.fc_target_vx:.4f}", f"{self.fc_target_vy:.4f}", f"{self.fc_target_vz:.4f}", self.fc_type_mask,
            f"{self.nav_roll:.2f}", f"{self.nav_pitch:.2f}", f"{self.nav_bearing:.1f}", f"{self.target_bearing:.1f}",
            f"{self.wp_dist:.3f}", f"{self.alt_error:.3f}",
            f"{rx:.4f}", f"{ry:.4f}", f"{rz:.4f}", f"{self.est_vx:.4f}", f"{self.est_vy:.4f}", f"{self.est_vz:.4f}",
            f"{self.est_roll:.2f}", f"{self.est_pitch:.2f}", f"{self.est_yaw:.2f}",
            self.true_valid, f"{self.true_age_s:.3f}",
            f"{trx:.4f}", f"{try_:.4f}", f"{trz:.4f}", f"{self.true_vx:.4f}", f"{self.true_vy:.4f}", f"{self.true_vz:.4f}",
            f"{self.true_roll:.2f}", f"{self.true_pitch:.2f}", f"{self.true_yaw:.2f}",
            self.rc_chan1, self.rc_chan2, self.rc_chan3, self.rc_chan4, self.rc_override_active,
            self.flow_quality, f"{self.lidar_cm:.1f}", self.latest_statustext
        ])
        self.csv_file.flush()

    def set_mode(self, mode_name, timeout=5.0):
        mode_map = {"STABILIZE": 0, "ALT_HOLD": 2, "GUIDED": 4, "LOITER": 5, "LAND": 9}
        target_custom = mode_map.get(mode_name, 0)
        print(f"[MODE REQUEST] Switching to {mode_name} (Mode {target_custom})...")

        start = time.time()
        while time.time() - start < timeout:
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
            time.sleep(0.1)
        return False

    def send_position_target(self, x, y, z, coordinate_frame=mavutil.mavlink.MAV_FRAME_LOCAL_NED):
        # Type mask 3576: Use Pos only (ignore vel, acc, yaw, yaw_rate)
        type_mask = 0b0000110111111000
        time_boot_ms = int((time.time() - self.phase_start_time) * 1000) & 0xFFFFFFFF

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

    def land_and_disarm(self, timeout=15.0):
        print("\n[LANDING] Commanding LAND mode and executing verified touchdown disarm...")
        self.phase_name = "CONTROLLED_DESCENT"
        self.release_rc_overrides()
        self.set_mode("LAND")

        consecutive_touchdown = 0
        last_eval_time = 0.0
        start = time.time()

        while time.time() - start < timeout:
            self.pump()
            now = time.time()
            self.log_state()

            if not self.is_armed:
                print("\n[LANDING] Confirmed DISARMED on ground!")
                self.phase_name = "TOUCHDOWN_DISARM"
                self.log_state()
                return True

            is_new = (self.last_lidar_time > last_eval_time)
            lidar_fresh = (0.0 <= now - self.last_lidar_time < 0.50) if self.last_lidar_time > 0 else False
            pos_fresh = (0.0 <= now - self.last_pos_time < 0.50) if self.last_pos_time > 0 else False
            lidar_m = self.lidar_cm / 100.0
            ekf_alt = -self.est_z

            lidar_touch = (0.01 <= lidar_m <= 0.070)
            ekf_touch = (ekf_alt <= 0.085)

            if is_new:
                last_eval_time = self.last_lidar_time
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
                time.sleep(0.1)

            time.sleep(0.02)

        return not self.is_armed

    def run(self):
        self.connect()

        print("[PREFLIGHT] Waiting for convergence...")
        start = time.time()
        while time.time() - start < 35.0:
            self.pump()
            print(
                f"\r[PREFLIGHT] FlowQ: {self.flow_quality}/30 | LiDAR: {self.lidar_cm:.0f}cm | "
                f"EKF: {self.ekf_flags} | GZ Poses: {self.gz_pose_count}",
                end="", flush=True
            )
            gz_ok = (self.gz_pose_count > 5) if (hasattr(self, "gz_node") and self.gz_node is not None) else True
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
            time.sleep(0.1)

        t_standby = time.time()
        while time.time() - t_standby < 2.0:
            self.pump()
            self.log_state()
            time.sleep(0.02)

        self.origin_x = self.est_x
        self.origin_y = self.est_y
        self.origin_z = self.est_z
        self.true_origin_x = self.true_x
        self.true_origin_y = self.true_y
        self.true_origin_z = self.true_z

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

        ok_mode = self.set_mode("GUIDED", timeout=5.0)
        if not ok_mode or self.custom_mode != 4:
            print("[ERROR] Failed to switch to Mode 4 (GUIDED)!")
            self.land_and_disarm()
            return False

        # Baseline hover altitude target
        target_z = self.est_z

        # 4. HOVER_INITIAL (3.0s)
        self.phase_name = "HOVER_INITIAL"
        print(f"\n[PHASE] >>> HOVER_INITIAL (3.0s, holding origin: X={self.origin_x:.3f}, Y={self.origin_y:.3f})...")
        t_hov = time.time()
        while time.time() - t_hov < 3.0:
            self.pump()
            self.send_position_target(self.origin_x, self.origin_y, target_z)
            self.log_state()
            time.sleep(0.02)

        # 5. MOVE_FORWARD (+0.50m) & COMMAND ACCEPTANCE AUDIT
        self.phase_name = "MOVE_FORWARD"
        fwd_target_x = self.origin_x + self.target_dist
        print(f"\n[PHASE] >>> MOVE_FORWARD (+{self.target_dist:.2f}m Target: X={fwd_target_x:.3f})...")
        print("  Auditing: Sent Command vs FC Returned Target vs Nav Controller Output")

        fc_target_accepted = False
        target_acc_diff = float('nan')
        t_fwd = time.time()

        while time.time() - t_fwd < 6.0:
            self.pump()
            self.send_position_target(fwd_target_x, self.origin_y, target_z)
            self.log_state()

            # Check if FC internal target matches our commanded forward target
            if not math.isnan(self.fc_target_x):
                diff = abs(self.fc_target_x - fwd_target_x)
                if diff < 0.05:  # Within 5cm of target
                    fc_target_accepted = True
                    target_acc_diff = diff

            cur_rel_x = self.est_x - self.origin_x
            cur_true_rel_x = (self.true_x - self.true_origin_x) if self.true_origin_x is not None else 0.0
            print(
                f"\r[MOVE_FORWARD] CmdX: {fwd_target_x:.3f} | FC_TargetX: {self.fc_target_x:.3f} (Accepted: {fc_target_accepted}) | "
                f"WP_Dist: {self.wp_dist:.3f}m | NavPitch: {self.nav_pitch:+.1f}° | "
                f"EstX: {cur_rel_x:+.3f}m | TrueX: {cur_true_rel_x:+.3f}m",
                end="", flush=True
            )
            time.sleep(0.02)

        print(f"\n[MOVE_FORWARD COMPLETE] Acceptance result: {fc_target_accepted} (diff={target_acc_diff:.4f}m)")

        # 6. HOVER_MID (3.0s)
        self.phase_name = "HOVER_MID"
        print(f"\n[PHASE] >>> HOVER_MID (3.0s)...")
        t_mid = time.time()
        while time.time() - t_mid < 3.0:
            self.pump()
            self.send_position_target(fwd_target_x, self.origin_y, target_z)
            self.log_state()
            time.sleep(0.02)

        # 7. MOVE_BACKWARD (Return to Origin)
        self.phase_name = "MOVE_BACKWARD"
        print(f"\n[PHASE] >>> MOVE_BACKWARD (Target Origin: X={self.origin_x:.3f})...")
        t_back = time.time()
        while time.time() - t_back < 6.0:
            self.pump()
            self.send_position_target(self.origin_x, self.origin_y, target_z)
            self.log_state()
            cur_rel_x = self.est_x - self.origin_x
            cur_true_rel_x = (self.true_x - self.true_origin_x) if self.true_origin_x is not None else 0.0
            print(
                f"\r[MOVE_BACKWARD] CmdX: {self.origin_x:.3f} | FC_TargetX: {self.fc_target_x:.3f} | "
                f"WP_Dist: {self.wp_dist:.3f}m | EstX: {cur_rel_x:+.3f}m | TrueX: {cur_true_rel_x:+.3f}m",
                end="", flush=True
            )
            time.sleep(0.02)

        # 8. HOVER_FINAL (3.0s)
        self.phase_name = "HOVER_FINAL"
        print(f"\n[PHASE] >>> HOVER_FINAL (3.0s)...")
        t_final = time.time()
        while time.time() - t_final < 3.0:
            self.pump()
            self.send_position_target(self.origin_x, self.origin_y, target_z)
            self.log_state()
            time.sleep(0.02)

        # 9. CONTROLLED_DESCENT & Touchdown Disarm
        ok_land = self.land_and_disarm(timeout=15.0)

        self.csv_file.close()
        print(f"\n[DONE] Diagnostic run finished! CSV saved to: {self.csv_path}")

        return {
            "csv_path": self.csv_path,
            "fc_target_accepted": fc_target_accepted,
            "target_acc_diff": target_acc_diff,
            "ok_land": ok_land,
        }


if __name__ == "__main__":
    diag = GuidedAcceptanceDiagnostics()
    res = diag.run()
    sys.exit(0 if res and res["ok_land"] else 1)
