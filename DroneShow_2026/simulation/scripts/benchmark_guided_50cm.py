#!/usr/bin/env python3
"""
benchmark_guided_50cm.py — Control Benchmark: 50cm Traverse & Return via ArduPilot GUIDED Mode
Tokyo University of Science Space Club Drone Team

This script serves as a CONTROL BENCHMARK (対照試験) to evaluate how ArduPilot performs
a 50cm forward traverse, hover, return to origin, and landing when driven by GUIDED
position target setpoints (LOCAL_POSITION_NED).

NOTE: This is NOT the XIAO RC override firmware. It is an upper-bound benchmark
to contrast with the XIAO companion controller.
"""

import argparse
import math
import os
import sys
import time
import csv
from pymavlink import mavutil

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
LOG_DIR = os.path.join(SIM_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)


class Guided50cmBenchmark:
    def __init__(self, endpoint="tcp:127.0.0.1:5762", target_dist=0.50):
        self.endpoint = endpoint
        self.target_dist = target_dist
        self.master = None
        self.target_system = 1
        self.target_component = 1

        self.is_armed = False
        self.custom_mode = 0
        self.current_mode_str = "STB"

        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.yaw_deg = 0.0
        self.distance_cm = 4
        self.flow_quality = 0
        self.ekf_flags = 0
        self.last_lidar_time = time.time()

        self.origin_x = None
        self.origin_y = None
        self.phase_name = "STANDBY"
        self.phase_start_time = time.time()

        self.csv_path = os.path.join(LOG_DIR, "benchmark_guided_50cm_telemetry.csv")
        self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time", "Armed", "Mode", "Rel_X_m", "Rel_Y_m",
            "Alt_m", "Yaw_deg", "Roll_deg", "Pitch_deg",
            "FlowQual", "Failsafe", "Pattern", "Override"
        ])

    def connect(self):
        for ep in [self.endpoint, "tcp:127.0.0.1:5762", "udpin:127.0.0.1:14550", "tcp:127.0.0.1:5760"]:
            print(f"[CONNECT] Attempting {ep}...")
            try:
                conn = mavutil.mavlink_connection(ep, source_system=255, source_component=196)
                hb = conn.wait_heartbeat(timeout=3.0)
                if hb and hb.get_srcSystem() == 1:
                    self.master = conn
                    self.target_system = hb.get_srcSystem()
                    self.target_component = hb.get_srcComponent()
                    print(f"[CONNECT] Connected to System {self.target_system} on {ep}")
                    break
            except Exception as e:
                pass
        if not self.master:
            raise ConnectionError("Failed to connect to SITL!")

        self.master.mav.request_data_stream_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
        )
        for msg_id in [30, 32, 100, 132]:
            self.master.mav.command_long_send(
                self.target_system, self.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, 100000, 0, 0, 0, 0, 0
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

    def send_position_target(self, x, y, z):
        # Type mask 3576: pos only, ignore vel, accel, yaw
        self.master.mav.set_position_target_local_ned_send(
            0, self.target_system, self.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000110111111000,
            x, y, z,
            0, 0, 0,
            0, 0, 0,
            0, 0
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
            elif mtype == "LOCAL_POSITION_NED":
                self.x = msg.x
                self.y = msg.y
                self.z = msg.z
            elif mtype == "ATTITUDE":
                self.roll_deg = math.degrees(msg.roll)
                self.pitch_deg = math.degrees(msg.pitch)
                self.yaw_deg = math.degrees(msg.yaw)
            elif mtype == "DISTANCE_SENSOR":
                self.distance_cm = int(msg.current_distance)
                self.last_lidar_time = time.time()
            elif mtype == "OPTICAL_FLOW":
                self.flow_quality = msg.quality
            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_flags = msg.flags

    def log_telemetry(self, now):
        rx = (self.x - self.origin_x) if self.origin_x is not None else 0.0
        ry = (self.y - self.origin_y) if self.origin_y is not None else 0.0
        alt = self.distance_cm / 100.0 if self.distance_cm > 0 else -self.z
        self.csv_writer.writerow([
            f"{now:.3f}", "1" if self.is_armed else "0", self.current_mode_str,
            f"{rx:.3f}", f"{ry:.3f}", f"{alt:.3f}",
            f"{self.yaw_deg:.1f}", f"{self.roll_deg:.1f}", f"{self.pitch_deg:.1f}",
            str(self.flow_quality), "0", f"Step1:{self.phase_name}", "0"
        ])
        self.csv_file.flush()

    def run_benchmark(self):
        print("Waiting for EKF preflight...")
        start_wait = time.time()
        while time.time() - start_wait < 30.0:
            now = time.time()
            self.pump()
            if now - start_wait > 1.5:
                self.set_ekf_origin()
            if self.flow_quality >= 30 and 1 <= self.distance_cm <= 35 and (self.ekf_flags & 2):
                break
            time.sleep(0.05)

        # 1. STANDBY_GROUND
        self.phase_name = "STANDBY_GROUND"
        self.phase_start_time = time.time()
        self.send_mode(2, "ALT_HOLD")
        time.sleep(0.4)
        self.master.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1.0, 21196.0, 0, 0, 0, 0, 0
        )
        arm_start = time.time()
        while time.time() - arm_start < 5.0:
            self.pump()
            if self.is_armed:
                break
            time.sleep(0.2)

        last_log = time.time()
        while time.time() - self.phase_start_time < 2.0:
            now = time.time()
            self.pump()
            if now - last_log >= 0.10:
                self.log_telemetry(now)
                last_log = now
            time.sleep(0.02)

        self.origin_x = self.x
        self.origin_y = self.y

        # 2. TAKEOFF_CLIMB (AltHold)
        self.phase_name = "TAKEOFF_CLIMB"
        self.phase_start_time = time.time()
        last_thr = 0
        while time.time() - self.phase_start_time < 12.0:
            now = time.time()
            self.pump()
            if now - last_thr >= 0.05:
                self.master.mav.rc_channels_override_send(
                    self.target_system, self.target_component,
                    65535, 65535, 1650, 65535, 65535, 65535, 65535, 65535
                )
                last_thr = now
            if now - last_log >= 0.10:
                self.log_telemetry(now)
                last_log = now
            if self.distance_cm >= 65:
                # Level throttle & switch to GUIDED
                self.master.mav.rc_channels_override_send(
                    self.target_system, self.target_component,
                    0, 0, 0, 0, 0, 0, 0, 0
                )
                self.send_mode(4, "GUIDED")
                break
            time.sleep(0.01)

        target_z = self.z  # Hold altitude

        # 3. HOVER_INITIAL (3.0s)
        self.phase_name = "HOVER_INITIAL"
        self.phase_start_time = time.time()
        last_sp = 0
        while time.time() - self.phase_start_time < 3.0:
            now = time.time()
            self.pump()
            if now - last_sp >= 0.10:
                self.send_position_target(self.origin_x, self.origin_y, target_z)
                last_sp = now
            if now - last_log >= 0.10:
                self.log_telemetry(now)
                last_log = now
            time.sleep(0.01)

        # 4. MOVE_FORWARD (+0.50m)
        self.phase_name = "MOVE_FORWARD"
        self.phase_start_time = time.time()
        fwd_x = self.origin_x + self.target_dist
        while time.time() - self.phase_start_time < 4.0:
            now = time.time()
            self.pump()
            if now - last_sp >= 0.10:
                self.send_position_target(fwd_x, self.origin_y, target_z)
                last_sp = now
            if now - last_log >= 0.10:
                self.log_telemetry(now)
                last_log = now
            time.sleep(0.01)

        # 5. HOVER_MID (3.0s)
        self.phase_name = "HOVER_MID"
        self.phase_start_time = time.time()
        while time.time() - self.phase_start_time < 3.0:
            now = time.time()
            self.pump()
            if now - last_sp >= 0.10:
                self.send_position_target(fwd_x, self.origin_y, target_z)
                last_sp = now
            if now - last_log >= 0.10:
                self.log_telemetry(now)
                last_log = now
            time.sleep(0.01)

        # 6. MOVE_BACKWARD (Return to origin)
        self.phase_name = "MOVE_BACKWARD"
        self.phase_start_time = time.time()
        while time.time() - self.phase_start_time < 4.0:
            now = time.time()
            self.pump()
            if now - last_sp >= 0.10:
                self.send_position_target(self.origin_x, self.origin_y, target_z)
                last_sp = now
            if now - last_log >= 0.10:
                self.log_telemetry(now)
                last_log = now
            time.sleep(0.01)

        # 7. HOVER_FINAL (3.0s)
        self.phase_name = "HOVER_FINAL"
        self.phase_start_time = time.time()
        while time.time() - self.phase_start_time < 3.0:
            now = time.time()
            self.pump()
            if now - last_sp >= 0.10:
                self.send_position_target(self.origin_x, self.origin_y, target_z)
                last_sp = now
            if now - last_log >= 0.10:
                self.log_telemetry(now)
                last_log = now
            time.sleep(0.01)

        # 8. CONTROLLED_DESCENT & Safe Disarm
        self.phase_name = "CONTROLLED_DESCENT"
        self.phase_start_time = time.time()
        self.send_mode(9, "LAND")
        consec_touch = 0
        last_eval_lidar_time = 0.0
        while time.time() - self.phase_start_time < 15.0:
            now = time.time()
            self.pump()
            if now - last_log >= 0.10:
                self.log_telemetry(now)
                last_log = now

            is_new = (self.last_lidar_time > last_eval_lidar_time)
            if is_new:
                last_eval_lidar_time = self.last_lidar_time
                lidar_fresh = (0.0 <= now - self.last_lidar_time < 0.50)
                lidar_touch = (1 <= self.distance_cm <= 7)
                if lidar_fresh and lidar_touch:
                    consec_touch += 1
                else:
                    consec_touch = 0

            if consec_touch >= 2 or not self.is_armed:
                print(f"[TOUCHDOWN] Verified touchdown across >=2 distinct frames at {self.distance_cm}cm. Disarming...")
                self.master.mav.command_long_send(
                    self.target_system, self.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    0.0, 21196.0, 0, 0, 0, 0, 0
                )
                self.phase_name = "TOUCHDOWN_DISARM"
                break
            time.sleep(0.02)

        for _ in range(8):
            now = time.time()
            self.pump()
            self.log_telemetry(now)
            time.sleep(0.05)

        self.csv_file.close()
        print(f"[BENCHMARK COMPLETE] Telemetry: {self.csv_path}")
        return self.csv_path


if __name__ == "__main__":
    bm = Guided50cmBenchmark()
    try:
        bm.connect()
        bm.run_benchmark()
    except Exception as e:
        print(f"[ERROR] {e}")
        if bm.csv_file:
            bm.csv_file.close()
        sys.exit(1)
