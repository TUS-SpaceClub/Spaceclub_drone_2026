#!/usr/bin/env python3
"""
xiao_step1_sitl_bridge.py — Faithful Bridge executing XIAO_Step1_Move_Test.ino on ArduPilot SITL
Tokyo University of Science Space Club Drone Team

Supports both:
1. 'timed' mode: Fixed PWM and duration (mirrors original firmware open-loop concept)
2. 'closed_loop' mode: Position feedback from LOCAL_POSITION_NED (optical flow) with brake cutoff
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
LOG_DIR = os.path.join(SIM_DIR, "logs", "step1_sitl")
os.makedirs(LOG_DIR, exist_ok=True)


class XiaoStep1Bridge:
    def __init__(self, endpoint="tcp:127.0.0.1:5762",
                 control_mode="timed",
                 pitch_fwd_pwm=1460, time_fwd_sec=1.5,
                 pitch_back_pwm=1540, time_back_sec=1.5,
                 target_dist_m=0.50,
                 log_suffix="",
                 test_abort_type=None, test_abort_time=0.0):
        self.endpoint = endpoint
        self.control_mode = control_mode  # 'timed' or 'closed_loop'
        self.target_dist_m = target_dist_m
        self.log_suffix = log_suffix
        self.test_abort_type = test_abort_type
        self.test_abort_time = test_abort_time
        self.test_abort_triggered = False

        self.master = None
        self.target_system = 1
        self.target_component = 1

        # States matching XIAO_Step1_Move_Test.ino
        self.state_name = "STANDBY_GROUND"
        self.state_started_time = time.time()
        self.mission_start_time = None
        self.is_armed = False
        self.custom_mode = 0  # 0: STB, 2: ALT, 5: LOI, 9: LND
        self.current_mode_str = "STB"

        # Telemetry
        self.local_x = 0.0
        self.local_y = 0.0
        self.local_z = 0.0
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.yaw_deg = 0.0
        self.flow_quality = 0
        self.distance_cm = 4
        self.ekf_flags = 0
        self.rc_override_active = 0
        self.failsafe = 0
        self.last_lidar_time = time.time()
        self.consecutive_touchdown_samples = 0

        # Parameters
        self.TARGET_HOVER_ALT_CM = 60
        self.TAKEOFF_THROTTLE_PWM = 1650
        self.INITIAL_HOVER_SEC = 5.0
        self.MID_HOVER_SEC = 3.0
        self.FINAL_HOVER_SEC = 3.0
        self.TOUCHDOWN_ALT_CM = 6

        # Move Parameters
        self.PITCH_FORWARD_PWM = pitch_fwd_pwm
        self.MOVE_FORWARD_SEC = time_fwd_sec
        self.PITCH_BACKWARD_PWM = pitch_back_pwm
        self.MOVE_BACKWARD_SEC = time_back_sec

        # Origin reference
        self.origin_x = None
        self.origin_y = None

        # CSV Logging
        if log_suffix:
            csv_filename = f"step1_sitl_telemetry_{log_suffix}.csv"
        else:
            csv_filename = "step1_sitl_telemetry.csv"
        self.csv_path = os.path.join(LOG_DIR, csv_filename)
        self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time", "Armed", "Mode", "Rel_X_m", "Rel_Y_m",
            "Alt_m", "Yaw_deg", "Roll_deg", "Pitch_deg",
            "FlowQual", "Failsafe", "Pattern", "Override"
        ])

    def connect(self):
        endpoints_to_try = [self.endpoint, "tcp:127.0.0.1:5762", "udpin:127.0.0.1:14550", "tcp:127.0.0.1:5760"]
        endpoints_to_try = list(dict.fromkeys(endpoints_to_try))

        for ep in endpoints_to_try:
            print(f"[XIAO BRIDGE] Attempting connection to MAVLink endpoint: {ep}...")
            try:
                conn = mavutil.mavlink_connection(ep, source_system=255, source_component=196)
                hb = conn.wait_heartbeat(timeout=4.0)
                if hb and hb.get_srcSystem() == 1:
                    self.master = conn
                    self.target_system = hb.get_srcSystem()
                    self.target_component = hb.get_srcComponent()
                    print(f"[XIAO BRIDGE] Connected! Target Sys={self.target_system}, Comp={self.target_component} on {ep}")
                    break
            except Exception as e:
                print(f"[XIAO BRIDGE] Connection attempt to {ep} failed: {e}")

        if not self.master:
            raise ConnectionError("Failed to establish MAVLink connection to any SITL endpoint!")

        self.master.mav.request_data_stream_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
        )

        for msg_id in [100, 132]:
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

    def change_state(self, new_state):
        self.state_name = new_state
        self.state_started_time = time.time()
        rx = (self.local_x - self.origin_x) if self.origin_x is not None else 0.0
        ry = (self.local_y - self.origin_y) if self.origin_y is not None else 0.0
        print(f"\n[STATE CHANGE] -> Step1:{new_state} (LiDAR: {self.distance_cm}cm, RelX: {rx:+.3f}m, RelY: {ry:+.3f}m)")

    def send_mode(self, mode_num, label):
        print(f"[MODE REQUEST] {label} ({mode_num})")
        self.master.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            float(mode_num), 0, 0, 0, 0, 0
        )

    def send_rc_override(self, roll=65535, pitch=65535, thr=65535, yaw=65535):
        self.rc_override_active = 1 if (pitch != 65535 or thr != 65535 or roll != 65535) else 0
        self.master.mav.rc_channels_override_send(
            self.target_system, self.target_component,
            roll, pitch, thr, yaw,
            65535, 65535, 65535, 65535
        )

    def release_rc_override(self):
        self.rc_override_active = 0
        self.master.mav.rc_channels_override_send(
            self.target_system, self.target_component,
            0, 0, 0, 0, 0, 0, 0, 0
        )

    def send_disarm(self):
        print("[SAFETY] Disarming motors...")
        self.master.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            0.0, 21196.0, 0, 0, 0, 0, 0
        )

    def send_arm(self):
        print("[PREFLIGHT] Sending ARM command...")
        self.master.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1.0, 21196.0, 0, 0, 0, 0, 0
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
                self.failsafe = 1 if msg.system_status >= mavutil.mavlink.MAV_STATE_CRITICAL else 0
            elif mtype == "LOCAL_POSITION_NED":
                self.local_x = msg.x
                self.local_y = msg.y
                self.local_z = msg.z
            elif mtype == "DISTANCE_SENSOR":
                self.distance_cm = int(msg.current_distance)
                self.last_lidar_time = time.time()
            elif mtype == "OPTICAL_FLOW":
                self.flow_quality = msg.quality
            elif mtype == "ATTITUDE":
                self.roll_deg = math.degrees(msg.roll)
                self.pitch_deg = math.degrees(msg.pitch)
                self.yaw_deg = math.degrees(msg.yaw)
            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_flags = msg.flags
            elif mtype == "STATUSTEXT":
                text = msg.text.strip()
                if "Arm" in text or "EKF" in text or "Disarm" in text or "Mode" in text:
                    print(f"[FC STATUSTEXT] {text}")

    def log_telemetry(self, now):
        pattern_str = f"Step1:{self.state_name}"
        rx = (self.local_x - self.origin_x) if self.origin_x is not None else 0.0
        ry = (self.local_y - self.origin_y) if self.origin_y is not None else 0.0
        alt_m = self.distance_cm / 100.0 if self.distance_cm > 0 else -self.local_z

        self.csv_writer.writerow([
            f"{now:.3f}",
            "1" if self.is_armed else "0",
            self.current_mode_str,
            f"{rx:.3f}",
            f"{ry:.3f}",
            f"{alt_m:.3f}",
            f"{self.yaw_deg:.1f}",
            f"{self.roll_deg:.1f}",
            f"{self.pitch_deg:.1f}",
            str(self.flow_quality),
            str(self.failsafe),
            pattern_str,
            str(self.rc_override_active)
        ])
        self.csv_file.flush()

    def wait_for_preflight(self, timeout=30.0):
        print("\n[PREFLIGHT] Waiting for sensors and EKF convergence...")
        start_wait = time.time()
        last_origin_time = 0

        while time.time() - start_wait < timeout:
            now = time.time()
            self.pump()

            flow_ready = self.flow_quality >= 30
            lidar_ready = 1 <= self.distance_cm <= 35
            ekf_ready = bool(self.ekf_flags & 2)

            if (now - last_origin_time) > 1.5:
                self.set_ekf_origin()
                last_origin_time = now

            if flow_ready and lidar_ready and ekf_ready and (now - start_wait >= 3.0):
                print(f"[PREFLIGHT] Converged! FlowQ: {self.flow_quality}, LiDAR: {self.distance_cm}cm, EKF: {self.ekf_flags}")
                return True

            time.sleep(0.05)

        print(f"[PREFLIGHT WARNING] Convergence timeout reached. Proceeding with FlowQ={self.flow_quality}, LiDAR={self.distance_cm}cm, EKF={self.ekf_flags}")
        return False

    def run_state_machine(self):
        self.wait_for_preflight()

        # 1. State: STANDBY_GROUND
        self.state_name = "STANDBY_GROUND"
        self.state_started_time = time.time()
        self.send_mode(2, "ALT_HOLD")
        time.sleep(0.4)
        self.send_arm()

        arm_start = time.time()
        while time.time() - arm_start < 5.0:
            self.pump()
            if self.is_armed:
                print("[PREFLIGHT] Vehicle Armed successfully in ALT_HOLD!")
                break
            time.sleep(0.2)

        if not self.is_armed:
            raise RuntimeError("Failed to ARM vehicle in SITL!")

        # Log STANDBY_GROUND for 2.0s
        print("[STANDBY_GROUND] Armed on ground. Logging ground standby before CH6 trigger...")
        standby_start = time.time()
        last_log = time.time()
        while time.time() - standby_start < 2.0:
            now = time.time()
            self.pump()
            if now - last_log >= 0.10:
                self.log_telemetry(now)
                last_log = now
            time.sleep(0.02)

        self.origin_x = self.local_x
        self.origin_y = self.local_y
        self.mission_start_time = time.time()

        # 2. Trigger CH6 ON -> TAKEOFF_CLIMB
        print("\n[MISSION TRIGGER] CH6 ON detected! Starting Autonomous AltHold Takeoff...")
        self.change_state("TAKEOFF_CLIMB")
        last_override_send = 0
        last_log = time.time()

        mission_running = True
        while mission_running:
            now = time.time()
            self.pump()

            if now - last_log >= 0.10:
                self.log_telemetry(now)
                last_log = now

            dt_mission = now - self.mission_start_time
            dt_state = now - self.state_started_time
            rel_x = self.local_x - self.origin_x

            # Fault Injection: Manual Stick or CH6 Abort Test
            if self.test_abort_type and not self.test_abort_triggered and (dt_mission >= self.test_abort_time):
                if self.state_name not in ["TOUCHDOWN_DISARM", "ABORT_MANUAL_OVERRIDE"]:
                    print(f"\n[SAFETY OVERRIDE TEST] Injected test abort: {self.test_abort_type.upper()} at {dt_mission:.1f}s!")
                    self.test_abort_triggered = True
                    self.release_rc_override()
                    self.send_mode(2, "ALT_HOLD")
                    self.change_state("ABORT_MANUAL_OVERRIDE")

            # State Logic
            if self.state_name == "TAKEOFF_CLIMB":
                if now - last_override_send >= 0.05:
                    last_override_send = now
                    self.send_rc_override(thr=self.TAKEOFF_THROTTLE_PWM)

                if self.distance_cm >= self.TARGET_HOVER_ALT_CM:
                    print(f"[ALT REACHED] Reached {self.distance_cm} cm! Leveling throttle (1500us) & engaging LOITER...")
                    self.send_mode(5, "LOITER")
                    self.send_rc_override(thr=1500)
                    self.change_state("HOVER_INITIAL")
                elif dt_state >= 12.0:
                    print("[TIMEOUT] Takeoff climb timed out. Aborting to Land.")
                    self.release_rc_override()
                    self.send_mode(9, "LAND")
                    self.change_state("CONTROLLED_DESCENT")

            elif self.state_name == "HOVER_INITIAL":
                if now - last_override_send >= 0.05:
                    last_override_send = now
                    self.send_rc_override(thr=1500)

                if dt_state >= self.INITIAL_HOVER_SEC:
                    print(f"[INITIAL HOVER COMPLETE] Starting MOVE_FORWARD ({self.control_mode.upper()})...")
                    self.change_state("MOVE_FORWARD")

            elif self.state_name == "MOVE_FORWARD":
                if now - last_override_send >= 0.05:
                    last_override_send = now
                    self.send_rc_override(pitch=self.PITCH_FORWARD_PWM, thr=1500)

                # Completion conditions
                forward_done = False
                if self.control_mode == "closed_loop":
                    # Cut off forward tilt slightly before target (e.g. 0.46m) to allow Loiter braking deceleration to settle right at 0.50m
                    if rel_x >= (self.target_dist_m - 0.04) or dt_state >= 8.0:
                        forward_done = True
                else:  # 'timed'
                    if dt_state >= self.MOVE_FORWARD_SEC:
                        forward_done = True

                if forward_done:
                    print(f"[MOVE FORWARD COMPLETE] Pos: {rel_x:+.3f}m. Pitch released. Engaging Loiter braking & hold...")
                    self.send_rc_override(pitch=1500, thr=1500)
                    self.change_state("HOVER_MID")

            elif self.state_name == "HOVER_MID":
                if now - last_override_send >= 0.05:
                    last_override_send = now
                    self.send_rc_override(pitch=1500, thr=1500)

                if dt_state >= self.MID_HOVER_SEC:
                    print(f"[MID HOVER COMPLETE] Settled at {rel_x:+.3f}m. Starting MOVE_BACKWARD ({self.control_mode.upper()})...")
                    self.change_state("MOVE_BACKWARD")

            elif self.state_name == "MOVE_BACKWARD":
                if now - last_override_send >= 0.05:
                    last_override_send = now
                    self.send_rc_override(pitch=self.PITCH_BACKWARD_PWM, thr=1500)

                # Completion conditions
                backward_done = False
                if self.control_mode == "closed_loop":
                    # Cut off backward tilt slightly before origin (e.g. +0.04m) so Loiter brake stops cleanly at origin
                    if rel_x <= 0.04 or dt_state >= 8.0:
                        backward_done = True
                else:  # 'timed'
                    if dt_state >= self.MOVE_BACKWARD_SEC:
                        backward_done = True

                if backward_done:
                    print(f"[MOVE BACKWARD COMPLETE] Pos: {rel_x:+.3f}m. Pitch released. Engaging Loiter final hold...")
                    self.send_rc_override(pitch=1500, thr=1500)
                    self.change_state("HOVER_FINAL")

            elif self.state_name == "HOVER_FINAL":
                if now - last_override_send >= 0.05:
                    last_override_send = now
                    self.send_rc_override(pitch=1500, thr=1500)

                if dt_state >= self.FINAL_HOVER_SEC:
                    print(f"[HOVER FINAL COMPLETE] Settled at origin: {rel_x:+.3f}m. Transitioning to LAND descent...")
                    self.release_rc_override()
                    self.send_mode(9, "LAND")
                    self.change_state("CONTROLLED_DESCENT")

            elif self.state_name == "CONTROLLED_DESCENT":
                is_low_lidar = (0 < self.distance_cm <= self.TOUCHDOWN_ALT_CM)
                is_fresh = (now - self.last_lidar_time < 0.50)
                ekf_alt = -self.local_z

                if is_low_lidar and is_fresh and (ekf_alt <= 0.09):
                    self.consecutive_touchdown_samples += 1
                else:
                    self.consecutive_touchdown_samples = 0

                if self.consecutive_touchdown_samples >= 2:
                    print(f"[TOUCHDOWN DETECTED] Ground clearance: {self.distance_cm} cm. Disarming...")
                    self.send_disarm()
                    self.change_state("TOUCHDOWN_DISARM")
                elif not self.is_armed:
                    self.change_state("TOUCHDOWN_DISARM")

            elif self.state_name == "TOUCHDOWN_DISARM":
                if not self.is_armed:
                    print("[TOUCHDOWN DISARM CONFIRMED] Vehicle successfully landed and stopped.")
                    for _ in range(5):
                        now = time.time()
                        self.pump()
                        self.log_telemetry(now)
                        time.sleep(0.10)
                    mission_running = False

            elif self.state_name == "ABORT_MANUAL_OVERRIDE":
                if dt_state >= 3.0:
                    print("[ABORT SEQUENCE] Transitioning from manual takeover to safe landing...")
                    self.release_rc_override()
                    self.send_mode(9, "LAND")
                    self.change_state("CONTROLLED_DESCENT")

            time.sleep(0.01)

        self.csv_file.close()
        print(f"\n[OK] Step 1 SITL Bridge run finished! Telemetry logged to:\n  -> {self.csv_path}")
        return self.csv_path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="XIAO Step 1 SITL Bridge")
    parser.add_argument("--endpoint", default="tcp:127.0.0.1:5762", help="MAVLink endpoint")
    parser.add_argument("--control-mode", default="timed", choices=["timed", "closed_loop"], help="Control mode")
    parser.add_argument("--pitch-fwd", type=int, default=1460, help="Pitch PWM forward")
    parser.add_argument("--time-fwd", type=float, default=1.5, help="Time forward in seconds")
    parser.add_argument("--pitch-back", type=int, default=1540, help="Pitch PWM backward")
    parser.add_argument("--time-back", type=float, default=1.5, help="Time backward in seconds")
    parser.add_argument("--target-dist", type=float, default=0.50, help="Target distance in meters")
    parser.add_argument("--log-suffix", default="", help="Suffix for CSV filename")
    parser.add_argument("--test-abort-ch6", type=float, default=0.0, help="Inject CH6 OFF abort after N seconds")
    parser.add_argument("--test-abort-stick", type=float, default=0.0, help="Inject stick intervention abort after N seconds")
    args = parser.parse_args()

    abort_type = None
    abort_time = 0.0
    if args.test_abort_ch6 > 0:
        abort_type = "ch6"
        abort_time = args.test_abort_ch6
    elif args.test_abort_stick > 0:
        abort_type = "stick"
        abort_time = args.test_abort_stick

    bridge = XiaoStep1Bridge(
        endpoint=args.endpoint,
        control_mode=args.control_mode,
        pitch_fwd_pwm=args.pitch_fwd,
        time_fwd_sec=args.time_fwd,
        pitch_back_pwm=args.pitch_back,
        time_back_sec=args.time_back,
        target_dist_m=args.target_dist,
        log_suffix=args.log_suffix,
        test_abort_type=abort_type,
        test_abort_time=abort_time
    )
    try:
        bridge.connect()
        bridge.run_state_machine()
    except Exception as e:
        print(f"[BRIDGE ERROR] Exception encountered: {e}")
        bridge.release_rc_override()
        if bridge.csv_file:
            bridge.csv_file.close()
        sys.exit(1)
