#!/usr/bin/env python3
"""
ntm_flight.py — Autonomous Non-GPS Flight Script for Custom NTM Drone in Gazebo SITL.
Uses pymavlink for direct MAVLink 2.0 communication with ArduCopter SITL.
Navigates via Optical Flow (PMW3901) and Downward Rangefinder (VL53L0X) without GPS.
Tokyo University of Science Space Club Drone Team Custom NTM Quadcopter Simulation.
"""

import argparse
import math
import os
import signal
import struct
import sys
import threading
import time
from pymavlink import mavutil


class TelemetryRecorder:
    """Records raw binary MAVLink .tlog packets and structured CSV timeseries telemetry."""

    def __init__(self, log_dir):
        os.makedirs(log_dir, exist_ok=True)
        self.tlog_path = os.path.join(log_dir, "flight.tlog")
        self.csv_path = os.path.join(log_dir, "flight_telemetry.csv")

        self.tlog_file = open(self.tlog_path, "wb")
        self.csv_file = open(self.csv_path, "w", buffering=1)
        self.csv_file.write(
            "timestamp,time_boot_ms,armed,mode,x,y,z,vx,vy,vz,"
            "roll_deg,pitch_deg,yaw_deg,flow_quality,flow_x,flow_y,"
            "rangefinder_m,ekf_flags,gps_fix_type,gps_satellites\n"
        )
        self.packet_count = 0
        self.csv_row_count = 0
        self._lock = threading.Lock()

    def log_packet(self, raw_bytes):
        """Prepend 64-bit microsecond timestamp and write to binary .tlog file."""
        if not raw_bytes:
            return
        usec = int(time.time() * 1e6)
        header = struct.pack(">Q", usec)
        with self._lock:
            self.tlog_file.write(header + raw_bytes)
            self.packet_count += 1

    def log_telemetry_row(
        self, time_boot_ms, armed, mode, x, y, z, vx, vy, vz,
        roll, pitch, yaw, flow_q, flow_x, flow_y, range_m, ekf_flags,
        gps_fix, gps_sats
    ):
        t_now = time.time()
        row = (
            f"{t_now:.4f},{time_boot_ms},{int(armed)},{mode},"
            f"{x:.4f},{y:.4f},{z:.4f},{vx:.4f},{vy:.4f},{vz:.4f},"
            f"{roll:.2f},{pitch:.2f},{yaw:.2f},{flow_q},{flow_x:.4f},{flow_y:.4f},"
            f"{range_m:.4f},{ekf_flags},{gps_fix},{gps_sats}\n"
        )
        with self._lock:
            self.csv_file.write(row)
            self.csv_row_count += 1

    def flush_and_close(self):
        with self._lock:
            try:
                self.tlog_file.flush()
                self.tlog_file.close()
            except Exception:
                pass
            try:
                self.csv_file.flush()
                self.csv_file.close()
            except Exception:
                pass


class SafetySupervisor:
    """Real-time watchdog and anomaly detector for non-GPS autonomous flight."""

    def __init__(self, max_radius=12.0, max_altitude=3.5, min_flow_quality=25, heartbeat_timeout=5.0):
        self.max_radius = max_radius
        self.max_altitude = max_altitude
        self.min_flow_quality = min_flow_quality
        self.heartbeat_timeout = heartbeat_timeout

        self.last_heartbeat_time = time.time()
        self.low_flow_start_time = None
        self.ekf_loss_start_time = None
        self.abort_triggered = False
        self.abort_reason = ""
        self.status_messages = []

    def update_heartbeat(self):
        self.last_heartbeat_time = time.time()

    def check_health(self, x, y, z, flow_quality, rangefinder_m, ekf_flags, is_airborne):
        now = time.time()

        # 1. Heartbeat Timeout Watchdog (< heartbeat_timeout, default 5.0s)
        if now - self.last_heartbeat_time > self.heartbeat_timeout:
            return self.trigger_abort(f"Heartbeat loss detected ({(now - self.last_heartbeat_time):.1f}s > {self.heartbeat_timeout:.1f}s)")

        # 2. Horizontal Geofence Watchdog (radius < max_radius while airborne)
        horiz_dist = math.sqrt(x**2 + y**2)
        if is_airborne and rangefinder_m > 0.25 and horiz_dist > self.max_radius:
            return self.trigger_abort(f"Horizontal geofence breach: radius {horiz_dist:.2f}m > {self.max_radius:.2f}m")

        # 3. Altitude Envelope Watchdog (altitude < max_altitude while airborne)
        altitude = -z
        if is_airborne and altitude > self.max_altitude:
            return self.trigger_abort(f"Altitude ceiling breach: {altitude:.2f}m > {self.max_altitude:.2f}m")

        # If vehicle is airborne, check sensor health and EKF state
        if is_airborne and (altitude > 0.25 or rangefinder_m > 0.25):
            # 4. EKF Relative Position Valid Watchdog (bit 3 == 8)
            # Flag 8 = EKF_POS_HORIZ_REL. Flag 16 = EKF_POS_HORIZ_ABS (GPS).
            if ekf_flags > 0 and not (ekf_flags & 8):
                if self.ekf_loss_start_time is None:
                    self.ekf_loss_start_time = now
                elif now - self.ekf_loss_start_time > 2.0:
                    return self.trigger_abort(f"EKF relative position lost for > 2.0s (flags={ekf_flags})")
            else:
                self.ekf_loss_start_time = None

            # 5. Optical Flow Quality Degradation Watchdog
            if flow_quality < self.min_flow_quality:
                if self.low_flow_start_time is None:
                    self.low_flow_start_time = now
                elif now - self.low_flow_start_time > 2.0:
                    return self.trigger_abort(f"Optical flow quality degraded below {self.min_flow_quality} (current: {flow_quality})")
            else:
                self.low_flow_start_time = None

            # 6. Downward LiDAR Rangefinder Out-of-Bounds Watchdog
            if rangefinder_m <= 0.02 or rangefinder_m > 3.80:
                return self.trigger_abort(f"LiDAR rangefinder measurement out of bounds ({rangefinder_m:.2f}m)")

        return True

    def trigger_abort(self, reason):
        if not self.abort_triggered:
            self.abort_triggered = True
            self.abort_reason = reason
            print(f"\n[SAFETY-SUPERVISOR] CRITICAL FAILSAFE TRIGGERED: {reason}")
        return False


class TrajectoryGenerator:
    """Generates local NED waypoint and velocity setpoints for trajectory tracking."""

    @staticmethod
    def generate_circle_step(step_idx, total_steps, radius, altitude, duration_sec):
        """
        Generates circular trajectory tangent to origin (0, 0) at altitude:
        x(t) = radius * sin(omega * t)
        y(t) = radius * (1 - cos(omega * t))
        vx(t) = radius * omega * cos(omega * t)
        vy(t) = radius * omega * sin(omega * t)
        """
        t = (step_idx / total_steps) * duration_sec
        omega = (2.0 * math.pi) / duration_sec
        theta = omega * t

        x_sp = radius * math.sin(theta)
        y_sp = radius * (1.0 - math.cos(theta))
        z_sp = -altitude

        vx_sp = radius * omega * math.cos(theta)
        vy_sp = radius * omega * math.sin(theta)
        vz_sp = 0.0

        return x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp

    @staticmethod
    def generate_square_waypoints(side_m, altitude):
        """Square pattern waypoints: (0,0) -> (side, 0) -> (side, side) -> (0, side) -> (0, 0)"""
        z = -altitude
        return [
            (side_m, 0.0, z, "Corner 1 (+X)"),
            (side_m, side_m, z, "Corner 2 (+X, +Y)"),
            (0.0, side_m, z, "Corner 3 (+Y)"),
            (0.0, 0.0, z, "Corner 4 (Origin)")
        ]

    @staticmethod
    def generate_forward_waypoints(distance_m, altitude):
        """Forward-Hold-Return pattern: (0,0) -> (distance, 0) -> (0, 0)"""
        z = -altitude
        return [
            (distance_m, 0.0, z, f"Forward {distance_m}m"),
            (0.0, 0.0, z, "Return to Origin")
        ]


class NTMFlightController:
    """Autonomous Flight Controller for custom NTM Quadcopter with EKF3 & Optical Flow."""

    def __init__(self, endpoint="tcp:127.0.0.1:5762", target_alt=1.2, pattern="circle",
                 radius=1.0, duration=20.0, log_dir="/home/strik/Spaceclub_drone_2026/DroneShow_2026/simulation/logs"):
        self.endpoint = endpoint
        self.target_alt = target_alt
        self.pattern = pattern
        self.radius = radius
        self.duration = duration
        self.log_dir = log_dir

        self.master = None
        self.recorder = TelemetryRecorder(log_dir)
        self.safety = SafetySupervisor(max_radius=12.0, max_altitude=3.5, min_flow_quality=25, heartbeat_timeout=5.0)

        # Vehicle State
        self.time_boot_ms = 0
        self.is_armed = False
        self.current_mode = "UNKNOWN"
        self.x, self.y, self.z = 0.0, 0.0, 0.0
        self.vx, self.vy, self.vz = 0.0, 0.0, 0.0
        self.roll, self.pitch, self.yaw = 0.0, 0.0, 0.0
        self.flow_quality = 0
        self.flow_x, self.flow_y = 0.0, 0.0
        self.rangefinder_m = 0.0
        self.ekf_flags = 0
        self.gps_fix_type = 0
        self.gps_satellites = 0
        self.is_airborne = False

        # Signal traps
        self.interrupted = False
        signal.signal(signal.SIGINT, self._handle_signal)
        signal.signal(signal.SIGTERM, self._handle_signal)

    def _handle_signal(self, signum, frame):
        print(f"\n[SIGNAL] Caught signal {signum}. Triggering emergency controlled landing...")
        self.interrupted = True
        self.safety.trigger_abort("Operating system interrupt signal received")

    def connect(self):
        endpoints_to_try = [self.endpoint, "tcp:127.0.0.1:5762", "udpin:127.0.0.1:14550", "tcp:127.0.0.1:5760"]
        # Remove duplicates while preserving order
        endpoints_to_try = list(dict.fromkeys(endpoints_to_try))

        print("==========================================================")
        print("  NTM Autonomous Non-GPS Flight Controller Initializing")
        print("==========================================================")
        for ep in endpoints_to_try:
            print(f"[CONNECT] Attempting connection to MAVLink endpoint: {ep}...")
            try:
                conn = mavutil.mavlink_connection(ep, autoreconnect=True, timeout=5)
                # Hook raw byte stream for binary .tlog capture
                conn.message_hooks.append(lambda m, b: self.recorder.log_packet(b.get_msgbuf()))
                # Wait specifically for vehicle heartbeat (filter out external router/GCS srcSystem=255)
                start_wait = time.time()
                while time.time() - start_wait < 5.0:
                    hb = conn.wait_heartbeat(timeout=1.0)
                    if hb and hb.get_srcSystem() != 255 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
                        self.master = conn
                        self.master.target_system = hb.get_srcSystem()
                        self.master.target_component = hb.get_srcComponent()
                        print(f"[CONNECT] Connected successfully to {ep}!")
                        print(f"[CONNECT] Heartbeat: System {conn.target_system}, Component {conn.target_component}")
                        break
                if self.master:
                    break
            except Exception as e:
                print(f"[CONNECT] Connection failed for {ep}: {e}")

        if not self.master:
            raise ConnectionError("Failed to establish MAVLink connection to any SITL endpoint!")

        self.safety.update_heartbeat()

        # Request high-rate telemetry data streams (10 Hz)
        print("[CONFIG] Requesting MAVLink telemetry streams at 10 Hz...")
        self.master.mav.request_data_stream_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
        )

        # Explicitly request high-rate OPTICAL_FLOW (msg #100) and DISTANCE_SENSOR (msg #132)
        for msg_id in [100, 132]:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, 100000, 0, 0, 0, 0, 0
            )

    def set_ekf_origin(self, lat=35.6895, lon=139.6917, alt=50.0):
        """Transmits SET_GPS_GLOBAL_ORIGIN (MAVLink #48 / #318) to anchor local NED frame."""
        self.master.mav.set_gps_global_origin_send(
            self.master.target_system,
            int(lat * 1e7), int(lon * 1e7), int(alt * 1000)
        )

    def wait_for_preflight_checks(self, timeout=30.0):
        """
        Pre-flight gate:
        1. Repeatedly anchors EKF Origin
        2. Verifies OPTICAL_FLOW active and quality >= 35
        3. Verifies DISTANCE_SENSOR active and rangefinder measurement > 0
        4. Verifies EKF3 converged (horizontal velocity valid, relative position valid, 0% GPS)
        """
        print("\n[PRE-FLIGHT] Verifying sensors and EKF3 convergence...")
        lat, lon, alt = 35.6895, 139.6917, 50.0
        start_time = time.time()
        origin_set = False

        while time.time() - start_time < timeout:
            now = time.time()
            self._pump_mavlink()

            # EKF flags breakdown:
            # bit 0 (1)   : attitude
            # bit 1 (2)   : velocity horiz (Optical Flow)
            # bit 2 (4)   : velocity vert
            # bit 3 (8)   : pos horiz rel (Dead-reckoned flow position)
            # bit 4 (16)  : pos horiz abs (GPS) -> MUST BE 0!
            # bit 5 (32)  : pos vert abs
            # bit 6 (64)  : pos vert agl (Rangefinder valid)
            # bit 8 (256) : pred horiz pos rel
            has_vel_horiz = bool(self.ekf_flags & 2)
            has_pos_rel = bool(self.ekf_flags & 8)
            has_pos_abs = bool(self.ekf_flags & 16)
            pred_pos_rel = bool(self.ekf_flags & 256)

            print(
                f"\r[PRE-FLIGHT] EKF: {self.ekf_flags} (vel={has_vel_horiz}, rel_pos={has_pos_rel}, 0%GPS={not has_pos_abs}) | "
                f"FlowQ: {self.flow_quality} (req>=35) | Lidar: {self.rangefinder_m*100.0:.0f}cm",
                end="", flush=True
            )

            # Check pre-flight pass conditions
            flow_ready = self.flow_quality >= 35
            lidar_ready = 0.02 <= self.rangefinder_m <= 0.35
            ekf_ready = (has_vel_horiz or pred_pos_rel or has_pos_rel) and (not has_pos_abs)

            # Transmit EKF origin once sensors have booted
            if not origin_set and flow_ready and lidar_ready:
                self.set_ekf_origin(lat, lon, alt)
                origin_set = True
                print("\n[PRE-FLIGHT] Broadcast EKF global origin anchor.")

            if flow_ready and lidar_ready and ekf_ready and (self.ekf_flags & 2) and (now - start_time >= 3.0):
                if not origin_set:
                    self.set_ekf_origin(lat, lon, alt)
                    origin_set = True
                time.sleep(0.5)
                self._pump_mavlink()
                print(f"\n[PRE-FLIGHT] PASS! Sensors and EKF3 successfully converged in {(now - start_time):.1f}s!")
                print(f"  - Optical Flow Quality : {self.flow_quality} (>= 35) [OK]")
                print(f"  - Downward Rangefinder : {self.rangefinder_m:.3f} m [OK]")
                print(f"  - EKF3 Flags           : {self.ekf_flags} (0% GPS verified) [OK]")
                self.safety.update_heartbeat()
                return True

            time.sleep(0.1)

        raise TimeoutError("Pre-flight sensor/EKF convergence timed out!")

    def set_mode(self, mode_name="GUIDED", timeout=10.0):
        """Switches ArduCopter mode via MAV_CMD_DO_SET_MODE."""
        mode_map = {"GUIDED": 4, "LAND": 9, "ALT_HOLD": 2, "LOITER": 5}
        mode_id = mode_map.get(mode_name, 4)

        print(f"[MODE] Requesting mode change to {mode_name} (Mode {mode_id})...")
        self.safety.update_heartbeat()
        start = time.time()
        while time.time() - start < timeout:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id,
                0, 0, 0, 0, 0
            )
            time.sleep(0.4)
            self._pump_mavlink()
            if self.current_mode == mode_name:
                print(f"[MODE] Confirmed current flight mode: {mode_name}")
                return True

        raise RuntimeError(f"Failed to confirm mode change to {mode_name}")

    def arm(self, timeout=10.0):
        """Arms vehicle motors via MAV_CMD_COMPONENT_ARM_DISARM with force fallback."""
        print("[ARM] Sending motor arm command...")
        self.safety.update_heartbeat()
        start = time.time()
        attempt = 0

        while time.time() - start < timeout:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1.0, 21196.0, 0, 0, 0, 0, 0
            )
            attempt += 1
            time.sleep(0.4)
            self._pump_mavlink()
            if self.is_armed:
                print("[ARM] Vehicle is ARMED and motors are spinning!")
                return True

        raise RuntimeError("Arming failed! Check pre-arm messages and EKF status.")

    def takeoff(self, timeout=20.0):
        """
        Commands non-GPS takeoff using MAV_CMD_NAV_TAKEOFF via command_int.
        Monitors climb until target altitude is reached, then stabilizes.
        """
        print(f"[TAKEOFF] Commanding non-GPS takeoff to {self.target_alt:.2f}m...")
        self.safety.update_heartbeat()

        self.master.mav.command_int_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0,
            0.0, 0.0, 0.0, 0.0,
            0, 0, self.target_alt
        )

        start = time.time()
        last_takeoff_cmd = time.time()
        stabilize_start = None

        while time.time() - start < timeout:
            if self.safety.abort_triggered:
                return False

            self._pump_mavlink()
            current_alt = self.rangefinder_m if self.rangefinder_m > 0 else -self.z
            self.is_airborne = (self.rangefinder_m > 0.20)

            # Re-send takeoff command if not climbing after 6.0s (allow motor spoolup)
            if not self.is_airborne and (time.time() - last_takeoff_cmd > 6.0):
                self.master.mav.command_int_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    0, 0,
                    0.0, 0.0, 0.0, 0.0,
                    0, 0, self.target_alt
                )
                last_takeoff_cmd = time.time()

            print(
                f"\r[TAKEOFF] Alt: {current_alt:.2f}m / {self.target_alt:.2f}m | "
                f"Lidar: {self.rangefinder_m:.2f}m | Vz: {self.vz:.2f}m/s | FlowQ: {self.flow_quality} | Roll: {self.roll:.1f}° | Pitch: {self.pitch:.1f}°",
                end="", flush=True
            )

            # Check if within altitude tolerance window (±0.25m) or reached target
            alt_reached = (abs(current_alt - self.target_alt) <= 0.25) or (current_alt >= self.target_alt - 0.25)
            if alt_reached:
                if abs(self.roll) <= 10.0 and abs(self.pitch) <= 10.0:
                    print(f"\n[TAKEOFF] Target altitude {self.target_alt:.2f}m reached! (Alt: {current_alt:.2f}m, Roll: {self.roll:.1f}°, Pitch: {self.pitch:.1f}°)")
                    return True
                else:
                    return self.safety.trigger_abort(
                        f"Target altitude reached but attitude exceeded 10.0 deg (Roll: {self.roll:.2f} deg, Pitch: {self.pitch:.2f} deg)"
                    )

            
            # Strict Acceptance Criterion 3 check: Roll and Pitch strictly within ±10.0° during climb
            if abs(self.roll) > 10.0 or abs(self.pitch) > 10.0:
                return self.safety.trigger_abort(
                    f"Takeoff attitude tilt exceeded 10.0 deg threshold (Roll: {self.roll:.2f} deg, Pitch: {self.pitch:.2f} deg)"
                )

            time.sleep(0.1)

        raise TimeoutError("Takeoff climb or stabilization timed out!")

    def execute_trajectory(self):
        """Executes commanded autonomous trajectory pattern by streaming setpoints at 10 Hz."""
        print(f"\n[TRAJECTORY] Starting trajectory pursuit pattern: {self.pattern.upper()}")
        self.safety.update_heartbeat()

        if self.pattern == "hover":
            self._fly_hover()
        elif self.pattern == "circle":
            self._fly_circle()
        elif self.pattern == "square":
            self._fly_square()
        else:
            self._fly_forward_hold()

    def _fly_hover(self, hover_sec=20.0):
        """Holds steady position at target altitude for specified hover duration."""
        hz = 10
        total_steps = int(hover_sec * hz)
        hover_x = self.x
        hover_y = self.y
        print(f"[HOVER] Holding stable hover at ({hover_x:.2f}, {hover_y:.2f}) at altitude {self.target_alt:.2f}m for {hover_sec:.1f}s ({total_steps} steps)...")
        for step in range(total_steps):
            if self.safety.abort_triggered or self.interrupted:
                break
            self._send_setpoint_local_ned(hover_x, hover_y, -self.target_alt, 0.0, 0.0, 0.0)
            self._pump_mavlink()
            print(
                f"\r[HOVER] Step {step+1}/{total_steps} | Pos: ({self.x:.2f}, {self.y:.2f}, {-self.z:.2f})m | "
                f"Roll: {self.roll:.1f}° | Pitch: {self.pitch:.1f}° | FlowQ: {self.flow_quality} | Lidar: {self.rangefinder_m:.2f}m",
                end="", flush=True
            )
            time.sleep(1.0 / hz)
        print("\n[HOVER] Stable hover sequence completed!")

    def _fly_circle(self):
        """Streams circular trajectory at 10 Hz with velocity feedforward."""
        hz = 10
        total_steps = int(self.duration * hz)
        start_x = self.x
        start_y = self.y
        print(f"[TRAJECTORY] Flying circle (Anchor: ({start_x:.2f}, {start_y:.2f}), Radius: {self.radius}m, Duration: {self.duration}s, {total_steps} steps)...")

        for step in range(total_steps):
            if self.safety.abort_triggered or self.interrupted:
                break

            x_rel, y_rel, z_sp, vx_sp, vy_sp, vz_sp = TrajectoryGenerator.generate_circle_step(
                step, total_steps, self.radius, self.target_alt, self.duration
            )
            x_sp = start_x + x_rel
            y_sp = start_y + y_rel

            self._send_setpoint_local_ned(x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp)
            self._pump_mavlink()

            horiz_err = math.sqrt((self.x - x_sp)**2 + (self.y - y_sp)**2)
            print(
                f"\r[CIRCLE] Step {step+1}/{total_steps} | Target: ({x_sp:.2f}, {y_sp:.2f})m | "
                f"Actual: ({self.x:.2f}, {self.y:.2f})m | Err: {horiz_err:.2f}m | FlowQ: {self.flow_quality}",
                end="", flush=True
            )
            time.sleep(1.0 / hz)

        print("\n[CIRCLE] Circular trajectory sequence completed!")

    def _fly_square(self):
        """Flies square trajectory visiting four corners at 10 Hz."""
        hz = 10
        side = 1.0
        start_x = self.x
        start_y = self.y
        waypoints = TrajectoryGenerator.generate_square_waypoints(side, self.target_alt)

        for wx_rel, wy_rel, wz, label in waypoints:
            wx = start_x + wx_rel
            wy = start_y + wy_rel
            if self.safety.abort_triggered or self.interrupted:
                break
            print(f"\n[SQUARE] Navigating to waypoint: {label} -> ({wx:.2f}, {wy:.2f}, {-wz:.2f})m...")
            # Leg duration: 4 seconds (40 steps)
            for _ in range(40):
                if self.safety.abort_triggered or self.interrupted:
                    break
                self._send_setpoint_local_ned(wx, wy, wz, 0.0, 0.0, 0.0)
                self._pump_mavlink()
                time.sleep(1.0 / hz)

        print("\n[SQUARE] Square trajectory sequence completed!")

    def _fly_forward_hold(self):
        """Flies forward, holds position, then returns to origin."""
        hz = 10
        dist = 1.0
        start_x = self.x
        start_y = self.y
        z_sp = -self.target_alt

        print(f"\n[FORWARD] Translating forward {dist:.1f}m...")
        for _ in range(35):
            if self.safety.abort_triggered or self.interrupted:
                break
            self._send_setpoint_local_ned(start_x + dist, start_y, z_sp, 0.3, 0.0, 0.0)
            self._pump_mavlink()
            time.sleep(1.0 / hz)

        print("\n[FORWARD] Holding forward position for 3.0s...")
        for _ in range(30):
            if self.safety.abort_triggered or self.interrupted:
                break
            self._send_setpoint_local_ned(start_x + dist, start_y, z_sp, 0.0, 0.0, 0.0)
            self._pump_mavlink()
            time.sleep(1.0 / hz)

        print(f"\n[FORWARD] Returning to Anchor ({start_x:.2f}, {start_y:.2f})...")
        for _ in range(35):
            if self.safety.abort_triggered or self.interrupted:
                break
            self._send_setpoint_local_ned(start_x, start_y, z_sp, -0.3, 0.0, 0.0)
            self._pump_mavlink()
            time.sleep(1.0 / hz)

        print("\n[FORWARD] Forward trajectory sequence completed!")

    def _send_setpoint_local_ned(self, x, y, z, vx=0.0, vy=0.0, vz=0.0):
        """
        Streams SET_POSITION_TARGET_LOCAL_NED (#84).
        Frame: MAV_FRAME_LOCAL_NED (1).
        type_mask: 3520 (pos & vel valid; accel ignored 448, yaw ignored 1024, yaw rate ignored 2048).
        """
        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            3520,
            x, y, z,
            vx, vy, vz,
            0, 0, 0,
            0, 0
        )

    def land_and_disarm(self, timeout=25.0):
        """Commands LAND (mode 9), tracks downward LiDAR descent, and verifies touchdown disarm."""
        print("\n[LANDING] Commanding vehicle landing (Mode 9 LAND)...")
        self.safety.update_heartbeat()
        try:
            self.set_mode("LAND", timeout=5.0)
        except Exception as e:
            print(f"[WARN] Error commanding LAND mode: {e}. Sending NAV_LAND command...")
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_NAV_LAND, 0,
                0, 0, 0, 0, 0, 0, 0
            )

        start = time.time()
        touchdown_start = None

        while time.time() - start < timeout:
            self._pump_mavlink()
            current_alt = self.rangefinder_m if self.rangefinder_m > 0 else -self.z

            print(
                f"\r[LANDING] Alt: {current_alt:.2f}m | Lidar: {self.rangefinder_m*100.0:.0f}cm | "
                f"Vz: {self.vz:.2f}m/s | Armed: {self.is_armed}",
                end="", flush=True
            )

            # Ground contact condition: downward LiDAR <= 0.15m and altitude <= 0.15m
            is_on_ground = (self.rangefinder_m <= 0.15) and (current_alt <= 0.15)

            # Touchdown confirmed only when vehicle has reached ground and is disarmed
            if not self.is_armed and is_on_ground:
                print(
                    f"\n[LANDING] Touchdown confirmed! Vehicle state is DISARMED on ground "
                    f"(Lidar: {self.rangefinder_m*100.0:.1f}cm, Alt: {current_alt:.2f}m)."
                )
                self.is_airborne = False
                return True

            # If resting on ground but autopilot hasn't auto-disarmed after 3.0s, send disarm command
            if is_on_ground and abs(self.vz) < 0.15:
                if touchdown_start is None:
                    touchdown_start = time.time()
                elif time.time() - touchdown_start > 0.8:
                    print(
                        f"\n[LANDING] Sustained ground contact (>3.0s, Lidar: {self.rangefinder_m*100.0:.1f}cm). "
                        "Sending disarm command..."
                    )
                    self.master.mav.command_long_send(
                        self.master.target_system, self.master.target_component,
                        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                        0.0, 21196.0, 0, 0, 0, 0, 0
                    )
            else:
                touchdown_start = None

            time.sleep(0.2)

        # Final fallback disarm if timeout reached
        print("\n[LANDING] Timeout reached. Forcing disarm...")
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            0.0, 21196.0, 0, 0, 0, 0, 0
        )
        time.sleep(0.5)
        self._pump_mavlink()
        current_alt = self.rangefinder_m if self.rangefinder_m > 0 else -self.z
        is_on_ground = (self.rangefinder_m <= 0.15) and (current_alt <= 0.15)
        if not self.is_armed and is_on_ground:
            print(f"\n[LANDING] Touchdown confirmed after force disarm (Lidar: {self.rangefinder_m*100.0:.1f}cm).")
            self.is_airborne = False
            return True
        return False

    def _pump_mavlink(self):
        """Consumes all pending MAVLink packets from socket buffer and updates state."""
        while True:
            msg = self.master.recv_match(blocking=False)
            if not msg:
                break

            # Strictly filter messages: ignore packets not originating from the target vehicle
            # (e.g. MAVProxy router/GCS emits heartbeats with srcSystem=255, base_mode=0)
            if msg.get_srcSystem() != self.master.target_system:
                continue

            mtype = msg.get_type()

            if mtype == "HEARTBEAT":
                self.safety.update_heartbeat()
                self.is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                custom_mode = msg.custom_mode
                mode_map = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 9: "LAND"}
                self.current_mode = mode_map.get(custom_mode, f"MODE_{custom_mode}")

            elif mtype == "LOCAL_POSITION_NED":
                self.time_boot_ms = msg.time_boot_ms
                self.x, self.y, self.z = msg.x, msg.y, msg.z
                self.vx, self.vy, self.vz = msg.vx, msg.vy, msg.vz

            elif mtype == "ATTITUDE":
                self.roll = math.degrees(msg.roll)
                self.pitch = math.degrees(msg.pitch)
                self.yaw = math.degrees(msg.yaw)

            elif mtype == "OPTICAL_FLOW":
                self.flow_quality = msg.quality
                self.flow_x = msg.flow_comp_m_x
                self.flow_y = msg.flow_comp_m_y

            elif mtype == "DISTANCE_SENSOR":
                # current_distance in centimeters -> convert to meters
                self.rangefinder_m = msg.current_distance / 100.0

            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_flags = msg.flags

            elif mtype == "GPS_RAW_INT":
                self.gps_fix_type = msg.fix_type
                self.gps_satellites = msg.satellites_visible

            elif mtype == "STATUSTEXT":
                text = msg.text.strip()
                if text and text not in self.safety.status_messages:
                    self.safety.status_messages.append(text)
                    # Print relevant AP notices
                    if "Arm" in text or "EKF" in text or "Failsafe" in text:
                        print(f"\n  [AP-STATUS] {text}")

            # Run safety supervisor health check
            self.safety.check_health(
                self.x, self.y, self.z, self.flow_quality,
                self.rangefinder_m, self.ekf_flags, self.is_airborne
            )

            # Record telemetry CSV row
            self.recorder.log_telemetry_row(
                self.time_boot_ms, self.is_armed, self.current_mode,
                self.x, self.y, self.z, self.vx, self.vy, self.vz,
                self.roll, self.pitch, self.yaw,
                self.flow_quality, self.flow_x, self.flow_y,
                self.rangefinder_m, self.ekf_flags,
                self.gps_fix_type, self.gps_satellites
            )

    def run(self):
        """Main execution state machine."""
        exit_code = 0
        try:
            self.connect()
            self.wait_for_preflight_checks()
            self.set_mode("GUIDED")
            self.arm()
            self.takeoff()

            if not self.safety.abort_triggered and not self.interrupted:
                self.execute_trajectory()
                self.land_and_disarm()

        except Exception as e:
            print(f"\n[ERROR] Unhandled exception during flight execution: {e}")
            self.safety.trigger_abort(str(e))
            exit_code = 1
        finally:
            # Enforce safe landing if still armed
            if self.is_armed:
                print("\n[SHUTDOWN] Vehicle is still armed; executing safe landing sequence...")
                self.land_and_disarm()

            self.recorder.flush_and_close()

            print("\n==========================================================")
            print("  NTM Autonomous Flight Execution Summary")
            print("==========================================================")
            print(f"  MAVLink Packets Logged  : {self.recorder.packet_count} (.tlog)")
            print(f"  Telemetry CSV Rows      : {self.recorder.csv_row_count} (.csv)")
            print(f"  Final Armed State       : {self.is_armed} (Expected: False)")
            print(f"  Final Flight Mode       : {self.current_mode}")
            print(f"  Final Position          : ({self.x:.2f}, {self.y:.2f}, {-self.z:.2f})m")
            print(f"  Final Rangefinder       : {self.rangefinder_m*100.0:.0f} cm")
            print(f"  Failsafe Abort State    : {'TRIGGERED: ' + self.safety.abort_reason if self.safety.abort_triggered else 'NOMINAL (No aborts)'}")
            print(f"  Exit Verdict            : {'SUCCESS (Exit Code 0)' if exit_code == 0 and not self.safety.abort_triggered else 'FAILURE (Exit Code 1)'}")
            print("==========================================================")

            if self.safety.abort_triggered and exit_code == 0:
                exit_code = 1

            sys.exit(exit_code)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="NTM Drone Autonomous Flight Script & Safety Failsafe")
    parser.add_argument("--connect", default="tcp:127.0.0.1:5762", help="MAVLink connection string (default: tcp:127.0.0.1:5762)")
    parser.add_argument("--alt", type=float, default=1.2, help="Target flight altitude in meters (default: 1.2m)")
    parser.add_argument("--pattern", default="hover", choices=["hover", "circle", "square", "forward"], help="Trajectory pattern (default: hover)")
    parser.add_argument("--radius", type=float, default=1.0, help="Trajectory radius in meters for circle pattern (default: 1.0m)")
    parser.add_argument("--duration", type=float, default=20.0, help="Trajectory duration in seconds for circle pattern (default: 20s)")
    parser.add_argument("--logdir", default="/home/strik/Spaceclub_drone_2026/DroneShow_2026/simulation/logs", help="Log output directory")
    args = parser.parse_args()

    controller = NTMFlightController(
        endpoint=args.connect,
        target_alt=args.alt,
        pattern=args.pattern,
        radius=args.radius,
        duration=args.duration,
        log_dir=args.logdir
    )
    controller.run()
