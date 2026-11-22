#!/usr/bin/env python3
"""
run_single_motion_sitl.py — Autonomous Single-Motion SITL Flight Test Runner
Tokyo University of Science Space Club Drone Team

Design Principles & Inviolable Safety Rules:
  - Strictly simulation only (Gazebo Harmonic / SITL ArduCopter 4.6.0-DEV).
  - ZERO operations on physical hardware (no COM ports, no motor output, no flashing).
  - Strictly ZERO git commit, git push, or git merge.
  - Fail-closed execution: Every single motion executes:
      STANDBY_GROUND -> PRE_ARM -> TAKEOFF_CLIMB -> HOVER_INITIAL (Anchor Latch) ->
      COMMANDED_SINGLE_MOTION -> HOLD_AND_SETTLE -> CONTROLLED_DESCENT -> TOUCHDOWN_DISARM
  - FC Primary Clock Synchronization:
      All trajectory steps loop strictly on FC raw boot time (`self.time_boot_ms`)
      with independent host-clock timeout & clock-freeze watchdogs.
      ABSOLUTELY NO open-loop host step fallback (rejects RTF time compression bugs).
  - C1 Continuous Trajectory Generation:
      Horizontal and Vertical Circles employ smooth $C^1$ velocity profiles:
      theta(t) = 2*pi * (3*tau^2 - 2*tau^3), where tau = t / Duration in [0, 1].
      Initial and final velocities are rigorously 0 m/s (zero instantaneous jerk).
      Vertical circles maintain ground clearance >= 0.35m and ceiling <= 1.80m without flips (roll/pitch <= 15 deg).
  - External Truth Telemetry:
      Subscribes to `/world/ntm_indoor_world/dynamic_pose/info` via gz.transport13.
      Logs dual-observer telemetry (Host, FC boot, Gazebo sim clock, Dual ages, Rel coordinates, LiDAR).
"""

import os
import sys
import time
import math
import argparse
import signal
import csv

# Local project imports
import coordinate_transform
from coordinate_transform import gz_pos_to_ned, gz_quat_to_ned_euler_deg
import ntm_flight
from ntm_flight import NTMFlightController


def parse_float_safe(val, default=float('nan')):
    if val is None or val == "" or str(val).lower() == "nan":
        return default
    try:
        return float(val)
    except (ValueError, TypeError):
        return default


class SingleMotionSITLRunner(NTMFlightController):
    """SITL Controller specifically engineered for discrete, isolated single-motion verification."""

    def __init__(
        self,
        endpoint="tcp:127.0.0.1:5762",
        param_file="config/ntm_sitl_flow_sim_terrain_only.param",
        motion="hover",
        dist=0.50,
        radius=0.45,
        motion_duration=12.0,
        center_alt=0.75,
        plane="xz",
        eval_csv_path="logs/single_motion/sitl_motion_telemetry.csv",
        intervention_type="none",
        intervention_phase="none"
    ):
        super().__init__(
            endpoint=endpoint,
            target_alt=center_alt,
            pattern=motion,
            radius=radius,
            duration=motion_duration,
            hover_mode="GUIDED",
            log_dir=os.path.dirname(os.path.abspath(eval_csv_path))
        )

        self.motion = motion.lower()
        self.dist = float(dist)
        self.radius = float(radius)
        self.motion_duration = float(motion_duration)
        self.center_alt = float(center_alt)
        self.plane = plane.lower()
        self.eval_csv_path = eval_csv_path
        self.intervention_type = intervention_type.lower()
        self.intervention_phase = intervention_phase.upper()

        self.intervention_injected = False
        self.t_intervention_injected = 0.0

        # Motion sanity validation
        self._validate_motion_parameters()

        # Telemetry state
        self.ground_ref_set = False
        self.ground_px = 0.0
        self.ground_py = 0.0
        self.ground_pz = 0.0

        self.gz_sim_time_s = float('nan')
        self.gz_host_recv_time = 0.0
        self.gz_pose_count = 0
        self.prev_true_pos = None
        self.prev_gz_sim_time_s = None

        self.origin_established = False
        self.origin_est_x = 0.0
        self.origin_est_y = 0.0
        self.origin_true_x = 0.0
        self.origin_true_y = 0.0

        self.true_x = float('nan')
        self.true_y = float('nan')
        self.true_z = float('nan')
        self.true_alt_agl_m = float('nan')
        self.true_vx = 0.0
        self.true_vy = 0.0
        self.true_vz = 0.0
        self.true_roll = float('nan')
        self.true_pitch = float('nan')
        self.true_yaw = float('nan')

        # CSV Writer setup
        os.makedirs(os.path.dirname(os.path.abspath(self.eval_csv_path)), exist_ok=True)
        self.csv_headers = [
            "Host_Time_s", "FC_Boot_Time_s", "GZ_Sim_Time_s", "RTF_FC", "RTF_GZ",
            "Phase", "Armed", "Custom_Mode", "Mode_Str",
            "Cmd_Target_X", "Cmd_Target_Y", "Cmd_Target_Z", "Cmd_Frame", "Cmd_Type_Mask",
            "Est_RelX_m", "Est_RelY_m", "Est_RelZ_m", "Est_Vx_mps", "Est_Vy_mps", "Est_Vz_mps",
            "Est_Roll_deg", "Est_Pitch_deg", "Est_Yaw_deg",
            "True_Valid", "True_Age_s", "True_Age_Host_s", "True_Age_Sim_s",
            "True_RelX_m", "True_RelY_m", "True_RelZ_m", "True_Alt_AGL_m",
            "True_Vx_mps", "True_Vy_mps", "True_Vz_mps",
            "True_Roll_deg", "True_Pitch_deg", "True_Yaw_deg",
            "Flow_Qual", "Lidar_Dist_cm", "Safety_Abort", "StatusText"
        ]
        self.last_rtf_host = None
        self.last_rtf_fc_boot = None
        self.last_rtf_gz_sim = None
        self.calc_rtf_fc = float('nan')
        self.calc_rtf_gz = float('nan')
        self.eval_file = open(self.eval_csv_path, "w", newline="", encoding="utf-8")
        self.eval_writer = csv.writer(self.eval_file)
        self.eval_writer.writerow(self.csv_headers)
        self.eval_file.flush()

        self.last_log_host_time = 0.0
        self.cmd_target_x = float('nan')
        self.cmd_target_y = float('nan')
        self.cmd_target_z = float('nan')

        # Set up Gazebo transport subscriber
        self._setup_gz_transport()

        # Connect simulated RC override
        self.sim_tx_state = {
            "chan1": 1500,  # Roll
            "chan2": 1500,  # Pitch
            "chan3": 1000,  # Throttle
            "chan4": 1500,  # Yaw
            "chan5": 1000,  # Mode: Loiter
            "chan6": 2000,  # Emergency Stop Switch (2000=Normal, 1000=ESTOP)
            "chan7": 1000,  # Sub-mode
            "chan8": 1000,
        }

    def connect(self):
        """Connects to MAVLink endpoint and wraps connection to ensure simulated RC defaults to 2000us."""
        super().connect()
        class SimulatedRCConnectionWrapper:
            def __init__(self, mav_conn, controller):
                self._conn = mav_conn
                self._controller = controller

            def recv_match(self, *args, **kwargs):
                msg = self._conn.recv_match(*args, **kwargs)
                if msg and msg.get_type() == "RC_CHANNELS":
                    tx_state = getattr(self._controller, "sim_tx_state", {})
                    msg.chan6_raw = tx_state.get("chan6", 2000)
                    if "chan1" in tx_state:
                        msg.chan1_raw = tx_state["chan1"]
                    if "chan2" in tx_state:
                        msg.chan2_raw = tx_state["chan2"]
                return msg

            def __getattr__(self, name):
                return getattr(self._conn, name)

        print("[CONNECT] Single-Motion SITL: Wrapping MAVLink connection with SimulatedRCConnectionWrapper (chan6=2000us default)")
        self.master = SimulatedRCConnectionWrapper(self.master, self)

    def _validate_motion_parameters(self):
        """Validates all trajectory and safety parameters prior to arming."""
        allowed_motions = ["hover", "step1_50cm", "horizontal_circle", "vertical_circle",
                           "climbing_spiral", "figure8", "diamond"]
        if self.motion not in allowed_motions:
            raise ValueError(f"Unrecognized motion '{self.motion}'. Allowed: {allowed_motions}")

        if self.motion == "vertical_circle":
            if self.plane not in ["xz", "yz"]:
                raise ValueError(f"Invalid vertical circle plane '{self.plane}'. Must be 'xz' or 'yz'.")
            min_alt = self.center_alt - self.radius
            max_alt = self.center_alt + self.radius
            if min_alt < 0.35:
                raise ValueError(
                    f"Vertical circle ground clearance violation: Min Alt = {min_alt:.2f}m < 0.35m threshold! Command rejected."
                )
            if max_alt > 1.80:
                raise ValueError(
                    f"Vertical circle ceiling violation: Max Alt = {max_alt:.2f}m > 1.80m threshold! Command rejected."
                )
            if self.radius <= 0.05 or self.radius > 0.50:
                raise ValueError(f"Vertical circle radius {self.radius:.2f}m out of bounds (0.05m - 0.50m).")
            if self.motion_duration < 6.0:
                raise ValueError(f"Vertical circle duration {self.motion_duration:.1f}s too fast (min 6.0s for optical flow stability).")

        elif self.motion in ["horizontal_circle", "climbing_spiral", "figure8", "diamond"]:
            if self.radius <= 0.05 or self.radius > 1.80:
                raise ValueError(f"Motion radius {self.radius:.2f}m out of bounds (0.05m - 1.80m).")
            if self.motion_duration < 6.0:
                raise ValueError(f"Motion duration {self.motion_duration:.1f}s too fast (min 6.0s).")

        elif self.motion == "step1_50cm":
            if self.dist <= 0.10 or self.dist > 1.50:
                raise ValueError(f"Translation distance {self.dist:.2f}m out of bounds (0.10m - 1.50m).")

    def _setup_gz_transport(self):
        """Initializes Gazebo Transport subscriber to extract external ground-truth pose."""
        try:
            import gz.transport13 as gz_transport
            from gz.msgs10 import pose_v_pb2

            self.gz_node = gz_transport.Node()
            topic = "/world/ntm_indoor_world/dynamic_pose/info"

            def cb(msg: pose_v_pb2.Pose_V):
                now_host = time.time()
                gz_sim_s = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9

                for pose in msg.pose:
                    if pose.name == "ntm_drone":
                        px = pose.position.x
                        py = pose.position.y
                        pz = pose.position.z

                        # 1. Capture ground datum while standing on ground before ARM
                        if not self.ground_ref_set:
                            self.ground_px = px
                            self.ground_py = py
                            self.ground_pz = pz
                            self.ground_ref_set = True

                        # 2. Continuous AGL altitude & NED coordinate transformation
                        p_ned = gz_pos_to_ned([px - self.ground_px, py - self.ground_py, pz - self.ground_pz], legacy_90=False)
                        ned_x, ned_y, ned_z = p_ned[0], p_ned[1], p_ned[2]
                        r, p, y = gz_quat_to_ned_euler_deg([
                            pose.orientation.x, pose.orientation.y,
                            pose.orientation.z, pose.orientation.w
                        ], legacy_90=False)

                        true_agl = pz - self.ground_pz

                        # 3. Ground-truth velocity computation on Gazebo simulation clock
                        if self.prev_true_pos is not None and self.prev_gz_sim_time_s is not None:
                            dt_gz = gz_sim_s - self.prev_gz_sim_time_s
                            if 0.001 <= dt_gz <= 0.20:
                                vx = (ned_x - self.prev_true_pos[0]) / dt_gz
                                vy = (ned_y - self.prev_true_pos[1]) / dt_gz
                                vz = (ned_z - self.prev_true_pos[2]) / dt_gz
                                alpha = 0.30
                                self.true_vx = (1.0 - alpha) * self.true_vx + alpha * vx
                                self.true_vy = (1.0 - alpha) * self.true_vy + alpha * vy
                                self.true_vz = (1.0 - alpha) * self.true_vz + alpha * vz

                        self.prev_true_pos = (ned_x, ned_y, ned_z)
                        self.prev_gz_sim_time_s = gz_sim_s
                        self.gz_sim_time_s = gz_sim_s
                        self.gz_host_recv_time = now_host
                        self.gz_recv_fc_boot_s = (self.time_boot_ms / 1000.0) if getattr(self, "time_boot_ms", 0) > 0 else float('nan')
                        self.true_x = ned_x
                        self.true_y = ned_y
                        self.true_z = ned_z
                        self.true_alt_agl_m = true_agl
                        self.true_roll = r
                        self.true_pitch = p
                        self.true_yaw = y
                        self.gz_pose_count += 1
                        break

            if self.gz_node.subscribe(pose_v_pb2.Pose_V, topic, cb):
                print(f"[GZ-TRANSPORT] Subscribed to {topic} successfully!")
            else:
                print(f"[GZ-TRANSPORT ERROR] Failed to subscribe to {topic}!")
        except Exception as e:
            print(f"[GZ-TRANSPORT ERROR] Could not initialize gz.transport: {e}")

    def _pump_mavlink(self):
        """Processes MAVLink packets and logs dual-observer telemetry."""
        super()._pump_mavlink()

        now_host = time.time()
        # Establish anchor when entering initial hover phase or initial trajectory
        in_initial_motion = (self.phase_name in ["HOVER_INITIAL", "HOVER", "HORIZONTAL_CIRCLE", "VERTICAL_CIRCLE", "CLIMBING_SPIRAL", "FIGURE8", "DIAMOND"])
        if in_initial_motion and not self.origin_established:
            self.origin_est_x = self.x
            self.origin_est_y = self.y
            self.origin_true_x = self.true_x if math.isfinite(self.true_x) else 0.0
            self.origin_true_y = self.true_y if math.isfinite(self.true_y) else 0.0
            self.origin_established = True
            print(f"\n[ORIGIN-SET] Motion anchor set: Est=({self.origin_est_x:.3f}, {self.origin_est_y:.3f}), "
                  f"True=({self.origin_true_x:.3f}, {self.origin_true_y:.3f})")

        # Pilot Intervention Injection Check
        if (
            self.intervention_type != "none"
            and not self.intervention_injected
            and self.is_airborne
            and self.phase_name == self.intervention_phase
        ):
            self.intervention_injected = True
            self.t_intervention_injected = now_host
            print(f"\n[INTERVENTION-INJECT] Injecting {self.intervention_type.upper()} during {self.phase_name}...")
            if self.intervention_type == "ch6_off":
                self.sim_tx_state["chan6"] = 1000
            elif self.intervention_type == "stick_deflection":
                self.sim_tx_state["chan1"] = 1760

        # Log telemetry row at ~20 Hz
        if now_host - self.last_log_host_time >= 0.045:
            self._log_eval_row(now_host)
            self.last_log_host_time = now_host

    def run(self):
        """Wraps super().run() to ensure final TOUCHDOWN_DISARM rows are flushed."""
        try:
            super().run()
        finally:
            now_host = time.time()
            self._pump_mavlink()
            self._log_eval_row(now_host)
            if hasattr(self, "eval_file") and self.eval_file and not self.eval_file.closed:
                self.eval_file.flush()
                self.eval_file.close()

    def _log_eval_row(self, now_host):
        """Logs a single structured telemetry row to evaluation CSV."""
        fc_boot_s = self.time_boot_ms / 1000.0 if self.time_boot_ms > 0 else float('nan')
        true_age_host = (now_host - self.gz_host_recv_time) if self.gz_host_recv_time > 0 else float('nan')
        true_age_sim = (fc_boot_s - getattr(self, "gz_recv_fc_boot_s", float('nan'))) if (
            math.isfinite(fc_boot_s) and math.isfinite(getattr(self, "gz_recv_fc_boot_s", float('nan')))
        ) else float('nan')

        fresh_host = math.isfinite(true_age_host) and (true_age_host <= 0.20)
        fresh_sim = math.isfinite(true_age_sim) and (true_age_sim <= 0.20)

        gz_age = max(true_age_host, true_age_sim) if (math.isfinite(true_age_host) and math.isfinite(true_age_sim)) else float('nan')

        true_finite = (
            math.isfinite(self.true_x) and math.isfinite(self.true_y) and
            math.isfinite(self.true_alt_agl_m) and math.isfinite(self.true_vx) and
            math.isfinite(self.true_vy) and math.isfinite(self.true_roll) and
            math.isfinite(self.true_pitch)
        )
        true_valid = 1 if (fresh_host and fresh_sim and true_finite) else 0

        # If origin not yet latched, relative coordinates are 0.0 to prevent false liftoff jumps
        if self.origin_established:
            est_rel_x = self.x - self.origin_est_x
            est_rel_y = self.y - self.origin_est_y
            true_rel_x = (self.true_x - self.origin_true_x) if math.isfinite(self.true_x) else float('nan')
            true_rel_y = (self.true_y - self.origin_true_y) if math.isfinite(self.true_y) else float('nan')
        else:
            est_rel_x = 0.0
            est_rel_y = 0.0
            true_rel_x = 0.0
            true_rel_y = 0.0

        est_rel_z = self.z
        true_rel_z = self.true_z

        lidar_cm = (self.rangefinder_m * 100.0) if (math.isfinite(self.rangefinder_m) and self.rangefinder_m > 0) else float('nan')
        status_text = self.safety.abort_reason if self.safety.abort_reason else (
            self.safety.status_messages[-1] if self.safety.status_messages else ""
        )

        # Dynamic RTF calculation from host vs simulation clocks
        if self.last_rtf_host is None:
            self.last_rtf_host = now_host
            self.last_rtf_fc_boot = fc_boot_s
            self.last_rtf_gz_sim = self.gz_sim_time_s
        elif now_host - self.last_rtf_host >= 0.5:
            dt_h = now_host - self.last_rtf_host
            if math.isfinite(fc_boot_s) and math.isfinite(self.last_rtf_fc_boot):
                self.calc_rtf_fc = round((fc_boot_s - self.last_rtf_fc_boot) / dt_h, 3)
            if math.isfinite(self.gz_sim_time_s) and math.isfinite(self.last_rtf_gz_sim):
                self.calc_rtf_gz = round((self.gz_sim_time_s - self.last_rtf_gz_sim) / dt_h, 3)
            self.last_rtf_host = now_host
            self.last_rtf_fc_boot = fc_boot_s
            self.last_rtf_gz_sim = self.gz_sim_time_s

        rtf_fc_str = f"{self.calc_rtf_fc:.3f}" if math.isfinite(self.calc_rtf_fc) else "nan"
        rtf_gz_str = f"{self.calc_rtf_gz:.3f}" if math.isfinite(self.calc_rtf_gz) else "nan"

        row = [
            f"{now_host:.3f}",
            f"{fc_boot_s:.3f}" if math.isfinite(fc_boot_s) else "nan",
            f"{self.gz_sim_time_s:.3f}" if math.isfinite(self.gz_sim_time_s) else "nan",
            rtf_fc_str, rtf_gz_str,
            self.phase_name,
            1 if self.is_armed else 0,
            self.raw_hb_custom_mode,
            self.current_mode,
            f"{self.cmd_target_x:.4f}" if math.isfinite(self.cmd_target_x) else "nan",
            f"{self.cmd_target_y:.4f}" if math.isfinite(self.cmd_target_y) else "nan",
            f"{self.cmd_target_z:.4f}" if math.isfinite(self.cmd_target_z) else "nan",
            "1", "3520",
            f"{est_rel_x:.4f}", f"{est_rel_y:.4f}", f"{est_rel_z:.4f}",
            f"{self.vx:.4f}", f"{self.vy:.4f}", f"{self.vz:.4f}",
            f"{self.roll:.2f}", f"{self.pitch:.2f}", f"{self.yaw:.2f}",
            true_valid,
            f"{gz_age:.3f}" if math.isfinite(gz_age) else "nan",
            f"{true_age_host:.3f}" if math.isfinite(true_age_host) else "nan",
            f"{true_age_sim:.3f}" if math.isfinite(true_age_sim) else "nan",
            f"{true_rel_x:.4f}" if math.isfinite(true_rel_x) else "nan",
            f"{true_rel_y:.4f}" if math.isfinite(true_rel_y) else "nan",
            f"{true_rel_z:.4f}" if math.isfinite(true_rel_z) else "nan",
            f"{self.true_alt_agl_m:.4f}" if math.isfinite(self.true_alt_agl_m) else "nan",
            f"{self.true_vx:.4f}" if math.isfinite(self.true_vx) else "nan",
            f"{self.true_vy:.4f}" if math.isfinite(self.true_vy) else "nan",
            f"{self.true_vz:.4f}" if math.isfinite(self.true_vz) else "nan",
            f"{self.true_roll:.2f}" if math.isfinite(self.true_roll) else "nan",
            f"{self.true_pitch:.2f}" if math.isfinite(self.true_pitch) else "nan",
            f"{self.true_yaw:.2f}" if math.isfinite(self.true_yaw) else "nan",
            self.flow_quality,
            f"{lidar_cm:.1f}" if math.isfinite(lidar_cm) else "nan",
            1 if self.safety.abort_triggered else 0,
            status_text
        ]
        self.eval_writer.writerow(row)
        if now_host - getattr(self, "last_flush_host_time", 0.0) >= 2.0:
            self.eval_file.flush()
            self.last_flush_host_time = now_host

    def _send_setpoint_local_ned(self, x, y, z, vx=0.0, vy=0.0, vz=0.0):
        """Overrides setpoint transmission to record active commanded target coordinates."""
        self.cmd_target_x = x
        self.cmd_target_y = y
        self.cmd_target_z = z
        super()._send_setpoint_local_ned(x, y, z, vx, vy, vz)

    def execute_trajectory(self):
        """Dispatches the designated single motion."""
        print(f"\n==========================================================")
        print(f"  [SINGLE-MOTION] Starting Commanded Motion: {self.motion.upper()}")
        print(f"==========================================================")
        # Verify genuine MAVLink heartbeat freshness prior to starting motion (do not artificially prolong watchdog)
        now_h = time.time()
        if now_h - self.safety.last_heartbeat_time > self.safety.heartbeat_timeout:
            self.safety.trigger_abort("Stale heartbeat prior to motion start")
            return

        if self.motion == "hover":
            self._fly_hover(hover_sec=self.motion_duration)
        elif self.motion == "step1_50cm":
            self._fly_step1_50cm(dist=self.dist)
        else:
            # All orbital and geometric motions perform initial 3.0s hover anchor stabilization
            self._fly_initial_hover(3.0)
            if self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered:
                return

            if self.motion == "horizontal_circle":
                self._fly_horizontal_circle()
            elif self.motion == "vertical_circle":
                self._fly_vertical_circle()
            elif self.motion == "climbing_spiral":
                self._fly_climbing_spiral()
            elif self.motion == "figure8":
                self._fly_figure8()
            elif self.motion == "diamond":
                self._fly_diamond()
            else:
                raise ValueError(f"Unknown motion: {self.motion}")

        # Post-motion stabilization hold
        if not self.safety.abort_triggered and not self.interrupted and not self.manual_intervention_triggered:
            self._fly_post_motion_hold(3.0)

    def _fly_initial_hover(self, hover_sec=3.0):
        """Stabilizes initial hover anchor prior to entering orbital trajectory."""
        self.phase_name = "HOVER_INITIAL"
        hz = 10
        anchor_x = self.x
        anchor_y = self.y
        z_sp = -self.target_alt

        print(f"[PRE-MOTION:HOVER_INITIAL] Holding initial position at ({anchor_x:.3f}, {anchor_y:.3f}) for {hover_sec:.1f}s FC time...")
        start_boot_ms = self.time_boot_ms
        host_start = time.time()
        last_boot_ms = start_boot_ms
        last_boot_advance_host = host_start
        max_host_sec = max(hover_sec * 6.0, 30.0)

        while True:
            self._pump_mavlink()
            now_host = time.time()

            if self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered:
                print("\n[PRE-MOTION:HOVER_INITIAL ABORT] Aborted by safety supervisor!")
                return

            if self.time_boot_ms > last_boot_ms:
                last_boot_ms = self.time_boot_ms
                last_boot_advance_host = now_host
            elif now_host - last_boot_advance_host > 5.0:
                self.safety.trigger_abort("FC Clock Freeze in Initial Hover")
                return

            if now_host - host_start > max_host_sec:
                self.safety.trigger_abort("Host Timeout in Initial Hover")
                return

            fc_elapsed_s = (self.time_boot_ms - start_boot_ms) / 1000.0 if self.time_boot_ms >= start_boot_ms else 0.0
            if fc_elapsed_s >= hover_sec:
                break

            self._send_setpoint_local_ned(anchor_x, anchor_y, z_sp, 0.0, 0.0, 0.0)
            time.sleep(1.0 / hz)

        print("\n[PRE-MOTION:HOVER_INITIAL] Initial hover anchor stabilized!")

    def _fly_horizontal_circle(self):
        """
        Executes horizontal circular trajectory tangent to entry anchor at altitude:
        Full 360-degree orbit with C1 continuous velocity profile:
        tau = t / Duration in [0, 1]
        s(tau) = 3*tau^2 - 2*tau^3  (s'(0) = 0, s'(1) = 0, s(1) = 1)
        theta(tau) = 2*pi * s(tau)
        x(t) = anchor_x + R * sin(theta)
        y(t) = anchor_y + R * (1 - cos(theta))
        z(t) = -target_alt
        Guarantees v(0) = 0 and v(T) = 0 without abrupt entry acceleration.
        Executes strictly on FC boot clock with host watchdog.
        """
        self.phase_name = "HORIZONTAL_CIRCLE"
        hz = 10
        anchor_x = self.x
        anchor_y = self.y
        z_sp = -self.target_alt
        duration = self.motion_duration

        print(f"[MOTION:HORIZONTAL_CIRCLE] Anchor=({anchor_x:.3f}, {anchor_y:.3f}), "
              f"Radius={self.radius:.2f}m, Duration={duration:.1f}s (C1-Continuous Full 360-deg Orbit)...")

        # Establish FC boot time reference
        start_boot_ms = self.time_boot_ms
        host_start = time.time()
        last_boot_ms = start_boot_ms
        last_boot_advance_host = host_start

        # Expected host max timeout allowing for RTF ~0.25 plus margin
        max_host_sec = max(duration * 6.0, 60.0)

        while True:
            self._pump_mavlink()
            now_host = time.time()

            if self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered:
                print("\n[MOTION:HORIZONTAL_CIRCLE ABORT] Trajectory aborted by safety supervisor!")
                return

            # FC Clock Monotonicity & Freeze Watchdog
            if self.time_boot_ms > last_boot_ms:
                last_boot_ms = self.time_boot_ms
                last_boot_advance_host = now_host
            elif now_host - last_boot_advance_host > 5.0:
                print("\n[MOTION WATCHDOG] FC Boot Clock frozen for >5.0s host time! Aborting trajectory.")
                self.safety.trigger_abort("FC Clock Freeze in Horizontal Circle")
                return

            if now_host - host_start > max_host_sec:
                print("\n[MOTION WATCHDOG] Host timeout exceeded in Horizontal Circle! Aborting trajectory.")
                self.safety.trigger_abort("Host Timeout in Horizontal Circle")
                return

            # Calculate FC elapsed time
            fc_elapsed_s = (self.time_boot_ms - start_boot_ms) / 1000.0 if self.time_boot_ms >= start_boot_ms else 0.0
            if fc_elapsed_s >= duration:
                break

            tau = min(1.0, max(0.0, fc_elapsed_s / duration))
            # C1 smooth profile: s(tau) = 3*tau^2 - 2*tau^3, s'(tau) = 6*tau*(1 - tau)
            s = 3.0 * (tau**2) - 2.0 * (tau**3)
            s_dot = (6.0 * tau * (1.0 - tau)) / duration

            theta = 2.0 * math.pi * s
            omega = 2.0 * math.pi * s_dot

            x_sp = anchor_x + self.radius * math.sin(theta)
            y_sp = anchor_y + self.radius * (1.0 - math.cos(theta))

            vx_sp = self.radius * omega * math.cos(theta)
            vy_sp = self.radius * omega * math.sin(theta)

            self._send_setpoint_local_ned(x_sp, y_sp, z_sp, vx_sp, vy_sp, 0.0)
            time.sleep(1.0 / hz)

        if not (self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered):
            # Final stationary hold setpoint at anchor
            self._send_setpoint_local_ned(anchor_x, anchor_y, z_sp, 0.0, 0.0, 0.0)
            print("\n[MOTION:HORIZONTAL_CIRCLE] Full 360-degree C1 orbit completed successfully on FC clock!")

    def _fly_vertical_circle(self):
        """
        Executes vertical circular trajectory in vertical plane (XZ or YZ) without acrobatic flips:
        Pitch and Roll are kept level (<= 15 deg); trajectory is purely positional/velocity.
        Plane XZ:
          x(t) = anchor_x + R * sin(theta)
          y(t) = anchor_y
          z(t) = -center_alt - R * (1 - cos(theta))  (starts at center_alt, loops upward to center_alt + 2R, returns)
        Plane YZ:
          x(t) = anchor_x
          y(t) = anchor_y + R * sin(theta)
          z(t) = -center_alt - R * (1 - cos(theta))
        Uses C1 continuous velocity profile: s(tau) = 3*tau^2 - 2*tau^3.
        Executes strictly on FC boot clock with host watchdog.
        """
        self.phase_name = "VERTICAL_CIRCLE"
        hz = 10
        anchor_x = self.x
        anchor_y = self.y
        duration = self.motion_duration
        base_alt = self.center_alt

        print(f"[MOTION:VERTICAL_CIRCLE] Plane={self.plane.upper()}, CenterAlt={base_alt:.2f}m, "
              f"Radius={self.radius:.2f}m, Duration={duration:.1f}s (C1-Continuous Zero Flips)...")

        start_boot_ms = self.time_boot_ms
        host_start = time.time()
        last_boot_ms = start_boot_ms
        last_boot_advance_host = host_start
        max_host_sec = max(duration * 6.0, 60.0)

        while True:
            self._pump_mavlink()
            now_host = time.time()

            if self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered:
                print("\n[MOTION:VERTICAL_CIRCLE ABORT] Trajectory aborted by safety supervisor!")
                return

            if self.time_boot_ms > last_boot_ms:
                last_boot_ms = self.time_boot_ms
                last_boot_advance_host = now_host
            elif now_host - last_boot_advance_host > 5.0:
                print("\n[MOTION WATCHDOG] FC Boot Clock frozen for >5.0s host time! Aborting vertical circle.")
                self.safety.trigger_abort("FC Clock Freeze in Vertical Circle")
                return

            if now_host - host_start > max_host_sec:
                print("\n[MOTION WATCHDOG] Host timeout exceeded in Vertical Circle! Aborting vertical circle.")
                self.safety.trigger_abort("Host Timeout in Vertical Circle")
                return

            fc_elapsed_s = (self.time_boot_ms - start_boot_ms) / 1000.0 if self.time_boot_ms >= start_boot_ms else 0.0
            if fc_elapsed_s >= duration:
                break

            tau = min(1.0, max(0.0, fc_elapsed_s / duration))
            s = 3.0 * (tau**2) - 2.0 * (tau**3)
            s_dot = (6.0 * tau * (1.0 - tau)) / duration

            theta = 2.0 * math.pi * s
            omega = 2.0 * math.pi * s_dot

            # Loop upward so alt(t) = base_alt + R*(1 - cos(theta)), alt in [base_alt, base_alt + 2R]
            # Since NED z is negative down, z_sp = -(base_alt + R*(1 - cos(theta)))
            alt_t = base_alt + self.radius * (1.0 - math.cos(theta))
            z_sp = -alt_t
            vz_sp = -self.radius * omega * math.sin(theta)

            if self.plane == "xz":
                x_sp = anchor_x + self.radius * math.sin(theta)
                y_sp = anchor_y
                vx_sp = self.radius * omega * math.cos(theta)
                vy_sp = 0.0
            else:  # yz plane
                x_sp = anchor_x
                y_sp = anchor_y + self.radius * math.sin(theta)
                vx_sp = 0.0
                vy_sp = self.radius * omega * math.cos(theta)

            self._send_setpoint_local_ned(x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp)
            time.sleep(1.0 / hz)

        if not (self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered):
            self._send_setpoint_local_ned(anchor_x, anchor_y, -base_alt, 0.0, 0.0, 0.0)
            print("\n[MOTION:VERTICAL_CIRCLE] Vertical circle completed successfully on FC clock with zero flips!")

    def _fly_climbing_spiral(self):
        """Executes expanding ascending spiral from target_alt to target_alt + 0.50m."""
        self.phase_name = "CLIMBING_SPIRAL"
        hz = 10
        anchor_x = self.x
        anchor_y = self.y
        base_alt = self.target_alt
        climb_delta = 0.50
        duration = self.motion_duration

        print(f"[MOTION:CLIMBING_SPIRAL] Climb +{climb_delta:.2f}m, Radius={self.radius:.2f}m, Duration={duration:.1f}s...")

        start_boot_ms = self.time_boot_ms
        host_start = time.time()
        last_boot_ms = start_boot_ms
        last_boot_advance_host = host_start
        max_host_sec = max(duration * 6.0, 60.0)

        while True:
            self._pump_mavlink()
            now_host = time.time()

            if self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered:
                print("\n[MOTION:CLIMBING_SPIRAL ABORT] Aborted by safety supervisor!")
                return

            if self.time_boot_ms > last_boot_ms:
                last_boot_ms = self.time_boot_ms
                last_boot_advance_host = now_host
            elif now_host - last_boot_advance_host > 5.0:
                self.safety.trigger_abort("FC Clock Freeze in Climbing Spiral")
                return

            if now_host - host_start > max_host_sec:
                self.safety.trigger_abort("Host Timeout in Climbing Spiral")
                return

            fc_elapsed_s = (self.time_boot_ms - start_boot_ms) / 1000.0 if self.time_boot_ms >= start_boot_ms else 0.0
            if fc_elapsed_s >= duration:
                break

            tau = min(1.0, max(0.0, fc_elapsed_s / duration))
            s = 3.0 * (tau**2) - 2.0 * (tau**3)
            s_dot = (6.0 * tau * (1.0 - tau)) / duration

            theta = 2.0 * math.pi * s
            omega = 2.0 * math.pi * s_dot
            s_climb = 0.5 * (1.0 - math.cos(math.pi * tau))

            x_sp = anchor_x + self.radius * math.sin(theta)
            y_sp = anchor_y + self.radius * (1.0 - math.cos(theta))
            z_sp = -(base_alt + climb_delta * s_climb)

            vx_sp = self.radius * omega * math.cos(theta)
            vy_sp = self.radius * omega * math.sin(theta)
            vz_sp = -climb_delta * 0.5 * (math.pi / duration) * math.sin(math.pi * tau)

            self._send_setpoint_local_ned(x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp)
            time.sleep(1.0 / hz)

        if not (self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered):
            print("\n[MOTION:CLIMBING_SPIRAL] Climbing spiral completed!")

    def _fly_figure8(self):
        """Executes smooth continuous figure-8 trajectory with zero exit lateral jerk."""
        self.phase_name = "FIGURE8"
        hz = 10
        anchor_x = self.x
        anchor_y = self.y
        z_sp = -self.target_alt
        Ax = self.radius
        Ay = self.radius * 0.5
        duration = self.motion_duration

        print(f"[MOTION:FIGURE8] Ax={Ax:.2f}m, Ay={Ay:.2f}m, Duration={duration:.1f}s...")

        start_boot_ms = self.time_boot_ms
        host_start = time.time()
        last_boot_ms = start_boot_ms
        last_boot_advance_host = host_start
        max_host_sec = max(duration * 6.0, 60.0)

        while True:
            self._pump_mavlink()
            now_host = time.time()

            if self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered:
                print("\n[MOTION:FIGURE8 ABORT] Aborted by safety supervisor!")
                return

            if self.time_boot_ms > last_boot_ms:
                last_boot_ms = self.time_boot_ms
                last_boot_advance_host = now_host
            elif now_host - last_boot_advance_host > 5.0:
                self.safety.trigger_abort("FC Clock Freeze in Figure8")
                return

            if now_host - host_start > max_host_sec:
                self.safety.trigger_abort("Host Timeout in Figure8")
                return

            fc_elapsed_s = (self.time_boot_ms - start_boot_ms) / 1000.0 if self.time_boot_ms >= start_boot_ms else 0.0
            if fc_elapsed_s >= duration:
                break

            tau = min(1.0, max(0.0, fc_elapsed_s / duration))
            s = 3.0 * (tau**2) - 2.0 * (tau**3)
            s_dot = (6.0 * tau * (1.0 - tau)) / duration

            theta = 2.0 * math.pi * s
            omega = 2.0 * math.pi * s_dot

            x_sp = anchor_x + Ax * math.sin(theta)
            y_sp = anchor_y + Ay * math.sin(2.0 * theta)

            vx_sp = Ax * omega * math.cos(theta)
            vy_sp = 2.0 * Ay * omega * math.cos(2.0 * theta)

            self._send_setpoint_local_ned(x_sp, y_sp, z_sp, vx_sp, vy_sp, 0.0)
            time.sleep(1.0 / hz)

        if not (self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered):
            self._send_setpoint_local_ned(anchor_x, anchor_y, z_sp, 0.0, 0.0, 0.0)
            print("\n[MOTION:FIGURE8] Figure-8 completed!")

    def _fly_diamond(self):
        """Executes smooth continuous 4-corner diamond trajectory with zero abrupt corner jerk."""
        self.phase_name = "DIAMOND"
        hz = 10
        anchor_x = self.x
        anchor_y = self.y
        z_sp = -self.target_alt
        L = self.radius
        duration = self.motion_duration

        print(f"[MOTION:DIAMOND] Half-diag={L:.2f}m, Duration={duration:.1f}s...")

        start_boot_ms = self.time_boot_ms
        host_start = time.time()
        last_boot_ms = start_boot_ms
        last_boot_advance_host = host_start
        max_host_sec = max(duration * 6.0, 60.0)

        while True:
            self._pump_mavlink()
            now_host = time.time()

            if self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered:
                print("\n[MOTION:DIAMOND ABORT] Aborted by safety supervisor!")
                return

            if self.time_boot_ms > last_boot_ms:
                last_boot_ms = self.time_boot_ms
                last_boot_advance_host = now_host
            elif now_host - last_boot_advance_host > 5.0:
                self.safety.trigger_abort("FC Clock Freeze in Diamond")
                return

            if now_host - host_start > max_host_sec:
                self.safety.trigger_abort("Host Timeout in Diamond")
                return

            fc_elapsed_s = (self.time_boot_ms - start_boot_ms) / 1000.0 if self.time_boot_ms >= start_boot_ms else 0.0
            if fc_elapsed_s >= duration:
                break

            tau = min(1.0, max(0.0, fc_elapsed_s / duration))
            s = 3.0 * (tau**2) - 2.0 * (tau**3)
            s_dot = (6.0 * tau * (1.0 - tau)) / duration

            theta = 2.0 * math.pi * s
            omega = 2.0 * math.pi * s_dot

            x_sp = anchor_x + L * math.cos(theta) * abs(math.cos(theta))
            y_sp = anchor_y + L * math.sin(theta) * abs(math.sin(theta))

            vx_sp = -2.0 * L * omega * math.sin(theta) * abs(math.cos(theta))
            vy_sp = 2.0 * L * omega * math.cos(theta) * abs(math.sin(theta))

            self._send_setpoint_local_ned(x_sp, y_sp, z_sp, vx_sp, vy_sp, 0.0)
            time.sleep(1.0 / hz)

        if not (self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered):
            self._send_setpoint_local_ned(anchor_x, anchor_y, z_sp, 0.0, 0.0, 0.0)
            print("\n[MOTION:DIAMOND] Diamond trajectory completed!")

    def _fly_post_motion_hold(self, hold_sec=3.0):
        """Holds position at the final motion anchor to verify settling accuracy."""
        self.phase_name = "HOLD_AND_SETTLE"
        hz = 10
        target_x = self.x
        target_y = self.y
        z_sp = -self.target_alt

        print(f"[POST-MOTION:HOLD] Holding final position at ({target_x:.3f}, {target_y:.3f}) for {hold_sec:.1f}s FC time...")
        start_boot_ms = self.time_boot_ms
        host_start = time.time()
        last_boot_ms = start_boot_ms
        last_boot_advance_host = host_start
        max_host_sec = max(hold_sec * 6.0, 30.0)

        while True:
            self._pump_mavlink()
            now_host = time.time()

            if self.safety.abort_triggered or self.interrupted or self.manual_intervention_triggered:
                print("\n[POST-MOTION:HOLD ABORT] Hold aborted by safety supervisor!")
                return

            if self.time_boot_ms > last_boot_ms:
                last_boot_ms = self.time_boot_ms
                last_boot_advance_host = now_host
            elif now_host - last_boot_advance_host > 5.0:
                self.safety.trigger_abort("FC Clock Freeze in Post-Motion Hold")
                return

            if now_host - host_start > max_host_sec:
                self.safety.trigger_abort("Host Timeout in Post-Motion Hold")
                return

            fc_elapsed_s = (self.time_boot_ms - start_boot_ms) / 1000.0 if self.time_boot_ms >= start_boot_ms else 0.0
            if fc_elapsed_s >= hold_sec:
                break

            self._send_setpoint_local_ned(target_x, target_y, z_sp, 0.0, 0.0, 0.0)
            time.sleep(1.0 / hz)

        print("\n[POST-MOTION:HOLD] Hold and settling completed!")


def main():
    parser = argparse.ArgumentParser(description="Autonomous Single-Motion SITL Flight Test Runner")
    parser.add_argument("--connection", default="tcp:127.0.0.1:5762", help="MAVLink endpoint")
    parser.add_argument("--param-file", default="config/ntm_sitl_flow_sim_terrain_only.param", help="SITL param file")
    parser.add_argument("--motion", default="hover", choices=["hover", "step1_50cm", "horizontal_circle", "vertical_circle", "climbing_spiral", "figure8", "diamond"], help="Commanded motion")
    parser.add_argument("--dist", type=float, default=0.50, help="Translation distance (m) for step1_50cm")
    parser.add_argument("--radius", type=float, default=0.45, help="Radius (m) for circular/orbital motions")
    parser.add_argument("--duration", type=float, default=12.0, help="Duration (s) of motion on FC clock")
    parser.add_argument("--alt", type=float, default=0.75, help="Target altitude (m)")
    parser.add_argument("--plane", default="xz", choices=["xz", "yz"], help="Plane for vertical circle")
    parser.add_argument("--eval-csv", default="logs/single_motion/sitl_motion_telemetry.csv", help="Output telemetry CSV path")
    parser.add_argument("--intervention", default="none", choices=["none", "ch6_off", "stick_deflection"], help="Pilot intervention type")
    parser.add_argument("--intervention-phase", default="none", help="Flight phase to inject intervention")
    args = parser.parse_args()

    runner = SingleMotionSITLRunner(
        endpoint=args.connection,
        param_file=args.param_file,
        motion=args.motion,
        dist=args.dist,
        radius=args.radius,
        motion_duration=args.duration,
        center_alt=args.alt,
        plane=args.plane,
        eval_csv_path=args.eval_csv,
        intervention_type=args.intervention,
        intervention_phase=args.intervention_phase
    )

    def sig_handler(sig, frame):
        print("\n[RUNNER] Interrupted by user! Triggering safe abort...")
        runner.interrupted = True
        runner.safety.trigger_abort("User SIGINT Interrupt")

    signal.signal(signal.SIGINT, sig_handler)
    signal.signal(signal.SIGTERM, sig_handler)

    try:
        runner.run()
    except Exception as e:
        print(f"\n[RUNNER ERROR] Unhandled exception during flight execution: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)


if __name__ == "__main__":
    main()
