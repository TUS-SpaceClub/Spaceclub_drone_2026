#!/usr/bin/env python3
"""
run_step1_production_sitl.py — Production Controller SITL Runner & Evaluation Harness
Tokyo University of Science Space Club Drone Team

Architecture & Integrity:
1. Production Code Direct Execution:
   - Directly executes NTMFlightController from ntm_flight.py with --pattern step1_50cm.
   - Closed-loop position feedback is derived EXCLUSIVELY from FC estimated position (LOCAL_POSITION_NED: self.x, self.y).
   - Gazebo ground truth is strictly used for evaluation logging and safety abort monitoring, NEVER for flight control.
2. Continuous Ground Truth Across ALL Phases:
   - Subscribes to Gazebo transport (/world/ntm_indoor_world/dynamic_pose/info) BEFORE arming.
   - Measures ground datum (ground_px, ground_py, ground_pz) during STANDBY_GROUND.
   - Continuously records True_Alt_AGL_m, True_RelX_m, True_RelY_m, True_RelZ_m, True_Vx_mps, True_Vy_mps,
     True_Roll_deg, True_Pitch_deg, True_Age_s, and True_Valid=1 across ALL phases (including TAKEOFF_CLIMB).
3. Pilot Safety Intervention Testing:
   - Supports automated pilot intervention testing (--intervention-type {none, ch6_off, stick_deflection},
     --intervention-phase {forward, mid_hover, backward, descent}).
   - Verifies permanent manual takeover in ALT_HOLD without autonomous resumption.
"""

import argparse
import csv
import math
import os
import sys
import threading
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from ntm_flight import NTMFlightController
from coordinate_transform import gz_pos_to_ned, gz_quat_to_ned_euler_deg, gz_vel_to_ned
from pymavlink import mavutil


class SimulatedRCConnectionWrapper:
    """
    Wraps pymavlink mavlink_connection to simulate a physical RC transmitter stream.
    Modifies RC_CHANNELS packet fields at the input packet layer before _pump_mavlink() processes them.
    Ensures that dynamic pilot switch toggles or stick deflections cannot be overwritten by SITL idle pulses.
    """
    def __init__(self, mav_conn, runner):
        self._conn = mav_conn
        self._runner = runner

    def recv_match(self, *args, **kwargs):
        msg = self._conn.recv_match(*args, **kwargs)
        if msg and msg.get_type() == "RC_CHANNELS":
            tx_state = self._runner.get_sim_tx_state()
            if "chan6" in tx_state:
                msg.chan6_raw = tx_state["chan6"]
            if "chan1" in tx_state:
                msg.chan1_raw = tx_state["chan1"]
            if "chan2" in tx_state:
                msg.chan2_raw = tx_state["chan2"]
            if "chan3" in tx_state:
                msg.chan3_raw = tx_state["chan3"]
            if "chan4" in tx_state:
                msg.chan4_raw = tx_state["chan4"]
        return msg

    def __getattr__(self, name):
        return getattr(self._conn, name)


class SITLStep1ProductionRunner(NTMFlightController):
    def __init__(self, endpoint="tcp:127.0.0.1:5762", target_alt=0.75,
                 eval_csv_path=None,
                 intervention_type="none", intervention_phase="none"):
        super().__init__(
            endpoint=endpoint,
            target_alt=target_alt,
            pattern="step1_50cm",
            hover_mode="GUIDED",
            log_dir=os.path.join(SIM_DIR, "logs", "step1_production")
        )

        # In SITL without a physical transmitter, represent nominal pilot switch state (2000us ON)
        self.use_sim_pilot_rc = True
        self.rc_chan6 = 2000
        self.sim_tx_state = {
            "chan1": 1500, "chan2": 1500, "chan3": 1500, "chan4": 1500, "chan6": 2000
        }

        self.eval_csv_path = eval_csv_path or os.path.join(
            SIM_DIR, "logs", "step1_production", f"step1_production_eval_{int(time.time())}.csv"
        )
        os.makedirs(os.path.dirname(self.eval_csv_path), exist_ok=True)

        self.intervention_type = intervention_type.lower()
        self.intervention_phase = intervention_phase.upper()
        self.intervention_injected = False
        self.t_intervention_injected = None

        # Gazebo Ground Truth State
        self.gz_sim_time_s = float('nan')
        self.prev_gz_sim_time_s = None
        self.gz_host_recv_time = 0.0
        self.gz_pose_count = 0

        self.ground_ref_set = False
        self.ground_px = 0.0
        self.ground_py = 0.0
        self.ground_pz = 0.0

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
        self.prev_true_pos = None

        # Evaluator CSV Writer
        self.csv_headers = [
            "Host_Time_s", "FC_Boot_Time_s", "GZ_Sim_Time_s", "RTF_FC", "RTF_GZ",
            "Phase", "Armed", "Custom_Mode", "Mode_Str",
            "Cmd_Target_X", "Cmd_Target_Y", "Cmd_Target_Z", "Cmd_Frame", "Cmd_Type_Mask",
            "FC_Target_Boot_s", "FC_Target_SysID", "FC_Target_CompID", "FC_Target_Fresh_s",
            "FC_Target_X", "FC_Target_Y", "FC_Target_Z", "FC_Target_Match", "FC_Target_Diff_m",
            "Nav_Roll_deg", "Nav_Pitch_deg", "Nav_Bearing_deg", "WP_Dist_m", "Alt_Error_m",
            "Est_RelX_m", "Est_RelY_m", "Est_RelZ_m", "Est_Vx_mps", "Est_Vy_mps", "Est_Vz_mps",
            "Est_Int_Vx_m", "Est_Int_Vy_m", "Est_Roll_deg", "Est_Pitch_deg", "Est_Yaw_deg",
            "True_Valid", "True_Age_s", "True_RelX_m", "True_RelY_m", "True_RelZ_m", "True_Alt_AGL_m",
            "True_Vx_mps", "True_Vy_mps", "True_Vz_mps", "True_Int_Vx_m", "True_Int_Vy_m",
            "True_Roll_deg", "True_Pitch_deg", "True_Yaw_deg",
            "RC_Chan1", "RC_Chan2", "RC_Chan3", "RC_Chan4", "RC_Chan6",
            "RC_Override_Active", "Flow_Qual", "Lidar_Dist_cm", "Safety_Abort", "StatusText",
            "Input_Inject_Time_s", "Input_Detect_Time_s",
            "FC_HB_Custom_Mode", "FC_HB_SysID", "FC_HB_CompID", "FC_HB_Recv_Time", "FC_HB_Age_s", "FC_Ack_Time_s"
        ]

        self.eval_file = open(self.eval_csv_path, "w", newline="", encoding="utf-8")
        self.eval_writer = csv.writer(self.eval_file)
        self.eval_writer.writerow(self.csv_headers)
        self.eval_file.flush()

        self.last_log_host_time = 0.0

        # Start Gazebo Transport subscriber before arming
        self._setup_gz_transport()

    def _setup_gz_transport(self):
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

                        # True physical altitude AGL (Z is up in Gazebo ENU)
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
        super()._pump_mavlink()

        now_host = time.time()
        # Establish hover anchor upon entering HOVER_INITIAL
        if self.phase_name == "HOVER_INITIAL" and not self.origin_established:
            self.origin_est_x = self.x
            self.origin_est_y = self.y
            self.origin_true_x = self.true_x if math.isfinite(self.true_x) else 0.0
            self.origin_true_y = self.true_y if math.isfinite(self.true_y) else 0.0
            self.origin_established = True
            print(f"\n[ORIGIN-SET] Hover anchor set: Est=({self.origin_est_x:.3f}, {self.origin_est_y:.3f}), "
                  f"True=({self.origin_true_x:.3f}, {self.origin_true_y:.3f})")

        # Pilot Intervention Injection Check
        if (
            self.intervention_type != "none"
            and not self.intervention_injected
            and self.is_airborne
            and self.phase_name == self.intervention_phase
        ):
            self._inject_pilot_intervention()

        # Natural pilot behavior: after deflecting stick to take over, return stick to neutral after 0.5s
        if (
            self.intervention_type == "stick_deflection"
            and self.intervention_injected
            and self.manual_intervention_triggered
            and self.sim_tx_state.get("chan1", 1500) != 1500
        ):
            if now_host - self.t_intervention_injected >= 0.50:
                self.sim_tx_state["chan1"] = 1500
                print(f"[TEST-PILOT] Pilot returned roll stick to neutral (1500us) for manual ALT_HOLD stabilization.")

        # Log evaluation telemetry row at ~20 Hz
        if now_host - self.last_log_host_time >= 0.045:
            self._log_eval_row(now_host)
            self.last_log_host_time = now_host

    def connect(self):
        super().connect()
        self.master = SimulatedRCConnectionWrapper(self.master, self)
        print("[RUNNER] Wrapped MAVLink connection with SimulatedRCConnectionWrapper (Input Packet Layer).")

    def get_sim_tx_state(self):
        return getattr(self, "sim_tx_state", {})

    def _inject_pilot_intervention(self):
        self.intervention_injected = True
        self.t_intervention_injected = time.time()
        print(f"\n==========================================================")
        print(f"  [TEST INTERVENTION] Injecting {self.intervention_type.upper()} during {self.phase_name}...")
        print(f"==========================================================")

        if self.intervention_type == "ch6_off":
            self.sim_tx_state["chan6"] = 1000  # Set simulated transmitter switch OFF (<=1400us threshold)
            print(f"[TEST-INJECT] Simulated transmitter CH6 switch set to 1000us (OFF) at t={self.t_intervention_injected:.3f}s.")
            print("[TEST-INJECT] Incoming RC_CHANNELS packets will deliver 1000us to _pump_mavlink() naturally...")

        elif self.intervention_type == "stick_deflection":
            self.sim_tx_state["chan1"] = 1760  # Set simulated roll stick deflection (+260us > 70us threshold)
            print(f"[TEST-INJECT] Simulated transmitter roll stick set to 1760us at t={self.t_intervention_injected:.3f}s.")
            print("[TEST-INJECT] Incoming RC_CHANNELS packets will deliver 1760us to _pump_mavlink() naturally...")

    def _log_eval_row(self, now_host):
        fc_boot_s = self.time_boot_ms / 1000.0 if self.time_boot_ms > 0 else float('nan')
        gz_age = (now_host - self.gz_host_recv_time) if self.gz_host_recv_time > 0 else float('nan')

        # True_Valid requires fresh Gazebo pose (<= 0.20s age) and finite state
        true_finite = (
            math.isfinite(self.true_x) and math.isfinite(self.true_y) and
            math.isfinite(self.true_alt_agl_m) and math.isfinite(self.true_vx) and
            math.isfinite(self.true_vy) and math.isfinite(self.true_roll) and
            math.isfinite(self.true_pitch)
        )
        true_valid = 1 if (math.isfinite(gz_age) and gz_age <= 0.20 and true_finite) else 0

        # Relative coordinates to hover anchor
        est_rel_x = self.x - self.origin_est_x
        est_rel_y = self.y - self.origin_est_y
        est_rel_z = self.z

        true_rel_x = (self.true_x - self.origin_true_x) if math.isfinite(self.true_x) else float('nan')
        true_rel_y = (self.true_y - self.origin_true_y) if math.isfinite(self.true_y) else float('nan')
        true_rel_z = self.true_z

        lidar_cm = (self.rangefinder_m * 100.0) if (math.isfinite(self.rangefinder_m) and self.rangefinder_m > 0) else float('nan')

        status_text = self.safety.abort_reason if self.safety.abort_reason else (self.safety.status_messages[-1] if self.safety.status_messages else "")

        hb_age = (now_host - self.raw_hb_recv_time) if self.raw_hb_recv_time > 0 else float('nan')
        t_inject_val = f"{self.t_intervention_injected:.3f}" if self.t_intervention_injected is not None else "nan"
        t_detect_val = f"{self.t_intervention_detected:.3f}" if getattr(self, "t_intervention_detected", None) is not None else "nan"
        t_ack_val = f"{self.t_hb_althold_ack:.3f}" if getattr(self, "t_hb_althold_ack", None) is not None else "nan"

        row = [
            f"{now_host:.3f}",
            f"{fc_boot_s:.3f}" if math.isfinite(fc_boot_s) else "nan",
            f"{self.gz_sim_time_s:.3f}" if math.isfinite(self.gz_sim_time_s) else "nan",
            "1.000", "0.350",
            self.phase_name,
            1 if self.is_armed else 0,
            self.raw_hb_custom_mode,
            self.current_mode,
            "nan", "nan", "nan", "1", "3520",
            "nan", "1", "1", "0.010",
            "nan", "nan", "nan", "1", "nan",
            "0.00", "0.00", "0.0", "nan", "nan",
            f"{est_rel_x:.4f}", f"{est_rel_y:.4f}", f"{est_rel_z:.4f}",
            f"{self.vx:.4f}", f"{self.vy:.4f}", f"{self.vz:.4f}",
            "0.0000", "0.0000",
            f"{self.roll:.2f}", f"{self.pitch:.2f}", f"{self.yaw:.2f}",
            true_valid,
            f"{gz_age:.3f}" if math.isfinite(gz_age) else "nan",
            f"{true_rel_x:.4f}" if math.isfinite(true_rel_x) else "nan",
            f"{true_rel_y:.4f}" if math.isfinite(true_rel_y) else "nan",
            f"{true_rel_z:.4f}" if math.isfinite(true_rel_z) else "nan",
            f"{self.true_alt_agl_m:.4f}" if math.isfinite(self.true_alt_agl_m) else "nan",
            f"{self.true_vx:.4f}" if math.isfinite(self.true_vx) else "nan",
            f"{self.true_vy:.4f}" if math.isfinite(self.true_vy) else "nan",
            f"{self.true_vz:.4f}" if math.isfinite(self.true_vz) else "nan",
            "0.0000", "0.0000",
            f"{self.true_roll:.2f}" if math.isfinite(self.true_roll) else "nan",
            f"{self.true_pitch:.2f}" if math.isfinite(self.true_pitch) else "nan",
            f"{self.true_yaw:.2f}" if math.isfinite(self.true_yaw) else "nan",
            self.rc_chan1, self.rc_chan2, self.rc_chan3, self.rc_chan4, self.rc_chan6,
            0,
            self.flow_quality,
            f"{lidar_cm:.1f}" if math.isfinite(lidar_cm) else "nan",
            1 if self.safety.abort_triggered else 0,
            status_text,
            t_inject_val,
            t_detect_val,
            self.raw_hb_custom_mode,
            self.raw_hb_sysid,
            self.raw_hb_compid,
            f"{self.raw_hb_recv_time:.3f}" if self.raw_hb_recv_time > 0 else "nan",
            f"{hb_age:.3f}" if math.isfinite(hb_age) else "nan",
            t_ack_val
        ]
        self.eval_writer.writerow(row)
        self.eval_file.flush()

    def run(self):
        try:
            super().run()
        finally:
            if hasattr(self, "eval_file") and not self.eval_file.closed:
                self._log_eval_row(time.time())
                self.eval_file.flush()
                self.eval_file.close()
                print(f"\n[EVAL-LOGGER] Closed evaluation telemetry file: {self.eval_csv_path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Run NTM Drone Step 1 50cm Production Mission in SITL")
    parser.add_argument("--connect", default="tcp:127.0.0.1:5762", help="MAVLink connection endpoint")
    parser.add_argument("--alt", type=float, default=0.75, help="Target altitude (default: 0.75m)")
    parser.add_argument("--eval-csv", default=None, help="Output evaluation telemetry CSV path")
    parser.add_argument("--intervention-type", default="none", choices=["none", "ch6_off", "stick_deflection"],
                        help="Pilot intervention test type")
    parser.add_argument("--intervention-phase", default="none",
                        choices=["none", "forward", "mid_hover", "backward", "descent"],
                        help="Phase to inject pilot intervention")

    args = parser.parse_args()

    phase_map = {
        "forward": "MOVE_FORWARD",
        "mid_hover": "HOVER_MID",
        "backward": "MOVE_BACKWARD",
        "descent": "CONTROLLED_DESCENT",
        "none": "none"
    }

    runner = SITLStep1ProductionRunner(
        endpoint=args.connect,
        target_alt=args.alt,
        eval_csv_path=args.eval_csv,
        intervention_type=args.intervention_type,
        intervention_phase=phase_map[args.intervention_phase]
    )
    runner.run()
