#!/usr/bin/env python3
"""
run_sitl_fault_injection.py
Live In-Flight Sensor and Communication Fault Injection Runner in SITL
Tokyo University of Science Space Club Drone Team

Simulates real-world hardware failures during active flight:
  1. Optical Flow Dropout / Smear (Flow quality drops < 20 for > 2.0s)
  2. Downward LiDAR Blackout (Distance drops to 0cm for > 3.0s)
  3. MAVLink Telemetry Blackout (Heartbeat loss for > 5.0s)

Validates that the production Safety Supervisor:
  - Detects the fault within strict watchdog bounds
  - Aborts autonomous guidance and commands emergency controlled landing (LAND)
  - Refuses premature mid-air motor disarm
  - Touchdowns safely on the ground and disarms motors
"""

import os
import sys
import time
import math
import argparse

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from run_step1_production_sitl import SITLStep1ProductionRunner
from pymavlink import mavutil


class FaultInjectionConnectionWrapper:
    """
    Wraps MAVLink connection to inject hardware faults at the socket message layer.
    """
    def __init__(self, mav_conn, runner):
        self._conn = mav_conn
        self._runner = runner

    def recv_match(self, *args, **kwargs):
        msg = self._conn.recv_match(*args, **kwargs)
        if not msg:
            return None

        mtype = msg.get_type()

        # Fault Injection Layer
        if self._runner.fault_active:
            if self._runner.fault_type == "flow_drop" and mtype == "OPTICAL_FLOW":
                # Smear/darkness: quality drops to 5 (threshold < 20)
                msg.quality = 5
                msg.flow_comp_m_x = 0.0
                msg.flow_comp_m_y = 0.0
            elif self._runner.fault_type == "lidar_drop" and mtype == "DISTANCE_SENSOR":
                # Hardware drop: reading 1cm (<= 0.01m out-of-bounds threshold)
                msg.current_distance = 1
            elif self._runner.fault_type == "comms_blackout" and mtype == "HEARTBEAT":
                # Complete RF link loss: suppress heartbeats
                return None

        # Simulated RC baseline
        if mtype == "RC_CHANNELS":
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


class SITLFaultInjectionRunner(SITLStep1ProductionRunner):
    def __init__(self, endpoint="tcp:127.0.0.1:5762", target_alt=0.75,
                 eval_csv_path=None, fault_type="flow_drop", fault_phase="HOVER_MID"):
        super().__init__(
            endpoint=endpoint,
            target_alt=target_alt,
            eval_csv_path=eval_csv_path,
            intervention_type="none",
            intervention_phase="none"
        )
        self.fault_type = fault_type.lower()
        self.fault_phase = fault_phase.upper()
        self.fault_active = False
        self.fault_injected = False
        self.t_fault_injected = None
        self.t_fault_detected = None

    def connect(self):
        super().connect()
        # Wrap connection with FaultInjectionConnectionWrapper
        self.master = FaultInjectionConnectionWrapper(self.master, self)
        print(f"[RUNNER] Wrapped MAVLink connection with FaultInjectionConnectionWrapper (Fault: {self.fault_type}).")

    def _pump_mavlink(self):
        super()._pump_mavlink()

        now_host = time.time()

        # Check for fault injection condition
        if (
            not self.fault_injected
            and self.is_airborne
            and self.phase_name == self.fault_phase
        ):
            self.fault_injected = True
            self.fault_active = True
            self.t_fault_injected = now_host
            print(f"\n========================================================")
            print(f"  [LIVE FAULT INJECTION] Injecting '{self.fault_type.upper()}' during {self.phase_name}!")
            print(f"  Host Time: {self.t_fault_injected:.3f}s")
            print(f"========================================================")

        # Record detection timestamp upon safety supervisor abort
        if self.fault_active and self.safety.abort_triggered and self.t_fault_detected is None:
            self.t_fault_detected = now_host
            print(f"\n[FAULT-DETECTED] Safety supervisor aborted mission at t={self.t_fault_detected:.3f}s!")
            print(f"  Reason: {self.safety.abort_reason}")
            print(f"  Detection Latency: {(self.t_fault_detected - self.t_fault_injected):.3f}s")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Live SITL Hardware Fault Injection Flight Runner")
    parser.add_argument("--connect", default="tcp:127.0.0.1:5762", help="MAVLink connection endpoint")
    parser.add_argument("--alt", type=float, default=0.75, help="Target altitude (default: 0.75m)")
    parser.add_argument("--eval-csv", default=None, help="Output evaluation telemetry CSV path")
    parser.add_argument("--fault-type", default="flow_drop", choices=["flow_drop", "lidar_drop", "comms_blackout"],
                        help="Hardware failure type to inject dynamically in flight")
    parser.add_argument("--fault-phase", default="HOVER_MID",
                        help="Flight phase to inject failure (e.g. HOVER_INITIAL, MOVE_FORWARD, HOVER_MID)")

    args = parser.parse_args()

    phase_map = {
        "forward": "MOVE_FORWARD",
        "mid_hover": "HOVER_MID",
        "initial_hover": "HOVER_INITIAL",
        "backward": "MOVE_BACKWARD",
        "descent": "CONTROLLED_DESCENT"
    }
    actual_phase = phase_map.get(args.fault_phase.lower(), args.fault_phase.upper())

    runner = SITLFaultInjectionRunner(
        endpoint=args.connect,
        target_alt=args.alt,
        eval_csv_path=args.eval_csv,
        fault_type=args.fault_type,
        fault_phase=actual_phase
    )
    runner.run()
