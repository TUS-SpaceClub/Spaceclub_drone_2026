#!/usr/bin/env python3
"""
test_probe.py — MAVLink Sensor & Parameter Diagnostic Probe for NTM Drone SITL
Tokyo University of Science Space Club Drone Team

Checks:
1. Active ArduPilot parameters via PARAM_REQUEST_READ:
   FLOW_TYPE, SIM_FLOW_ENABLE, FLOW_ORIENT_YAW, FLOW_FXSCALER, FLOW_FYSCALER,
   RNGFND1_TYPE, GPS1_TYPE, SIM_GPS_DISABLE, EK3_SRC1_POSXY, EK3_SRC1_VELXY,
   EK3_SRC1_POSZ, EK3_SRC1_YAW
2. Live stream rates & samples for DISTANCE_SENSOR, RANGEFINDER, OPTICAL_FLOW, EKF_STATUS_REPORT
3. Automatic diagnosis & PARAM_SET auto-remediation if stale eeprom.bin parameters
   (e.g. FLOW_TYPE=7, RNGFND1_TYPE=32, GPS1_TYPE=1) are detected.
"""

import argparse
import sys
import time
from pymavlink import mavutil

EXPECTED_PARAMS = {
    "FLOW_TYPE": (10.0, "SITL internal optical flow backend (7 = real hardware MSP, causes 0 OPTICAL_FLOW in SITL)"),
    "SIM_FLOW_ENABLE": (1.0, "Enable SITL simulated optical flow engine"),
    "FLOW_ORIENT_YAW": (0.0, "SITL optical flow yaw alignment (0 for SITL body frame)"),
    "FLOW_FXSCALER": (0.0, "SITL optical flow X scale (0 for SITL default)"),
    "FLOW_FYSCALER": (0.0, "SITL optical flow Y scale (0 for SITL default)"),
    "RNGFND1_TYPE": (100.0, "SITL downward rangefinder backend (32 = real hardware MSP, causes 0 DISTANCE_SENSOR in SITL)"),
    "GPS1_TYPE": (0.0, "Disable primary GPS (1 = GPS enabled, causes EKF flags=895 with pos_horiz_abs bit 16 set)"),
    "SIM_GPS_DISABLE": (1.0, "Disable SITL GPS simulator"),
    "EK3_SRC1_POSXY": (0.0, "0 = None (Non-GPS horizontal position dead-reckoned from optical flow velocity)"),
    "EK3_SRC1_VELXY": (5.0, "5 = OpticalFlow horizontal velocity fusion"),
    "EK3_SRC1_POSZ": (2.0, "2 = RangeFinder primary vertical height reference"),
    "EK3_SRC1_YAW": (0.0, "0 = None (Compass-free gyro yaw integration)"),
}


def query_parameters(master, param_names, timeout=5.0):
    """Queries specific parameters from ArduPilot via PARAM_REQUEST_READ."""
    results = {}
    for name in param_names:
        master.mav.param_request_read_send(
            master.target_system,
            master.target_component,
            name.encode("ascii"),
            -1,
        )
        time.sleep(0.02)

    t_start = time.time()
    while time.time() - t_start < timeout and len(results) < len(param_names):
        msg = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.3)
        if msg:
            pid = msg.param_id.rstrip("\x00").strip()
            if pid in param_names:
                results[pid] = float(msg.param_value)

    # Retry once for any missing parameters
    missing = [p for p in param_names if p not in results]
    if missing:
        for name in missing:
            master.mav.param_request_read_send(
                master.target_system,
                master.target_component,
                name.encode("ascii"),
                -1,
            )
            time.sleep(0.03)
        t_retry = time.time()
        while time.time() - t_retry < 2.0 and len(results) < len(param_names):
            msg = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.3)
            if msg:
                pid = msg.param_id.rstrip("\x00").strip()
                if pid in param_names:
                    results[pid] = float(msg.param_value)

    return results


def set_parameter(master, name, value):
    """Sends PARAM_SET to update an ArduPilot parameter in EEPROM."""
    master.mav.param_set_send(
        master.target_system,
        master.target_component,
        name.encode("ascii"),
        float(value),
        mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
    )


def decode_ekf_flags(flags):
    """Returns human-readable breakdown of EKF_STATUS_REPORT flags."""
    bits = [
        (1, "attitude"),
        (2, "vel_horiz(Flow)"),
        (4, "vel_vert"),
        (8, "pos_horiz_rel(Flow)"),
        (16, "pos_horiz_abs(GPS!)"),
        (32, "pos_vert_abs"),
        (64, "pos_vert_agl(Lidar)"),
        (128, "const_pos_mode"),
        (256, "pred_pos_horiz_rel"),
        (512, "pred_pos_horiz_abs(GPS!)"),
    ]
    active = [label for bit, label in bits if flags & bit]
    return ", ".join(active) if active else "NONE"


def main():
    parser = argparse.ArgumentParser(description="MAVLink Sensor & Parameter Diagnostic Probe")
    parser.add_argument("--connect", default="tcp:127.0.0.1:5762", help="MAVLink endpoint (default: tcp:127.0.0.1:5762)")
    parser.add_argument("--no-fix", action="store_true", help="Do not auto-apply PARAM_SET fixes when mismatched parameters are detected")
    args = parser.parse_args()

    print(f"[PROBE] Connecting to {args.connect}...")
    master = mavutil.mavlink_connection(args.connect, autoreconnect=True)

    hb = None
    t0 = time.time()
    while time.time() - t0 < 10.0:
        msg = master.wait_heartbeat(timeout=2.0)
        if msg and msg.get_srcSystem() != 255 and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
            hb = msg
            master.target_system = msg.get_srcSystem()
            master.target_component = msg.get_srcComponent()
            break

    if not hb:
        print("[PROBE ERROR] No vehicle heartbeat received within 10s!")
        sys.exit(1)

    print(f"[PROBE] Heartbeat from sys {master.target_system}, comp {master.target_component}")

    # 1. Query critical ArduPilot parameters via PARAM_REQUEST_READ
    print("\n[PROBE] Reading ArduPilot sensor & EKF3 parameters via PARAM_REQUEST_READ...")
    param_values = query_parameters(master, list(EXPECTED_PARAMS.keys()), timeout=4.0)

    mismatches = []
    print("=" * 86)
    print(f"  {'PARAMETER':<18} | {'ACTUAL':<10} | {'EXPECTED':<10} | {'STATUS'}")
    print("-" * 86)
    for name, (expected_val, desc) in EXPECTED_PARAMS.items():
        actual_val = param_values.get(name, None)
        if actual_val is None:
            status = "MISSING (No response)"
            mismatches.append((name, actual_val, expected_val, desc))
            actual_str = "N/A"
        elif abs(actual_val - expected_val) > 1e-3:
            status = f"MISMATCH! -> {desc}"
            mismatches.append((name, actual_val, expected_val, desc))
            actual_str = f"{actual_val:g}"
        else:
            status = "OK"
            actual_str = f"{actual_val:g}"
        print(f"  {name:<18} | {actual_str:<10} | {expected_val:<10g} | {status}")
    print("=" * 86)

    # 2. Request streams and message intervals
    master.mav.request_data_stream_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        10,
        1,
    )

    # Request DISTANCE_SENSOR (132) and OPTICAL_FLOW (100) at 10 Hz (100000 us)
    for msg_id in (132, 100):
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            msg_id,
            100000,
            0,
            0,
            0,
            0,
            0,
        )

    # 3. Listen for 5 seconds
    print("\n[PROBE] Listening for sensor streams for 5.0 seconds...")
    t_start = time.time()
    msg_types = set()
    dist_msgs = []
    flow_msgs = []
    ekf_msgs = []

    while time.time() - t_start < 5.0:
        msg = master.recv_match(blocking=True, timeout=0.5)
        if msg:
            if msg.get_srcSystem() != master.target_system:
                continue
            mtype = msg.get_type()
            msg_types.add(mtype)
            if mtype in ("DISTANCE_SENSOR", "RANGEFINDER"):
                dist_msgs.append(msg)
            elif mtype == "OPTICAL_FLOW":
                flow_msgs.append(msg)
            elif mtype == "EKF_STATUS_REPORT":
                ekf_msgs.append(msg)

    print("[PROBE] Received message types:", sorted(list(msg_types)))
    print(f"[PROBE] DISTANCE_SENSOR/RANGEFINDER count: {len(dist_msgs)}")
    if dist_msgs:
        print(f"  Sample: {dist_msgs[-1]}")
    print(f"[PROBE] OPTICAL_FLOW count: {len(flow_msgs)}")
    if flow_msgs:
        print(f"  Sample: {flow_msgs[-1]}")
    print(f"[PROBE] EKF_STATUS_REPORT count: {len(ekf_msgs)}")
    if ekf_msgs:
        last_ekf = ekf_msgs[-1]
        print(f"  Sample: {last_ekf}")
        print(f"  Decoded EKF flags ({last_ekf.flags}): {decode_ekf_flags(last_ekf.flags)}")

    # 4. Root-Cause Diagnosis & Auto-Remediation
    if mismatches or len(flow_msgs) == 0 or len(dist_msgs) == 0:
        print("\n" + "!" * 86)
        print("  [WARNING] SENSOR PIPELINE / PARAMETER MISMATCH DETECTED!")
        print("!" * 86)
        for name, actual_val, expected_val, desc in mismatches:
            print(f"  * {name} is {actual_val} (expected {expected_val:g}): {desc}")

        if not args.no_fix and mismatches:
            print("\n  [AUTO-FIX] Applying expected SITL parameters via MAVLink PARAM_SET...")
            for name, actual_val, expected_val, _ in mismatches:
                set_parameter(master, name, expected_val)
                time.sleep(0.05)
            print("  [AUTO-FIX] PARAM_SET commands sent to ArduPilot.")

        print("\n  [HOW TO RESOLVE PERMANENTLY]")
        print("  ArduPilot caches parameters in 'eeprom.bin' and initializes sensor backends")
        print("  (FLOW_TYPE=10, RNGFND1_TYPE=100, GPS1_TYPE=0) ONLY at boot time.")
        print("  Please delete stale 'eeprom.bin' files and restart the simulation:")
        print("    1. find . -name 'eeprom.bin' -delete")
        print("    2. git pull  # ensure config/ntm_sitl_flow.param & scripts/start_sitl_gazebo.sh are up to date")
        print("    3. bash scripts/start_sitl_gazebo.sh --headless")
        print("!" * 86)
        sys.exit(1)
    else:
        print("\n[PROBE] ALL SENSOR PARAMETERS AND TELEMETRY STREAMS VERIFIED OK!")
        sys.exit(0)


if __name__ == "__main__":
    main()
