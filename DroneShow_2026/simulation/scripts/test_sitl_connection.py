#!/usr/bin/env python3
"""
test_sitl_connection.py — Verify Non-GPS ArduPilot SITL State & Parameters
Connects to SITL, verifies parameter values, sets EKF origin, and checks EKF3 convergence.
"""

import sys
import time
from pymavlink import mavutil

def verify_sitl():
    endpoints = ["tcp:127.0.0.1:5760", "tcp:127.0.0.1:5762", "udpin:127.0.0.1:14550"]
    master = None
    for ep in endpoints:
        print(f"[TEST] Attempting connection to {ep}...")
        try:
            conn = mavutil.mavlink_connection(ep, autoreconnect=True, timeout=5)
            start_wait = time.time()
            while time.time() - start_wait < 4.0:
                hb = conn.wait_heartbeat(timeout=1.0)
                if hb and hb.get_srcSystem() != 255 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
                    conn.target_system = hb.get_srcSystem()
                    conn.target_component = hb.get_srcComponent()
                    print(f"[TEST] Connected to {ep}! System {conn.target_system}, Component {conn.target_component}")
                    master = conn
                    break
            if master:
                break
        except Exception as e:
            print(f"  Failed {ep}: {e}")

    if not master:
        print("[FAIL] Could not connect to any MAVLink endpoint!")
        sys.exit(1)

    print("\n--- 1. Parameter Audit ---")
    required_params = {
        "GPS1_TYPE": [0.0],
        "EK3_ENABLE": [1.0],
        "AHRS_EKF_TYPE": [3.0],
        "EK3_SRC1_POSXY": [0.0],
        "EK3_SRC1_VELXY": [5.0],
        "EK3_SRC1_POSZ": [1.0, 2.0],
        "EK3_SRC1_YAW": [1.0],
        "EK3_SRC_OPTIONS": [0.0],
        "SIM_FLOW_ENABLE": [1.0],
        "FLOW_TYPE": [10.0],
        "RNGFND1_TYPE": [10.0, 100.0],
        "RNGFND1_ORIENT": [25.0],
        "FS_EKF_ACTION": [0.0, 1.0],
        "RNGFND1_MAX": [2.0, 3.5],
        "RNGFND1_MIN": [0.01, 0.04],
    }

    def get_param(pname, timeout=2.0, retries=3):
        for _ in range(retries):
            while True:
                buffered = master.recv_match(type='PARAM_VALUE', blocking=False)
                if not buffered:
                    break
                if buffered.param_id.strip('\x00') == pname:
                    return buffered.param_value

            master.mav.param_request_read_send(
                master.target_system, master.target_component,
                pname.encode('utf-8'), -1
            )
            t_start = time.time()
            while time.time() - t_start < timeout:
                msg = master.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
                if msg and msg.param_id.strip('\x00') == pname:
                    return msg.param_value
        return None

    param_results = {}
    for pname, expected_list in required_params.items():
        val = get_param(pname)
        if val is None and pname in ["RNGFND1_MAX", "RNGFND1_MIN"]:
            legacy_pname = pname + "_CM"
            legacy_val = get_param(legacy_pname)
            if legacy_val is not None:
                val = legacy_val / 100.0

        is_pass = any(abs(val - ev) < 0.01 for ev in expected_list) if val is not None else False
        param_results[pname] = (val, expected_list, is_pass)
        status = "PASS" if is_pass else "FAIL"
        print(f"  {pname:16}: actual={val} (expected={expected_list}) -> [{status}]")

    print("\n--- 2. Setting EKF Global Origin ---")
    lat, lon, alt = 35.6895, 139.6917, 50.0
    master.mav.set_gps_global_origin_send(
        master.target_system,
        int(lat * 1e7), int(lon * 1e7), int(alt * 1000)
    )
    print(f"  Transmitted SET_GPS_GLOBAL_ORIGIN: Lat={lat}, Lon={lon}, Alt={alt}m")
    time.sleep(1.0)

    print("\n--- 3. Telemetry Stream Audit ---")
    master.mav.request_data_stream_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
    )

    t_start = time.time()
    packet_counts = {}
    ekf_flags_seen = []
    gps_fix_seen = []

    while time.time() - t_start < 4.0:
        msg = master.recv_match(blocking=True, timeout=0.5)
        if not msg:
            continue
        mtype = msg.get_type()
        packet_counts[mtype] = packet_counts.get(mtype, 0) + 1

        if mtype == "EKF_STATUS_REPORT":
            ekf_flags_seen.append(msg.flags)
        elif mtype == "GPS_RAW_INT":
            gps_fix_seen.append(msg.fix_type)

    print(f"  Packets received in 4s window:")
    for k, v in sorted(packet_counts.items()):
        print(f"    {k:25}: {v}")

    # Check GPS fix
    gps_0_pct = True
    if gps_fix_seen:
        if any(f > 0 for f in gps_fix_seen):
            gps_0_pct = False
            print(f"  [FAIL] GPS Fix detected: {set(gps_fix_seen)}")
        else:
            print("  [PASS] GPS_RAW_INT fix_type is 0 for all packets.")
    else:
        print("  [PASS] No GPS_RAW_INT packets emitted (GPS disabled).")

    # Check EKF Flags
    if ekf_flags_seen:
        last_flags = ekf_flags_seen[-1]
        has_pos_horiz_abs = bool(last_flags & 16)
        print(f"  EKF Flags: {last_flags}")
        print(f"    Attitude Valid       (bit 0): {bool(last_flags & 1)}")
        print(f"    Velocity Horiz Valid (bit 1): {bool(last_flags & 2)}")
        print(f"    Velocity Vert Valid  (bit 2): {bool(last_flags & 4)}")
        print(f"    Pos Horiz Rel Valid  (bit 3): {bool(last_flags & 8)}")
        print(f"    Pos Horiz ABS (GPS)  (bit 4): {has_pos_horiz_abs} [Should be False!]")
        if not has_pos_horiz_abs:
            print("  [PASS] EKF3 has zero GPS absolute position aiding!")

    all_params_pass = all(item[2] for item in param_results.values())
    print("\n==========================================================")
    print(f"  OVERALL AUDIT VERDICT: {'PASS' if all_params_pass and gps_0_pct else 'FAIL'}")
    print("==========================================================")
    return all_params_pass and gps_0_pct

if __name__ == "__main__":
    success = verify_sitl()
    sys.exit(0 if success else 1)
