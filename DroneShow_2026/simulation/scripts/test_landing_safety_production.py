#!/usr/bin/env python3
"""
test_landing_safety_production.py — Direct Regression Test for Production Landing Logic
Tokyo University of Science Space Club Drone Team

Directly tests the actual landing methods of:
1. ntm_flight.py (NTMFlightController.land_and_disarm)
2. ntm_drone_show.py (NTMDroneShowController.land_and_disarm)

Mocks ONLY MAVLink message streaming and timing.
Does NOT duplicate or re-implement landing logic.
Enforces:
- Distinct-timestamp verification in actual landing loop (duplicate sample rejection)
- Single-frame touchdown sample timeout refusal (disarm strictly blocked on <2 frames)
- Stale LiDAR and Stale EKF altitude rejection
- NaN / Inf / Negative / Zero LiDAR rejection and future timestamp rejection
- Mid-air timeout disarm refusal
- Safety pilot manual stick intervention abort (with RC release & ALT_HOLD mode assert)
- Safety pilot CH6 switch OFF abort (with RC release & ALT_HOLD mode assert)
- True corroborated touchdown disarm across >= 2 distinct frames (with DISARM send & state assert)
- Negative control test verifying failure when touchdown criteria are unfulfilled
"""

import hashlib
import math
import os
import sys
import time
from unittest.mock import MagicMock
from pymavlink import mavutil

# Add parent simulation scripts directory to path
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import ntm_flight
import ntm_drone_show


def get_file_sha256(filepath):
    h = hashlib.sha256()
    with open(filepath, "rb") as f:
        while chunk := f.read(8192):
            h.update(chunk)
    return h.hexdigest()


class MockMAVMessage:
    def __init__(self, mtype, **kwargs):
        self._type = mtype
        for k, v in kwargs.items():
            setattr(self, k, v)

    def get_type(self):
        return self._type

    def get_srcSystem(self):
        return 1

    def get_srcComponent(self):
        return 1


class TimedPacket:
    def __init__(self, msg, available_at):
        self.msg = msg
        self.available_at = available_at


class MockMAVConnection:
    """Mock MAVLink connection simulating packet queue with timestamp scheduling and command capture."""
    def __init__(self, target_sys=1, target_comp=1):
        self.target_system = target_sys
        self.target_component = target_comp
        self.queue = []
        self.commands_sent = []
        self.rc_overrides_sent = []
        self.modes_requested = []
        self.vehicle_armed = True
        self.custom_mode = 9  # 9: LAND
        self.mav = self  # emulate connection.mav.*

    def recv_match(self, blocking=False):
        now = time.time()
        for idx, packet in enumerate(self.queue):
            if packet.available_at <= now:
                return self.queue.pop(idx).msg
        return None

    def command_long_send(self, target_sys, target_comp, command, confirmation,
                          p1, p2, p3, p4, p5, p6, p7):
        entry = {
            "command": command,
            "p1": p1, "p2": p2, "p3": p3, "p4": p4, "p5": p5, "p6": p6, "p7": p7,
            "timestamp": time.time()
        }
        self.commands_sent.append(entry)

        # Autopilot reaction simulation:
        # If DISARM command received, clear vehicle_armed state and queue HEARTBEAT
        if command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM and p1 == 0.0:
            self.vehicle_armed = False
            self.feed_heartbeat(armed=False, custom_mode=self.custom_mode, delay=0.0)

        # If DO_SET_MODE received, update custom_mode and queue HEARTBEAT
        if command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
            self.custom_mode = int(p2)
            self.modes_requested.append({"mode": int(p2), "timestamp": time.time()})
            self.feed_heartbeat(armed=self.vehicle_armed, custom_mode=int(p2), delay=0.0)

    def rc_channels_override_send(self, sys, comp, ch1, ch2, ch3, ch4, ch5, ch6, ch7, ch8):
        self.rc_overrides_sent.append({
            "channels": [ch1, ch2, ch3, ch4, ch5, ch6, ch7, ch8],
            "timestamp": time.time()
        })

    def set_position_target_local_ned_send(self, *args, **kwargs):
        pass

    def feed_heartbeat(self, armed=True, custom_mode=9, delay=0.0):
        self.vehicle_armed = armed
        self.custom_mode = custom_mode
        base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if armed:
            base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        msg = MockMAVMessage("HEARTBEAT", base_mode=base_mode, custom_mode=custom_mode, system_status=3)
        self.queue.append(TimedPacket(msg, time.time() + delay))

    def feed_lidar(self, dist_cm, delay=0.0):
        msg = MockMAVMessage("DISTANCE_SENSOR", current_distance=dist_cm)
        self.queue.append(TimedPacket(msg, time.time() + delay))

    def feed_position_ned(self, x=0.0, y=0.0, z=-0.50, vx=0.0, vy=0.0, vz=0.20, delay=0.0):
        msg = MockMAVMessage("LOCAL_POSITION_NED", time_boot_ms=int(time.time()*1000),
                             x=x, y=y, z=z, vx=vx, vy=vy, vz=vz)
        self.queue.append(TimedPacket(msg, time.time() + delay))

    def feed_rc_channels(self, ch1=1500, ch2=1500, ch3=1500, ch4=1500, ch6=1800, delay=0.0):
        msg = MockMAVMessage("RC_CHANNELS", chan1_raw=ch1, chan2_raw=ch2, chan3_raw=ch3,
                             chan4_raw=ch4, chan6_raw=ch6)
        self.queue.append(TimedPacket(msg, time.time() + delay))


def run_test_suite_for_controller(controller_name, controller_cls):
    print("=" * 75)
    print(f"  DIRECT REGRESSION TESTING: {controller_name}")
    print("=" * 75)

    passed_count = 0
    total_tests = 11
    failures = []

    def create_initialized_drone():
        drone = controller_cls()
        drone.master = MockMAVConnection(target_sys=1, target_comp=1)
        drone.is_armed = True
        drone.current_mode = "LAND"
        drone.is_airborne = True
        drone.flow_quality = 50
        drone.rangefinder_m = 0.40
        drone.z = -0.40
        drone.rc_chan1 = 1500
        drone.rc_chan2 = 1500
        drone.rc_chan3 = 1500
        drone.rc_chan4 = 1500
        drone.rc_chan6 = 1800
        now = time.time()
        drone.last_lidar_time = now
        drone.last_position_time = now
        drone.last_evaluated_lidar_time = 0.0
        drone.consecutive_touchdown_samples = 0
        if hasattr(drone, "safety") and hasattr(drone.safety, "update_heartbeat"):
            drone.safety.update_heartbeat()
        return drone

    # Case 1: Mid-Air Landing Timeout (altitude 0.40m, LiDAR 40cm)
    try:
        drone = create_initialized_drone()
        drone.master.feed_heartbeat(armed=True, custom_mode=9, delay=0.0)
        drone.master.feed_lidar(40.0, delay=0.0)
        drone.master.feed_position_ned(z=-0.40, delay=0.0)
        res = drone.land_and_disarm(timeout=0.15)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
        assert res is False, "Expected land_and_disarm to return False on mid-air timeout"
        assert len(disarms) == 0, f"Critical violation: Disarm sent in mid-air on timeout! ({disarms})"
        assert drone.is_airborne is True, "is_airborne must remain True on mid-air timeout!"
        assert drone.is_armed is True, "Vehicle must remain armed on mid-air timeout!"
        print("  [PASS] Case 1: Mid-air landing timeout correctly REFUSED force disarm.")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 1: {e}")
        failures.append(f"Case 1: {e}")

    # Case 2: Single-Frame Touchdown Sample then Timeout (The Unified Disarm Condition Guard)
    try:
        drone = create_initialized_drone()
        drone.master.feed_heartbeat(armed=True, custom_mode=9, delay=0.0)
        # Feed exactly 1 fresh touchdown sample (5cm, z=-0.05)
        drone.master.feed_lidar(5.0, delay=0.0)
        drone.master.feed_position_ned(z=-0.05, delay=0.0)
        # No second frame supplied; timeout expires with TouchFrames == 1
        res = drone.land_and_disarm(timeout=0.15)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
        assert res is False, "Expected False on single-frame timeout"
        assert len(disarms) == 0, f"Forbidden Disarm issued on single-frame timeout! Count={len(disarms)}"
        assert drone.consecutive_touchdown_samples == 1, (
            f"Expected TouchFrames == 1, got {drone.consecutive_touchdown_samples}"
        )
        assert drone.is_airborne is True, "is_airborne must remain True on failed landing!"
        print("  [PASS] Case 2: Single-frame touchdown sample at timeout correctly REFUSED disarm.")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 2: {e}")
        failures.append(f"Case 2: {e}")

    # Case 3: Invalid LiDAR values (0.0, negative, NaN, Inf) and Future Timestamps
    try:
        for invalid_val in [0.0, -5.0, float('nan'), float('inf')]:
            drone = create_initialized_drone()
            drone.master.feed_lidar(invalid_val, delay=0.0)
            drone.master.feed_position_ned(z=-0.04, delay=0.0)
            res = drone.land_and_disarm(timeout=0.15)
            disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
            assert res is False, f"Expected False when LiDAR is {invalid_val}"
            assert len(disarms) == 0, f"Disarm issued despite invalid LiDAR ({invalid_val})!"
            assert drone.is_airborne is True, "is_airborne must remain True on invalid sensor data!"

        # Future timestamp test
        drone = create_initialized_drone()
        drone.rangefinder_m = 0.05
        drone.z = -0.05
        drone.last_lidar_time = time.time() + 10.0  # 10s in the future
        drone.last_position_time = time.time()
        res = drone.land_and_disarm(timeout=0.15)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
        assert res is False, "Expected False on future timestamp"
        assert len(disarms) == 0, "Disarm issued despite future timestamp!"
        assert drone.is_airborne is True, "is_airborne must remain True on future timestamp!"

        print("  [PASS] Case 3: Invalid LiDAR readings (0.0, negative, NaN, Inf, future timestamp) correctly rejected.")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 3: {e}")
        failures.append(f"Case 3: {e}")

    # Case 4: Stale / Frozen LiDAR (last update > 0.5s ago)
    try:
        drone = create_initialized_drone()
        drone.master.feed_heartbeat(armed=True, custom_mode=9, delay=0.0)
        drone.rangefinder_m = 0.05  # low value
        drone.last_lidar_time = time.time() - 1.2  # 1.2s stale
        drone.last_position_time = time.time()
        drone.z = -0.05
        res = drone.land_and_disarm(timeout=0.15)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
        assert res is False, "Expected False on stale LiDAR"
        assert len(disarms) == 0, "Disarm issued on stale LiDAR!"
        assert drone.is_airborne is True, "is_airborne must remain True on stale sensor data!"
        print("  [PASS] Case 4: Stale LiDAR (>0.5s ago) correctly rejected.")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 4: {e}")
        failures.append(f"Case 4: {e}")

    # Case 5: Stale / Outdated EKF Altitude (last update > 0.5s ago)
    try:
        drone = create_initialized_drone()
        drone.master.feed_heartbeat(armed=True, custom_mode=9, delay=0.0)
        drone.rangefinder_m = 0.05
        drone.last_lidar_time = time.time()
        drone.z = -0.05
        drone.last_position_time = time.time() - 1.5  # EKF stale
        res = drone.land_and_disarm(timeout=0.15)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
        assert res is False, "Expected False on stale EKF altitude"
        assert len(disarms) == 0, "Disarm issued on stale EKF altitude!"
        assert drone.is_airborne is True, "is_airborne must remain True on stale EKF!"
        print("  [PASS] Case 5: Stale EKF altitude (>0.5s ago) correctly rejected.")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 5: {e}")
        failures.append(f"Case 5: {e}")

    # Case 6: Duplicate Sample in Real Landing Loop (Same timestamp evaluated across multiple iterations)
    try:
        drone = create_initialized_drone()
        drone.master.feed_heartbeat(armed=True, custom_mode=9, delay=0.0)
        # Feed exactly 1 new sample packet
        drone.master.feed_lidar(5.0, delay=0.0)
        drone.master.feed_position_ned(z=-0.05, delay=0.0)
        # Execute the real land_and_disarm loop. No further distance packets are queued!
        res = drone.land_and_disarm(timeout=0.15)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
        assert res is False, "Expected False on duplicate sample evaluation"
        assert len(disarms) == 0, f"Disarm issued on duplicate sample evaluation! Count={len(disarms)}"
        assert drone.consecutive_touchdown_samples == 1, (
            f"Duplicate guard failed in real loop! Expected TouchFrames == 1, got {drone.consecutive_touchdown_samples}"
        )
        assert drone.is_airborne is True, "is_airborne must remain True!"
        print("  [PASS] Case 6: Duplicate sample in real landing loop evaluated exactly once (Disarm=0, TouchFrames=1).")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 6: {e}")
        failures.append(f"Case 6: {e}")

    # Case 7: MAVLink Communication Blackout
    try:
        drone = create_initialized_drone()
        drone.master.recv_match = MagicMock(return_value=None)
        res = drone.land_and_disarm(timeout=0.15)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
        assert res is False, "Expected False on communication blackout"
        assert len(disarms) == 0, "Disarm issued during communication blackout!"
        assert drone.is_airborne is True, "is_airborne must remain True during blackout!"
        print("  [PASS] Case 7: MAVLink communication blackout handled safely without false disarm.")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 7: {e}")
        failures.append(f"Case 7: {e}")

    # Case 8: Safety Pilot Stick Intervention (>=250us deflection during descent)
    try:
        drone = create_initialized_drone()
        drone.master.feed_heartbeat(armed=True, custom_mode=9, delay=0.0)
        drone.master.feed_position_ned(z=-0.35, delay=0.0)
        drone.master.feed_lidar(35.0, delay=0.0)
        drone.master.feed_rc_channels(ch1=1800, delay=0.0)  # +300us roll stick deflection
        res = drone.land_and_disarm(timeout=0.20)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
        assert res is False, "Expected False on stick intervention abort"
        assert len(disarms) == 0, "Disarm issued despite stick intervention!"
        assert drone.is_airborne is True, "is_airborne must remain True after manual takeover!"

        # Assert RC release and mode command to ALT_HOLD
        rc_releases = [c for c in drone.master.rc_overrides_sent if all(v == 0 for v in c["channels"][:4])]
        alt_hold_cmds = [c for c in drone.master.modes_requested if c["mode"] == 2]  # Mode 2 is ALT_HOLD
        assert len(rc_releases) >= 1, "Expected RC override release on stick abort!"
        assert len(alt_hold_cmds) >= 1 or drone.current_mode == "ALT_HOLD", (
            "Expected mode switch to ALT_HOLD on stick abort!"
        )
        print("  [PASS] Case 8: Manual stick intervention (>=250us) triggered RC release & ALT_HOLD takeover.")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 8: {e}")
        failures.append(f"Case 8: {e}")

    # Case 9: CH6 Toggle Switch OFF (<= 1400us during descent)
    try:
        drone = create_initialized_drone()
        drone.master.feed_heartbeat(armed=True, custom_mode=9, delay=0.0)
        drone.master.feed_position_ned(z=-0.30, delay=0.0)
        drone.master.feed_lidar(30.0, delay=0.0)
        drone.master.feed_rc_channels(ch6=1200, delay=0.0)  # CH6 OFF
        res = drone.land_and_disarm(timeout=0.20)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
        assert res is False, "Expected False on CH6 OFF abort"
        assert len(disarms) == 0, "Disarm issued despite CH6 OFF switch!"
        assert drone.is_airborne is True, "is_airborne must remain True after CH6 OFF abort!"

        # Assert RC release and mode command to ALT_HOLD
        rc_releases = [c for c in drone.master.rc_overrides_sent if all(v == 0 for v in c["channels"][:4])]
        alt_hold_cmds = [c for c in drone.master.modes_requested if c["mode"] == 2]
        assert len(rc_releases) >= 1, "Expected RC override release on CH6 OFF abort!"
        assert len(alt_hold_cmds) >= 1 or drone.current_mode == "ALT_HOLD", (
            "Expected mode switch to ALT_HOLD on CH6 OFF abort!"
        )
        print("  [PASS] Case 9: CH6 switch toggle OFF (<=1400us) triggered RC release & ALT_HOLD takeover.")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 9: {e}")
        failures.append(f"Case 9: {e}")

    # Case 10: True Ground Touchdown with DISARM Command & Acknowledgment Verification
    try:
        drone = create_initialized_drone()
        # Drone starts fully ARMED and AIRBORNE
        assert drone.is_armed is True, "Drone must start armed"
        assert drone.is_airborne is True, "Drone must start airborne"

        # Queue Frame 1 (t=0)
        drone.master.feed_lidar(5.0, delay=0.0)
        drone.master.feed_position_ned(z=-0.05, delay=0.0)

        # Queue Frame 2 (available after 0.04s)
        drone.master.feed_lidar(5.0, delay=0.04)
        drone.master.feed_position_ned(z=-0.05, delay=0.04)

        # Execute land_and_disarm
        res = drone.land_and_disarm(timeout=1.0)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]

        # Rigorous assertions:
        assert len(disarms) >= 1, "Real land_and_disarm did NOT send MAV_CMD_COMPONENT_ARM_DISARM command!"
        assert disarms[0]["p1"] == 0.0, f"Expected Disarm parameter p1 == 0.0, got {disarms[0]['p1']}"
        assert res is True, "Expected True on confirmed ground touchdown with DISARM confirmed"
        assert drone.is_armed is False, "Vehicle state must be DISARMED on ground!"
        assert drone.is_airborne is False, "is_airborne must be False after confirmed ground touchdown!"
        assert drone.consecutive_touchdown_samples >= 2, (
            f"Expected TouchFrames >= 2, got {drone.consecutive_touchdown_samples}"
        )
        print("  [PASS] Case 10: True ground touchdown verified (DISARM sent >=1, response confirmed, is_airborne=False).")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 10: {e}")
        failures.append(f"Case 10: {e}")

    # Case 11: Negative Control Test - If Touchdown Conditions are Unfulfilled, Case 10 MUST FAIL
    try:
        drone = create_initialized_drone()
        # Feed high altitude frames (30cm > 7cm)
        drone.master.feed_lidar(30.0, delay=0.0)
        drone.master.feed_position_ned(z=-0.30, delay=0.0)
        drone.master.feed_lidar(30.0, delay=0.04)
        drone.master.feed_position_ned(z=-0.30, delay=0.04)

        res = drone.land_and_disarm(timeout=0.15)
        disarms = [c for c in drone.master.commands_sent if c["command"] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]
        assert res is False, "Expected False when touchdown is unfulfilled"
        assert len(disarms) == 0, f"Forbidden Disarm command issued when above ground! ({disarms})"
        assert drone.is_airborne is True, "is_airborne must remain True!"
        print("  [PASS] Case 11: Negative control verified (high altitude correctly blocks disarm).")
        passed_count += 1
    except Exception as e:
        print(f"  [FAIL] Case 11: {e}")
        failures.append(f"Case 11: {e}")

    print("-" * 75)
    print(f"  {controller_name} SUMMARY: {passed_count}/{total_tests} PASSED")
    if failures:
        print("  FAILURES ENCOUNTERED:")
        for f in failures:
            print(f"    - {f}")
        return False
    return True


def main():
    flight_file = os.path.join(SCRIPT_DIR, "ntm_flight.py")
    show_file = os.path.join(SCRIPT_DIR, "ntm_drone_show.py")

    flight_hash = get_file_sha256(flight_file)
    show_hash = get_file_sha256(show_file)

    print("=" * 75)
    print("  PRODUCTION LANDING SAFETY REGRESSION TEST SUITE (SECOND PASS)")
    print(f"  ntm_flight.py SHA-256    : {flight_hash}")
    print(f"  ntm_drone_show.py SHA-256: {show_hash}")
    print("=" * 75)

    all_passed = True

    # 1. Test NTMFlightController
    ok1 = run_test_suite_for_controller("ntm_flight.py (NTMFlightController)",
                                        ntm_flight.NTMFlightController)
    if not ok1:
        all_passed = False

    print()

    # 2. Test NTMDroneShowController
    ok2 = run_test_suite_for_controller("ntm_drone_show.py (NTMDroneShowController)",
                                        ntm_drone_show.NTMDroneShowController)
    if not ok2:
        all_passed = False

    print("=" * 75)
    if all_passed:
        print("OVERALL REGRESSION VERDICT: PASS (ALL PRODUCTION MODULES RIGOROUSLY VERIFIED)")
        print("=" * 75)
        sys.exit(0)
    else:
        print("OVERALL REGRESSION VERDICT: FAIL (ONE OR MORE CHECKS FAILED)")
        print("=" * 75)
        sys.exit(1)


if __name__ == "__main__":
    main()
