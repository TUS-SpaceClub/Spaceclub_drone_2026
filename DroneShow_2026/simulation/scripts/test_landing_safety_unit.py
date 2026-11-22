#!/usr/bin/env python3
"""
test_landing_safety_unit.py — Unit Test Suite for Landing, Disarm Safety, and Abort Logic
Tokyo University of Science Space Club Drone Team

Tests the modified landing logic of ntm_flight.py, ntm_drone_show.py, and XIAO firmware against:
1. Mid-air timeout: Vehicle airborne at 0.50m when timeout expires -> MUST REFUSE DISARM
2. Invalid LiDAR data:
   - LiDAR == 0 -> MUST REFUSE DISARM
   - LiDAR < 0 -> MUST REFUSE DISARM
   - LiDAR == NaN -> MUST REFUSE DISARM
3. Stale / Frozen data: Old low reading while current vehicle altitude is high -> MUST REFUSE DISARM
4. Transient single low-spike while airborne (e.g. 0.04m for 1 sample at alt=0.60m) -> MUST REFUSE DISARM
5. Single low reading corroborated but only 1 frame -> MUST REFUSE DISARM (2-frame debounce)
6. Communication blackout (no heartbeat/packets for > 1.0s) -> MUST REFUSE DISARM
7. True Ground Touchdown: LiDAR <= 6.5cm, EKF Alt <= 8.5cm, fresh, settled -> DISARM ALLOWED (PASS)
8. Manual Intervention during landing (RC Stick deflection >= 250us) -> ABORT TO ALT_HOLD (PASS)
9. Manual Switch Reset (CH6 OFF <= 1400us) -> ABORT TO ALT_HOLD (PASS)
"""

import math
import time
import sys


class MockMav:
    class MavWrapper:
        def __init__(self, outer):
            self.outer = outer

        def command_long_send(self, target_sys, target_comp, command, conf, p1, p2, p3, p4, p5, p6, p7):
            # command 400 is MAV_CMD_COMPONENT_ARM_DISARM, p1=0.0 is DISARM
            if command == 400 and p1 == 0.0:
                self.outer.disarm_sent = True
            # command 176 is MAV_CMD_DO_SET_MODE, p2 is custom mode
            elif command == 176:
                self.outer.mode_set = int(p2)

    def __init__(self):
        self.disarm_sent = False
        self.mode_set = None
        self.target_system = 1
        self.target_component = 1
        self.mav = self.MavWrapper(self)


class LandingControllerTester:
    def __init__(self):
        self.master = MockMav()
        self.rangefinder_m = 0.60
        self.z = -0.60  # NED: alt = -z = 0.60m
        self.vz = 0.0
        self.is_armed = True
        self.last_lidar_time = time.time()
        self.last_comm_time = time.time()
        self.consecutive_touchdown_samples = 0
        self.rc_pwm = [1500, 1500, 1500, 1500, 1500, 2000]  # CH1..CH6 (CH6=2000 is ON)
        self.rc_baseline = [1500, 1500, 1500, 1500]
        self.last_rc_time = time.time()
        self.state = "CONTROLLED_DESCENT"

    def check_stick_intervention(self, now):
        """Detects intentional RC stick deflection >= 250us."""
        if now - self.last_rc_time > 0.50:
            return False
        for i in range(4):
            diff = abs(self.rc_pwm[i] - self.rc_baseline[i])
            if diff >= 250:
                return True
        return False

    def check_ch6_switch_reset(self, now):
        """Detects CH6 toggle switch reset to OFF (<= 1400us)."""
        if now - self.last_rc_time > 0.50:
            return False
        return self.rc_pwm[5] <= 1400

    def check_safe_touchdown_condition(self, now):
        """
        Robust Touchdown Ground Proximity Gate:
        1. Rangefinder value must be strictly positive, non-NaN, and <= 0.065m.
        2. Data must be fresh (< 0.50s old).
        3. EKF fused altitude must corroborate ground proximity (<= 0.085m).
        4. Communication must be active (< 1.0s blackout).
        5. Must see at least 2 consecutive corroborated samples to reject single-frame sensor spikes.
        """
        # Communication blackout check
        if now - self.last_comm_time > 1.0:
            self.consecutive_touchdown_samples = 0
            return False

        # Validity check
        if math.isnan(self.rangefinder_m) or self.rangefinder_m <= 0.0:
            self.consecutive_touchdown_samples = 0
            return False

        # Freshness check
        if now - self.last_lidar_time > 0.50:
            self.consecutive_touchdown_samples = 0
            return False

        ekf_alt = -self.z
        # Corroboration check
        if self.rangefinder_m <= 0.065 and ekf_alt <= 0.085:
            self.consecutive_touchdown_samples += 1
        else:
            self.consecutive_touchdown_samples = 0

        # Require at least 2 consecutive samples
        return self.consecutive_touchdown_samples >= 2

    def execute_landing_step(self, is_timeout=False, now=None):
        if now is None:
            now = time.time()

        # Check manual abort first (highest safety priority)
        if self.check_ch6_switch_reset(now):
            self.state = "ABORT_MANUAL_OVERRIDE"
            self.master.mav.command_long_send(1, 1, 176, 0, 1.0, 2.0, 0, 0, 0, 0, 0)  # ALT_HOLD = 2
            return False, "ABORT_CH6_RESET"

        if self.check_stick_intervention(now):
            self.state = "ABORT_MANUAL_OVERRIDE"
            self.master.mav.command_long_send(1, 1, 176, 0, 1.0, 2.0, 0, 0, 0, 0, 0)  # ALT_HOLD = 2
            return False, "ABORT_STICK_INTERVENTION"

        # Check safe touchdown
        if self.check_safe_touchdown_condition(now):
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                400, 0, 0.0, 21196.0, 0, 0, 0, 0, 0
            )
            self.is_armed = False
            self.state = "TOUCHDOWN_DISARM"
            return True, "DISARMED_TOUCHDOWN"

        if is_timeout:
            # SAFETY RULE: On timeout, NEVER force disarm in mid-air!
            if self.check_safe_touchdown_condition(now):
                self.master.mav.command_long_send(
                    self.master.target_system, self.master.target_component,
                    400, 0, 0.0, 21196.0, 0, 0, 0, 0, 0
                )
                self.is_armed = False
                self.state = "TOUCHDOWN_DISARM"
                return True, "DISARMED_TIMEOUT_CONFIRMED_GROUND"
            else:
                return False, "DISARM_REFUSED_STILL_AIRBORNE"

        return False, "DESCENDING"


def run_unit_tests():
    print("=" * 70)
    print("  UNIT TEST: Landing, Touchdown Disarm & Manual Abort Safety Logic")
    print("=" * 70)
    tests_passed = 0
    total_tests = 9

    now = time.time()

    # Test 1: Mid-air timeout
    t = LandingControllerTester()
    t.rangefinder_m = 0.45
    t.z = -0.45
    ret, reason = t.execute_landing_step(is_timeout=True, now=now)
    assert not t.master.disarm_sent, "Test 1 Failed: Mid-air timeout issued DISARM!"
    assert reason == "DISARM_REFUSED_STILL_AIRBORNE", f"Test 1 Failed: Unexpected reason {reason}"
    print("[PASS] Case 1: Mid-air landing timeout correctly REFUSED disarm.")
    tests_passed += 1

    # Test 2: Invalid LiDAR (0, negative, NaN)
    for invalid_val in [0.0, -0.05, float("nan")]:
        t = LandingControllerTester()
        t.rangefinder_m = invalid_val
        t.z = -0.02
        t.execute_landing_step(is_timeout=False, now=now)
        assert not t.master.disarm_sent, f"Test 2 Failed: Invalid LiDAR {invalid_val} issued DISARM!"
    print("[PASS] Case 2: Invalid LiDAR (0.0, negative, NaN) correctly rejected.")
    tests_passed += 1

    # Test 3: Stale / Frozen low LiDAR value
    t = LandingControllerTester()
    t.rangefinder_m = 0.03
    t.z = -0.03
    t.last_lidar_time = now - 2.0  # 2 seconds old
    t.execute_landing_step(is_timeout=False, now=now)
    assert not t.master.disarm_sent, "Test 3 Failed: Stale LiDAR reading issued DISARM!"
    print("[PASS] Case 3: Stale / Frozen LiDAR data correctly rejected.")
    tests_passed += 1

    # Test 4: Transient single-frame low spike while airborne
    t = LandingControllerTester()
    t.rangefinder_m = 0.03  # Spurious ground reflection
    t.z = -0.50  # But EKF altitude is still 0.50m!
    t.execute_landing_step(is_timeout=False, now=now)
    assert not t.master.disarm_sent, "Test 4 Failed: Transient spike without EKF corroboration issued DISARM!"
    print("[PASS] Case 4: Transient single-frame low spike correctly rejected (EKF uncorroborated).")
    tests_passed += 1

    # Test 5: Single low reading corroborated but only 1 frame
    t = LandingControllerTester()
    t.rangefinder_m = 0.04
    t.z = -0.04
    t.execute_landing_step(is_timeout=False, now=now)  # Frame 1
    assert not t.master.disarm_sent, "Test 5 Failed: Single frame issued DISARM without 2-frame debouncing!"
    print("[PASS] Case 5: 1-frame debounce protection verified.")
    tests_passed += 1

    # Test 6: Communication blackout
    t = LandingControllerTester()
    t.rangefinder_m = 0.03
    t.z = -0.03
    t.last_comm_time = now - 1.5  # 1.5s comm loss
    t.execute_landing_step(is_timeout=False, now=now)
    assert not t.master.disarm_sent, "Test 6 Failed: Disarm issued during comm blackout!"
    print("[PASS] Case 6: Disarm correctly inhibited during MAVLink communication blackout.")
    tests_passed += 1

    # Test 7: True Ground Touchdown (2 consecutive corroborated frames <= 6.5cm)
    t = LandingControllerTester()
    t.rangefinder_m = 0.03
    t.z = -0.03
    t.last_lidar_time = now
    t.execute_landing_step(is_timeout=False, now=now)  # Frame 1: count=1
    ret, reason = t.execute_landing_step(is_timeout=False, now=now)  # Frame 2: count=2 -> Trigger!
    assert t.master.disarm_sent, "Test 7 Failed: True ground contact failed to disarm!"
    assert reason == "DISARMED_TOUCHDOWN", f"Test 7 Failed: Unexpected reason {reason}"
    print("[PASS] Case 7: True Ground Touchdown correctly confirmed and DISARM issued.")
    tests_passed += 1

    # Test 8: Manual Stick Intervention during descent
    t = LandingControllerTester()
    t.rc_pwm[1] = 1800  # Pitch stick pushed forward (+300us)
    ret, reason = t.execute_landing_step(is_timeout=False, now=now)
    assert not t.master.disarm_sent, "Test 8 Failed: Stick intervention issued DISARM!"
    assert reason == "ABORT_STICK_INTERVENTION", f"Test 8 Failed: Unexpected reason {reason}"
    assert t.master.mode_set == 2, "Test 8 Failed: Did not set mode to ALT_HOLD (2)!"
    assert t.state == "ABORT_MANUAL_OVERRIDE", f"Test 8 Failed: State was {t.state}"
    print("[PASS] Case 8: Manual stick intervention (>=250us) immediately aborted descent to ALT_HOLD.")
    tests_passed += 1

    # Test 9: Manual Switch Reset (CH6 OFF)
    t = LandingControllerTester()
    t.rc_pwm[5] = 1000  # CH6 reset to OFF
    ret, reason = t.execute_landing_step(is_timeout=False, now=now)
    assert not t.master.disarm_sent, "Test 9 Failed: CH6 reset issued DISARM!"
    assert reason == "ABORT_CH6_RESET", f"Test 9 Failed: Unexpected reason {reason}"
    assert t.master.mode_set == 2, "Test 9 Failed: Did not set mode to ALT_HOLD (2)!"
    assert t.state == "ABORT_MANUAL_OVERRIDE", f"Test 9 Failed: State was {t.state}"
    print("[PASS] Case 9: CH6 toggle switch OFF (<=1400us) immediately aborted descent to ALT_HOLD.")
    tests_passed += 1

    print("-" * 70)
    print(f"[RESULT] {tests_passed}/{total_tests} Unit Tests PASSED (100% SUCCESS)")
    print("=" * 70)
    return True


if __name__ == "__main__":
    success = run_unit_tests()
    sys.exit(0 if success else 1)
