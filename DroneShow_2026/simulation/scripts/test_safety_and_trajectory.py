#!/usr/bin/env python3
"""
Unit and functional tests for SafetySupervisor, TrajectoryGenerator, and TelemetryRecorder in ntm_flight.py.
Part of Milestone 2 verification test suite for Tokyo University of Science Space Club NTM Drone.
"""

import math
import os
import shutil
import tempfile
import time
import unittest
import sys

# Ensure scripts directory is on python path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ntm_flight import SafetySupervisor, TrajectoryGenerator, TelemetryRecorder


class TestTrajectoryGenerator(unittest.TestCase):
    """Verifies mathematical correctness of generated trajectory waypoints and velocity feedforwards."""

    def test_circle_trajectory_geometry(self):
        radius = 1.0
        altitude = 1.2
        duration = 20.0
        total_steps = 200

        # At t=0: should be at origin (0, 0, -alt)
        x0, y0, z0, vx0, vy0, vz0 = TrajectoryGenerator.generate_circle_step(
            0, total_steps, radius, altitude, duration
        )
        self.assertAlmostEqual(x0, 0.0, places=3)
        self.assertAlmostEqual(y0, 0.0, places=3)
        self.assertAlmostEqual(z0, -altitude, places=3)
        self.assertAlmostEqual(vz0, 0.0, places=3)
        # Tangential velocity in x at t=0 is radius * omega
        omega = 2.0 * math.pi / duration
        self.assertAlmostEqual(vx0, radius * omega, places=3)
        self.assertAlmostEqual(vy0, 0.0, places=3)

        # At half-period t=10s: x=0, y=2*radius, vx = -radius*omega
        half_step = 100
        xh, yh, zh, vxh, vyh, vzh = TrajectoryGenerator.generate_circle_step(
            half_step, total_steps, radius, altitude, duration
        )
        self.assertAlmostEqual(xh, 0.0, places=2)
        self.assertAlmostEqual(yh, 2.0 * radius, places=2)
        self.assertAlmostEqual(vxh, -radius * omega, places=2)
        self.assertAlmostEqual(vyh, 0.0, places=2)

    def test_square_waypoints(self):
        side = 1.5
        alt = 1.0
        wps = TrajectoryGenerator.generate_square_waypoints(side, alt)
        self.assertEqual(len(wps), 4)
        self.assertEqual(wps[0][:3], (1.5, 0.0, -1.0))
        self.assertEqual(wps[1][:3], (1.5, 1.5, -1.0))
        self.assertEqual(wps[2][:3], (0.0, 1.5, -1.0))
        self.assertEqual(wps[3][:3], (0.0, 0.0, -1.0))

    def test_forward_waypoints(self):
        wps = TrajectoryGenerator.generate_forward_waypoints(2.0, 1.2)
        self.assertEqual(len(wps), 2)
        self.assertEqual(wps[0][:3], (2.0, 0.0, -1.2))
        self.assertEqual(wps[1][:3], (0.0, 0.0, -1.2))


class TestSafetySupervisor(unittest.TestCase):
    """Verifies that watchdogs and failsafes trigger reliably under fault conditions and stay silent when nominal."""

    def setUp(self):
        self.safety = SafetySupervisor(
            max_radius=3.5, max_altitude=3.5, min_flow_quality=25, heartbeat_timeout=5.0
        )

    def test_nominal_state_passes(self):
        # Nominal airborne condition:
        # x=0.5, y=0.5, z=-1.2 (alt=1.2), flow_quality=80, rangefinder=1.2, ekf_flags=367 (bit 3 set), is_airborne=True
        ok = self.safety.check_health(
            x=0.5, y=0.5, z=-1.2,
            flow_quality=80, rangefinder_m=1.2, ekf_flags=367, is_airborne=True
        )
        self.assertTrue(ok)
        self.assertFalse(self.safety.abort_triggered)

    def test_heartbeat_timeout_watchdog(self):
        # Artificially set last heartbeat to 5.5s ago
        self.safety.last_heartbeat_time = time.time() - 5.5
        ok = self.safety.check_health(
            x=0.0, y=0.0, z=-1.2,
            flow_quality=80, rangefinder_m=1.2, ekf_flags=367, is_airborne=True
        )
        self.assertFalse(ok)
        self.assertTrue(self.safety.abort_triggered)
        self.assertIn("Heartbeat loss", self.safety.abort_reason)

    def test_geofence_breach_watchdog(self):
        # Vehicle drifts out to radius 3.8m > 3.5m
        ok = self.safety.check_health(
            x=2.8, y=2.8, z=-1.2, # sqrt(2.8^2 + 2.8^2) = 3.96m
            flow_quality=80, rangefinder_m=1.2, ekf_flags=367, is_airborne=True
        )
        self.assertFalse(ok)
        self.assertTrue(self.safety.abort_triggered)
        self.assertIn("geofence breach", self.safety.abort_reason)

    def test_altitude_ceiling_breach_watchdog(self):
        # Vehicle altitude climbs to 3.8m (z = -3.8m)
        ok = self.safety.check_health(
            x=0.0, y=0.0, z=-3.8,
            flow_quality=80, rangefinder_m=3.8, ekf_flags=367, is_airborne=True
        )
        self.assertFalse(ok)
        self.assertTrue(self.safety.abort_triggered)
        self.assertIn("Altitude ceiling breach", self.safety.abort_reason)

    def test_lidar_out_of_bounds_while_airborne(self):
        # Vehicle airborne at 1.2m, but LiDAR reports 0.01m or 3.0m
        ok = self.safety.check_health(
            x=0.0, y=0.0, z=-1.2,
            flow_quality=80, rangefinder_m=0.01, ekf_flags=367, is_airborne=True
        )
        self.assertFalse(ok)
        self.assertTrue(self.safety.abort_triggered)
        self.assertIn("LiDAR rangefinder measurement out of bounds", self.safety.abort_reason)

    def test_ground_state_does_not_trip_airborne_watchdogs(self):
        # On ground: altitude = 0.05m, LiDAR = 0.09m, optical flow quality = 0 (still motionless)
        ok = self.safety.check_health(
            x=0.0, y=0.0, z=-0.05,
            flow_quality=0, rangefinder_m=0.09, ekf_flags=3, is_airborne=False
        )
        self.assertTrue(ok)
        self.assertFalse(self.safety.abort_triggered)


class TestTelemetryRecorder(unittest.TestCase):
    """Verifies that TelemetryRecorder initializes, records valid CSV lines and binary packet headers."""

    def setUp(self):
        self.test_dir = tempfile.mkdtemp()
        self.recorder = TelemetryRecorder(self.test_dir)

    def tearDown(self):
        self.recorder.flush_and_close()
        shutil.rmtree(self.test_dir, ignore_errors=True)

    def test_csv_logging_and_file_creation(self):
        self.recorder.log_telemetry_row(
            time_boot_ms=1000, armed=True, mode="GUIDED",
            x=0.1, y=0.2, z=-1.2, vx=0.0, vy=0.0, vz=0.0,
            roll=1.5, pitch=-0.8, yaw=45.0,
            flow_q=75, flow_x=0.01, flow_y=-0.02,
            range_m=1.20, ekf_flags=367, gps_fix=0, gps_sats=0
        )
        self.assertEqual(self.recorder.csv_row_count, 1)

        raw_dummy = b"\xfd\x09\x00\x00\x00\x01\x01\x00\x00\x00"
        self.recorder.log_packet(raw_dummy)
        self.assertEqual(self.recorder.packet_count, 1)

        self.recorder.flush_and_close()

        csv_path = os.path.join(self.test_dir, "flight_telemetry.csv")
        self.assertTrue(os.path.exists(csv_path))
        with open(csv_path, "r") as f:
            lines = f.readlines()
        self.assertEqual(len(lines), 2)
        self.assertTrue(lines[0].startswith("timestamp,time_boot_ms"))
        self.assertIn("GUIDED", lines[1])


if __name__ == "__main__":
    unittest.main()
