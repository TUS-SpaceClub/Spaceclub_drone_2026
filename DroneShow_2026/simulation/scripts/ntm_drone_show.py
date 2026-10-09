#!/usr/bin/env python3
"""
ntm_drone_show.py — Autonomous Drone Show Choreographer for NTM Drone
Music: PeriTune - 'PV_Emotional' (176 BPM, 4/4 Time, 1.364s/bar)
Total Duration: ~146 seconds (16-bar blocks)

Choreography:
1. Intro (0 - 21.8s, 16 bars):
   - Smooth non-GPS takeoff to 0.8m, low-altitude gentle circle.
   - LED: OFF (0, 0, 0)
2. Section 1 (21.8 - 43.6s, 16 bars):
   - Big wide circle with vertical undulating wave (1.0m to 1.8m).
   - LED: Solid Blue (0, 100, 255), no blinking.
3. Section 2 (43.6 - 65.5s, 16 bars):
   - Fast upward spiral climb (up to 2.5m) -> pause/peak at t=60s -> quick descent.
   - LED: Fast rhythmic Blue strobe (flashing on every 16th/8th beat).
4. Section 3 (65.5 - 87.3s, 16 bars):
   - Calm small circle at 1.4m.
   - LED: Pale Violet (210, 180, 255), slow breathing glow.
5. Section 4 (87.3 - 109.1s, 16 bars):
   - Dynamic 3D Figure-8 flight.
   - LED: Warm pulsing glow synchronized with each beat.
6. Section 5 (109.1 - 130.9s, 16 bars):
   - High-energy weaving wave action.
   - LED: Staccato multi-rhythm flash.
7. Outro (130.9s - end):
   - Inward descending spiral (radius shrinking from 1.5m to 0m, altitude to ground).
   - LED: Fading out to complete OFF on touchdown.
"""

import os
import sys
import time
import math
import argparse
import signal
from pymavlink import mavutil

BPM = 176.0
BEAT_SEC = 60.0 / BPM          # ~0.341 sec
BAR_SEC = BEAT_SEC * 4.0       # ~1.364 sec
SECTION_BARS = 16
SECTION_SEC = BAR_SEC * SECTION_BARS # ~21.82 sec

T_INTRO_END = SECTION_SEC * 1.0       # ~21.8s
T_SEC1_END  = SECTION_SEC * 2.0       # ~43.6s
T_SEC2_END  = SECTION_SEC * 3.0       # ~65.5s
T_SEC3_END  = SECTION_SEC * 4.0       # ~87.3s
T_SEC4_END  = SECTION_SEC * 5.0       # ~109.1s
T_SEC5_END  = SECTION_SEC * 6.0       # ~130.9s
T_SHOW_END  = T_SEC5_END + 15.0       # ~146.0s (landing)

class DroneShowChoreographer:
    @staticmethod
    def get_setpoint_and_led(t_music, anchor_x=0.0, anchor_y=0.0):
        """
        Returns: (x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp, led_r, led_g, led_b, stage_name)
        Z is NED (negative up).
        """
        beat_idx = int(t_music / BEAT_SEC)
        beat_phase = (t_music % BEAT_SEC) / BEAT_SEC

        # --- 1. INTRO (0 - 21.8s) ---
        if t_music < T_INTRO_END:
            stage = "Intro: Low Altitude Gentle Circle"
            t_rel = t_music
            omega = (2.0 * math.pi) / T_INTRO_END
            r = 0.8
            alt = 0.80

            x_sp = anchor_x + r * math.sin(omega * t_rel)
            y_sp = anchor_y + r * (1.0 - math.cos(omega * t_rel))
            z_sp = -alt
            vx_sp = r * omega * math.cos(omega * t_rel)
            vy_sp = r * omega * math.sin(omega * t_rel)
            vz_sp = 0.0

            # LED: OFF
            led_rgb = (0, 0, 0)

        # --- 2. SECTION 1 (21.8 - 43.6s): Big undulating circle ---
        elif t_music < T_SEC1_END:
            stage = "Sec 1: Big Undulating Circle (Tirin!)"
            t_rel = t_music - T_INTRO_END
            omega = (2.0 * math.pi) / SECTION_SEC
            r = 1.6
            alt = 1.40 + 0.40 * math.sin(2.0 * omega * t_rel)

            x_sp = anchor_x + r * math.sin(omega * t_rel)
            y_sp = anchor_y + r * (1.0 - math.cos(omega * t_rel))
            z_sp = -alt
            vx_sp = r * omega * math.cos(omega * t_rel)
            vy_sp = r * omega * math.sin(omega * t_rel)
            vz_sp = -0.40 * (2.0 * omega) * math.cos(2.0 * omega * t_rel)

            # LED: Solid Blue (No blink)
            led_rgb = (0, 120, 255)

        # --- 3. SECTION 2 (43.6 - 65.5s): Spiral climb & dive ---
        elif t_music < T_SEC2_END:
            stage = "Sec 2: Upward Spiral & Sudden Dive"
            t_rel = t_music - T_SEC1_END
            omega = (4.0 * math.pi) / SECTION_SEC # 2 full turns
            r = 1.3
            if t_rel < 16.0:
                climb_ratio = t_rel / 16.0
                alt = 1.20 + 1.30 * climb_ratio
                vz_sp = -1.30 / 16.0
            else:
                dive_ratio = (t_rel - 16.0) / (SECTION_SEC - 16.0)
                alt = 2.50 - 1.20 * dive_ratio
                vz_sp = 1.20 / (SECTION_SEC - 16.0)

            x_sp = anchor_x + r * math.sin(omega * t_rel)
            y_sp = anchor_y + r * (1.0 - math.cos(omega * t_rel))
            z_sp = -alt
            vx_sp = r * omega * math.cos(omega * t_rel)
            vy_sp = r * omega * math.sin(omega * t_rel)

            # LED: Fast Rhythmic Blue Strobe (Blinking on eighth notes)
            sub_beat = int(t_music / (BEAT_SEC / 2.0))
            if (sub_beat % 2 == 0) and (t_rel < 16.0):
                led_rgb = (50, 160, 255)
            elif t_rel >= 16.0 and t_rel < 18.0:
                led_rgb = (0, 0, 0)
            else:
                led_rgb = (0, 40, 150)

        # --- 4. SECTION 3 (65.5 - 87.3s): Calm small circle ---
        elif t_music < T_SEC3_END:
            stage = "Sec 3: Calm Small Circle (Celesta/Glockenspiel)"
            t_rel = t_music - T_SEC2_END
            omega = (2.0 * math.pi) / SECTION_SEC
            r = 0.7
            alt = 1.35

            x_sp = anchor_x + r * math.cos(omega * t_rel)
            y_sp = anchor_y + r * math.sin(omega * t_rel)
            z_sp = -alt
            vx_sp = -r * omega * math.sin(omega * t_rel)
            vy_sp = r * omega * math.cos(omega * t_rel)
            vz_sp = 0.0

            # LED: Pale Violet breathing glow (Soft sine modulation)
            glow = 0.5 + 0.5 * math.sin(2.0 * math.pi * (t_music / (BAR_SEC * 2.0)))
            led_rgb = (int(200 * glow), int(160 * glow), int(255 * glow))

        # --- 5. SECTION 4 (87.3 - 109.1s): Grand Climax 1 Figure-8 ---
        elif t_music < T_SEC4_END:
            stage = "Sec 4: Grand Climax 1 (Figure-8 3D Ride)"
            t_rel = t_music - T_SEC3_END
            omega = (2.0 * math.pi) / (SECTION_SEC / 2.0) # 2 complete figure-8s
            scale_x = 1.5
            scale_y = 1.2
            alt = 1.50 + 0.35 * math.sin(omega * t_rel)

            x_sp = anchor_x + scale_x * math.sin(omega * t_rel)
            y_sp = anchor_y + scale_y * math.sin(2.0 * omega * t_rel) / 2.0
            z_sp = -alt
            vx_sp = scale_x * omega * math.cos(omega * t_rel)
            vy_sp = scale_y * omega * math.cos(2.0 * omega * t_rel)
            vz_sp = -0.35 * omega * math.cos(omega * t_rel)

            # LED: Beat pulse glow (Pulsing strongly on quarter beats)
            pulse = math.exp(-4.0 * beat_phase)
            led_rgb = (int(255 * pulse), int(140 * pulse), int(255 * pulse))

        # --- 6. SECTION 5 (109.1 - 130.9s): Grand Climax 2 High Energy Wave ---
        elif t_music < T_SEC5_END:
            stage = "Sec 5: Grand Climax 2 (Fast Rhythm Wave)"
            t_rel = t_music - T_SEC4_END
            omega = (2.0 * math.pi) / (SECTION_SEC / 3.0) # 3 fast loops
            r = 1.4
            alt = 1.60 + 0.45 * math.sin(omega * t_rel * 1.5)

            x_sp = anchor_x + r * math.sin(omega * t_rel)
            y_sp = anchor_y + r * (1.0 - math.cos(omega * t_rel))
            z_sp = -alt
            vx_sp = r * omega * math.cos(omega * t_rel)
            vy_sp = r * omega * math.sin(omega * t_rel)
            vz_sp = -0.45 * (omega * 1.5) * math.cos(omega * t_rel * 1.5)

            # LED: Syncopated strobe
            flash = (beat_idx % 2 == 0) and (beat_phase < 0.4)
            led_rgb = (255, 230, 80) if flash else (0, 180, 255)

        # --- 7. OUTRO (130.9 - 146.0s): Contracting Spiral Landing ---
        else:
            stage = "Outro: Contracting Spiral Touchdown & Fade Out"
            t_rel = t_music - T_SEC5_END
            total_outro = 15.0
            ratio = min(1.0, t_rel / total_outro)

            r = max(0.0, 1.2 * (1.0 - ratio))
            alt = max(0.05, 1.40 * (1.0 - ratio))
            omega = 1.5

            x_sp = anchor_x + r * math.cos(omega * t_rel)
            y_sp = anchor_y + r * math.sin(omega * t_rel)
            z_sp = -alt
            vx_sp = 0.0
            vy_sp = 0.0
            vz_sp = 1.40 / total_outro

            fade = max(0.0, 1.0 - ratio)
            led_rgb = (int(100 * fade), int(150 * fade), int(255 * fade))

        return x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp, led_rgb[0], led_rgb[1], led_rgb[2], stage


class NTMDroneShowRunner:
    def __init__(self, endpoint="tcp:127.0.0.1:5762", log_dir="/home/ymori/ntm_drone_sim/logs"):
        self.endpoint = endpoint
        self.log_dir = log_dir
        self.master = None

        # Vehicle State
        self.x, self.y, self.z = 0.0, 0.0, 0.0
        self.vx, self.vy, self.vz = 0.0, 0.0, 0.0
        self.roll, self.pitch, self.yaw = 0.0, 0.0, 0.0
        self.rangefinder_m = 0.0
        self.flow_quality = 0
        self.ekf_flags = 0
        self.is_armed = False
        self.current_mode = "UNKNOWN"
        self.interrupted = False

        signal.signal(signal.SIGINT, self._sig_handler)
        signal.signal(signal.SIGTERM, self._sig_handler)

    def _sig_handler(self, sig, frame):
        print(f"\n[SIGNAL] Interrupt caught ({sig}). Aborting to controlled land...")
        self.interrupted = True

    def connect(self):
        print("==========================================================")
        print("  NTM Autonomous Music Drone Show (PeriTune - PV_Emotional)")
        print("==========================================================")
        print(f"[CONNECT] Connecting to SITL MAVLink endpoint: {self.endpoint}...")
        self.master = mavutil.mavlink_connection(self.endpoint, autoreconnect=True, timeout=5)
        start = time.time()
        while time.time() - start < 10.0:
            hb = self.master.wait_heartbeat(timeout=1.0)
            if hb and hb.get_srcSystem() != 255 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.master.target_system = hb.get_srcSystem()
                self.master.target_component = hb.get_srcComponent()
                print(f"[CONNECT] Connected! SysID: {self.master.target_system}, CompID: {self.master.target_component}")
                break

        if not self.master or self.master.target_system is None:
            raise TimeoutError("MAVLink heartbeat timed out!")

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

    def _pump(self):
        while True:
            msg = self.master.recv_match(blocking=False)
            if not msg:
                break
            if msg.get_srcSystem() != self.master.target_system:
                continue
            mtype = msg.get_type()
            if mtype == "HEARTBEAT":
                self.is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                custom_mode = msg.custom_mode
                mode_map = {0: "STABILIZE", 4: "GUIDED", 9: "LAND"}
                self.current_mode = mode_map.get(custom_mode, f"MODE_{custom_mode}")
            elif mtype == "LOCAL_POSITION_NED":
                self.x, self.y, self.z = msg.x, msg.y, msg.z
                self.vx, self.vy, self.vz = msg.vx, msg.vy, msg.vz
            elif mtype == "ATTITUDE":
                self.roll = math.degrees(msg.roll)
                self.pitch = math.degrees(msg.pitch)
                self.yaw = math.degrees(msg.yaw)
            elif mtype == "DISTANCE_SENSOR":
                self.rangefinder_m = msg.current_distance / 100.0
            elif mtype == "OPTICAL_FLOW":
                self.flow_quality = msg.quality
            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_flags = msg.flags

    def set_ekf_origin(self):
        lat, lon, alt = 35.6895, 139.6917, 50.0
        self.master.mav.set_gps_global_origin_send(
            self.master.target_system,
            int(lat * 1e7), int(lon * 1e7), int(alt * 1000)
        )

    def wait_preflight(self, timeout=30.0):
        print("[PRE-FLIGHT] Verifying optical flow, LiDAR, and EKF3 convergence...")
        t0 = time.time()
        origin_set = False

        while time.time() - t0 < timeout:
            self._pump()
            flow_ready = self.flow_quality >= 35
            lidar_ready = 0.02 <= self.rangefinder_m <= 0.35
            has_vel_horiz = bool(self.ekf_flags & 2)

            if not origin_set and flow_ready and lidar_ready:
                self.set_ekf_origin()
                origin_set = True

            print(
                f"\r[PRE-FLIGHT] EKF: {self.ekf_flags} (vel={has_vel_horiz}) | "
                f"FlowQ: {self.flow_quality} (req>=35) | Lidar: {self.rangefinder_m*100.0:.0f}cm",
                end="", flush=True
            )

            if flow_ready and lidar_ready and has_vel_horiz and (time.time() - t0 >= 3.0):
                if not origin_set:
                    self.set_ekf_origin()
                    origin_set = True
                print(f"\n[PRE-FLIGHT] PASS! Sensors and EKF3 converged! FlowQ={self.flow_quality}, Lidar={self.rangefinder_m:.2f}m")
                return True

            time.sleep(0.1)

        print("\n[PRE-FLIGHT] Proceeding after settling timeout...")
        self.set_ekf_origin()
        return True

    def set_mode(self, mode_name="GUIDED"):
        mid = 4 if mode_name == "GUIDED" else 9
        for _ in range(10):
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mid,
                0, 0, 0, 0, 0
            )
            time.sleep(0.3)
            self._pump()
            if self.current_mode == mode_name:
                print(f"[MODE] Flight mode is now {mode_name}")
                return True
        return False

    def arm(self):
        print("[ARM] Arming motors...")
        for _ in range(10):
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1.0, 21196.0, 0, 0, 0, 0, 0
            )
            time.sleep(0.4)
            self._pump()
            if self.is_armed:
                print("[ARM] Motors ARMED!")
                return True
        return False

    def takeoff(self, alt=0.8):
        print(f"[TAKEOFF] Gentle takeoff to low altitude {alt:.2f}m...")
        # MAV_CMD_NAV_TAKEOFF via command_int_send:
        # Signature: (target_system, target_component, frame, command, current, autocontinue,
        #             param1, param2, param3, param4, x, y, z)
        self.master.mav.command_int_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0,
            0.0, 0.0, 0.0, 0.0,
            0, 0, alt
        )
        t0 = time.time()
        while time.time() - t0 < 12.0:
            self._pump()
            current_alt = self.rangefinder_m if self.rangefinder_m > 0 else -self.z
            print(f"\r[TAKEOFF] Alt: {current_alt:.2f}m / {alt:.2f}m | Armed: {self.is_armed}", end="", flush=True)
            if current_alt >= alt - 0.20:
                print(f"\n[TAKEOFF] Initial low altitude {current_alt:.2f}m reached!")
                return True
            time.sleep(0.1)
        return True

    def send_setpoint(self, x, y, z, vx, vy, vz):
        # MAV_FRAME_LOCAL_NED = 1, type_mask = 3520 (pos + vel valid)
        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            3520,
            x, y, z,
            vx, vy, vz,
            0, 0, 0,
            0, 0
        )

    def land_and_disarm(self):
        print("\n[LAND] Finishing show: Landing smoothly...")
        self.set_mode("LAND")
        t0 = time.time()
        while time.time() - t0 < 15.0:
            self._pump()
            current_alt = self.rangefinder_m if self.rangefinder_m > 0 else -self.z
            print(f"\r[LAND] Alt: {current_alt:.2f}m | Armed: {self.is_armed}", end="", flush=True)
            if not self.is_armed or current_alt <= 0.08:
                self.master.mav.command_long_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    0.0, 21196.0, 0, 0, 0, 0, 0
                )
                print("\n[LAND] Drone DISARMED on ground! Show complete.")
                return True
            time.sleep(0.2)
        return False

    def run_show(self):
        try:
            self.connect()
            self.wait_preflight()
            self.set_mode("GUIDED")
            self.arm()
            self.takeoff(alt=0.8)

            anchor_x = self.x
            anchor_y = self.y
            print(f"\n>>> MUSIC START: PeriTune - PV_Emotional (BPM: {BPM}) <<<")
            print(f"    Choreography Anchor: ({anchor_x:.2f}, {anchor_y:.2f})m")

            t_show_start = time.time()
            hz = 10
            dt = 1.0 / hz

            while not self.interrupted:
                t_music = time.time() - t_show_start
                if t_music >= T_SHOW_END:
                    print("\n[SHOW] Completed full musical timeline!")
                    break

                x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp, r, g, b, stage = \
                    DroneShowChoreographer.get_setpoint_and_led(t_music, anchor_x, anchor_y)

                self.send_setpoint(x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp)
                self._pump()

                bars = int(t_music / BAR_SEC)
                bar_step = int((t_music % BAR_SEC) / BEAT_SEC) + 1
                current_alt = self.rangefinder_m if self.rangefinder_m > 0 else -self.z

                print(
                    f"\r[{t_music:5.1f}s | Bar {bars+1:02d}.{bar_step}] {stage} | "
                    f"Pos: ({self.x:4.2f}, {self.y:4.2f}, {current_alt:4.2f}m) | "
                    f"LED: RGB({r:3d}, {g:3d}, {b:3d})",
                    end="", flush=True
                )

                time.sleep(dt)

            self.land_and_disarm()

        except Exception as e:
            print(f"\n[ERROR] Drone show encountered exception: {e}")
            self.land_and_disarm()
            sys.exit(1)

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='NTM Drone Show Runner')
    parser.add_argument('--connect', default='tcp:127.0.0.1:5762', help='MAVLink endpoint')
    args = parser.parse_args()

    runner = NTMDroneShowRunner(endpoint=args.connect)
    runner.run_show()
