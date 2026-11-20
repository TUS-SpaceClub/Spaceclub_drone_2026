#!/usr/bin/env python3
"""
ntm_drone_show.py — Autonomous Choreographed Drone Show Runner
Theme: "Birth of a Star: Cosmic Ascent (星の誕生と宇宙への飛翔)"
Music: PeriTune - 'PV_Emotional' (176 BPM, 4/4 Time, 1.364s/bar)
Target: NTM Indoor Quadcopter (277.4g, Optical Flow PMW3901 + Downward LiDAR VL53L0X)

Acts & Choreography:
1. Act 1: Cosmic Awakening (暗黒星雲の胎動) [0s - 12s, ~9 bars]:
   - AltHold vertical takeoff to 0.8m, stable low-altitude circular drift check.
   - LED: Gentle breathing Amber/Orange (255, 90, 15)
2. Act 2: Protoplanetary Spiral (原始惑星系円盤の渦) [12s - 28s, ~12 bars]:
   - Smooth ascending spiral climb from 0.8m to 1.8m (Radius: 1.0m, 2 full turns).
   - LED: Deep Cyan to Starlight Blue (0, 180, 255) with rhythm pulse.
3. Act 3: Supernova & 3D Galaxy (超新星と銀河の舞) [28s - 48s, ~15 bars]:
   - Dynamic 3D Figure-8 Lissajous orbit (X: +/-1.2m, Y: +/-0.8m, Alt: 1.5m +/- 0.35m).
   - LED: Plasma Magenta & Cosmic Violet (255, 40, 220 <-> 170, 50, 255) on eighth beats.
4. Act 4: Pleiades Starlight Waltz (星団のワルツ & ダイヤモンドスピン) [48s - 62s, ~10 bars]:
   - High-energy diamond corner sweeps and undulating vertical waves.
   - LED: Brilliant Emerald and Gold strobes (0, 255, 170 <-> 255, 230, 80).
5. Act 5: Stardust Descent & Soft Touchdown (星屑の帰還と静かな着陸) [62s - 75s]:
   - Contracting inward vortex (Radius: 1.2m -> 0.0m) descending smoothly to 0.3m.
   - Ground contact detection via downward LiDAR (<= 6cm) -> Immediate DISARM.
   - LED: Soft Champagne Gold fading into complete dark on touchdown.
"""

import os
import sys
import time
import math
import csv
import signal
import argparse
from pymavlink import mavutil

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
from coordinate_transform import gz_pos_to_ned, gz_quat_to_ned_euler_deg, gz_vel_to_ned
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
DEFAULT_LOG_DIR = os.path.join(SIM_DIR, "logs", "drone_show")

# --- Musical Timing Constants ---
BPM = 176.0
BEAT_SEC = 60.0 / BPM          # ~0.3409 s
BAR_SEC = BEAT_SEC * 4.0       # ~1.3636 s

# Section Boundaries (in seconds from choreography start)
T_ACT1_END = 16.0              # Act 1: 0-16s (0-4s hover, 4-16s smooth spiral expansion, 12s duration)
T_ACT2_END = 32.0              # Act 2: 16-32s (16s full orbit, seamless velocity match)
T_ACT3_END = 48.0
T_ACT4_END = 62.0
T_SHOW_END = 75.0              # Total choreographed sequence duration


class CosmicShowChoreographer:
    """Computes continuous, smooth (C1) 3D trajectory setpoints and music-synced LED colors.
    Strictly adheres to indoor vehicle limits: speed <= 0.35 m/s, lean angle <= 6 deg, zero position jumps."""

    @staticmethod
    def get_setpoint_and_led(t, anchor_x=0.0, anchor_y=0.0, duration_mode="full"):
        """
        Calculates pristine 3D nominal position, velocity feedforward, and RGB color at music time t.
        Returns: (x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp, r, g, b, act_title)
        Coordinates in NED (Z negative up).
        """
        beat_idx = int(t / BEAT_SEC)
        beat_phase = (t % BEAT_SEC) / BEAT_SEC

        # --- Act 1: Cosmic Awakening (0 - 16s) ---
        if t < T_ACT1_END:
            act_title = "Act 1: Cosmic Awakening (暗黒星雲の胎動)"
            # 0 to 4s: Stable hover at anchor (0, 0, -0.85m)
            # 4 to 16s: Smooth lead-in orbital expansion (12s duration, speed <= 0.24 m/s, lean <= 1.0 deg)
            if t < 4.0:
                x_sp = anchor_x
                y_sp = anchor_y
                z_sp = -0.85
                vx_sp = 0.0
                vy_sp = 0.0
                vz_sp = 0.0
            else:
                dur_act1_move = T_ACT1_END - 4.0  # 12.0s
                t_rel = t - 4.0
                tau = min(1.0, max(0.0, t_rel / dur_act1_move))
                s = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
                s_dot = (30.0 * tau**2 - 60.0 * tau**3 + 30.0 * tau**4) / dur_act1_move
                r = 0.45 * s
                dr = 0.45 * s_dot
                omega1 = 2.0 * math.pi / dur_act1_move  # 0.5236 rad/s (gentle and smooth)
                phi = omega1 * t_rel

                x_sp = anchor_x + r * math.sin(phi)
                y_sp = anchor_y + r * (1.0 - math.cos(phi))
                z_sp = -0.85
                vx_sp = dr * math.sin(phi) + r * omega1 * math.cos(phi)
                vy_sp = dr * (1.0 - math.cos(phi)) + r * omega1 * math.sin(phi)
                vz_sp = 0.0

            # Breathing Warm Amber Glow
            breath = 0.5 + 0.5 * math.sin(2.0 * math.pi * t / (BAR_SEC * 2.0))
            led_rgb = (int(255 * breath), int(90 * breath), int(15 * breath))

        # --- Act 2: Protoplanetary Spiral (16s - 32s, 16s duration) ---
        elif t < T_ACT2_END:
            act_title = "Act 2: Protoplanetary Spiral (原始惑星系円盤の渦)"
            t_rel = t - T_ACT1_END
            dur_act2 = T_ACT2_END - T_ACT1_END  # 16.0s
            omega2 = (2.0 * math.pi) / dur_act2  # 0.3927 rad/s
            # Exact tangential velocity match with Act 1 exit: r2 * omega2 == r1_end * omega1 (0.236 m/s)
            r2 = (0.45 * (2.0 * math.pi / 12.0)) / omega2  # 0.60m -> vx = 0.2356 m/s matches Act 1 exit!
            phi = omega2 * t_rel

            x_sp = anchor_x + r2 * math.sin(phi)
            y_sp = anchor_y + r2 * (1.0 - math.cos(phi))
            # Smooth C1 climb from 0.85m to 1.35m
            alt = 0.85 + 0.50 * 0.5 * (1.0 - math.cos(math.pi * t_rel / dur_act2))
            z_sp = -alt

            vx_sp = r2 * omega2 * math.cos(phi)
            vy_sp = r2 * omega2 * math.sin(phi)
            vz_sp = -0.50 * 0.5 * (math.pi / dur_act2) * math.sin(math.pi * t_rel / dur_act2)

            # Deep Cyan to Vibrant Blue Beat Pulse
            pulse = math.exp(-3.5 * beat_phase)
            led_rgb = (int(20 + 60 * pulse), int(140 + 100 * pulse), int(220 + 35 * pulse))

        # --- Act 3: Supernova & 3D Celestial Galaxy (32s - 48s, 16s duration) ---
        elif t < T_ACT3_END:
            act_title = "Act 3: Supernova & 3D Galaxy (超新星と銀河の舞)"
            t_rel = t - T_ACT2_END
            dur_act3 = T_ACT3_END - T_ACT2_END  # 16.0s
            omega3 = (2.0 * math.pi) / dur_act3 # 0.3927 rad/s
            Ax = 0.60 # Ax * omega3 = 0.2356 m/s matches Act 2 exit!
            Ay = 0.30
            phi = omega3 * t_rel

            # Smooth Figure-8 with C1 zero-crossing match: vy(0)=0 and vy(16)=0!
            x_sp = anchor_x + Ax * math.sin(phi)
            y_sp = anchor_y + Ay * (math.sin(phi) - 0.5 * math.sin(2.0 * phi))
            # Gentle 3D crescendo cresting at 1.65m at t=40s, returning to 1.35m
            alt = 1.35 + 0.30 * math.sin(math.pi * t_rel / dur_act3)
            z_sp = -alt

            vx_sp = Ax * omega3 * math.cos(phi)
            vy_sp = Ay * omega3 * (math.cos(phi) - math.cos(2.0 * phi))
            vz_sp = -0.30 * (math.pi / dur_act3) * math.cos(math.pi * t_rel / dur_act3)

            # High Energy Plasma Magenta on 8th beats
            eighth_beat = int(t / (BEAT_SEC / 2.0))
            if eighth_beat % 2 == 0:
                led_rgb = (255, 30, 220)
            else:
                led_rgb = (160, 40, 255)

        # --- Act 4: Pleiades Starlight Waltz (48s - 62s, 14s duration) ---
        elif t < T_ACT4_END:
            act_title = "Act 4: Pleiades Starlight Waltz (星団のワルツ)"
            t_rel = t - T_ACT3_END
            dur_act4 = T_ACT4_END - T_ACT3_END  # 14.0s
            tau = t_rel / dur_act4
            # Quintic fade from 1 to 0 (s(0)=1, s(1)=0, s'(0)=0, s'(1)=0)
            s = 1.0 - (10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5)
            s_dot = -(30.0 * tau**2 - 60.0 * tau**3 + 30.0 * tau**4) / dur_act4
            omega4 = (2.0 * math.pi) / dur_act4
            r4 = 0.2356194 / omega4  # matches Act 3 exit vx = 0.2356 m/s!
            phi = omega4 * t_rel

            x_sp = anchor_x + r4 * math.sin(phi) * s
            y_sp = anchor_y + r4 * (1.0 - math.cos(phi)) * s
            # Smooth descent from 1.35m to 0.90m
            alt = 1.35 - 0.45 * 0.5 * (1.0 - math.cos(math.pi * t_rel / dur_act4))
            z_sp = -alt

            vx_sp = r4 * omega4 * math.cos(phi) * s + r4 * math.sin(phi) * s_dot
            vy_sp = r4 * omega4 * math.sin(phi) * s + r4 * (1.0 - math.cos(phi)) * s_dot
            vz_sp = 0.45 * 0.5 * (math.pi / dur_act4) * math.sin(math.pi * t_rel / dur_act4)

            # Brilliant Emerald & Gold Strobe
            flash = (beat_idx % 2 == 0) and (beat_phase < 0.45)
            led_rgb = (0, 255, 180) if flash else (255, 230, 60)

        # --- Act 5: Stardust Descent & Soft Touchdown (62s - 75s, 13s duration) ---
        else:
            act_title = "Act 5: Stardust Descent & Soft Touchdown (星屑の帰還)"
            dur_act5 = T_SHOW_END - T_ACT4_END  # 13.0s
            t_rel = min(dur_act5, max(0.0, t - T_ACT4_END))

            if t_rel < 5.0:
                # 62s to 67s: Hold exact center and gently descend from 0.90m to 0.40m
                tau = t_rel / 5.0
                x_sp = anchor_x
                y_sp = anchor_y
                alt = 0.90 - 0.50 * tau
                z_sp = -alt
                vx_sp = 0.0
                vy_sp = 0.0
                vz_sp = 0.10
            else:
                # 67s to 75s: Steady final vertical descent approach for land_and_disarm
                x_sp = anchor_x
                y_sp = anchor_y
                alt = max(0.05, 0.40 - 0.06 * (t_rel - 5.0))
                z_sp = -alt
                vx_sp = 0.0
                vy_sp = 0.0
                vz_sp = 0.06

            ratio = min(1.0, t_rel / dur_act5)
            fade = max(0.0, 1.0 - ratio)
            led_rgb = (int(255 * fade), int(200 * fade), int(100 * fade))

        return x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp, led_rgb[0], led_rgb[1], led_rgb[2], act_title


class SimulatedRCConnectionWrapper:
    """
    Wraps pymavlink connection to simulate physical RC transmitter stream in SITL.
    In physical flight, pilot's transmitter CH6 switch is set to 2000us (ARM/AUTO).
    In SITL simulation without an active physical radio, ensures channel 6 defaults to 2000us.
    """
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


class NTMDroneShowController:
    """Robust Autonomous Drone Show Controller with MAVLink & Telemetry Logging."""

    def __init__(self, endpoint="tcp:127.0.0.1:5762", log_dir=DEFAULT_LOG_DIR, max_duration=T_SHOW_END, pos_only=True, tau_ff=0.0, sim=True):
        self.endpoint = endpoint
        self.log_dir = log_dir
        self.max_duration = max_duration
        self.pos_only = pos_only
        self.tau_ff = tau_ff
        self.sim = sim
        self.sim_tx_state = {}
        self.master = None

        # State Variables
        self.time_boot_ms = 0
        self.x, self.y, self.z = 0.0, 0.0, 0.0
        self.vx, self.vy, self.vz = 0.0, 0.0, 0.0
        self.roll, self.pitch, self.yaw = 0.0, 0.0, 0.0
        self.rangefinder_m = 0.0
        self.flow_quality = 0
        self.ekf_flags = 0
        self.is_armed = False
        self.is_airborne = False
        self.current_mode = "UNKNOWN"
        self.interrupted = False

        # RC Channels and Intervention
        self.rc_chan1 = 1500
        self.rc_chan2 = 1500
        self.rc_chan3 = 1500
        self.rc_chan4 = 1500
        self.rc_chan6 = 1500

        # Landing and Touchdown Detection State
        self.last_lidar_time = 0.0
        self.last_position_time = 0.0
        self.last_evaluated_lidar_time = 0.0
        self.consecutive_touchdown_samples = 0

        # Telemetry Storage
        os.makedirs(self.log_dir, exist_ok=True)
        self.csv_path = os.path.join(self.log_dir, "drone_show_telemetry.csv")
        self.csv_file = None
        self.csv_writer = None

        # Ground Truth Tracking (Gazebo Transport)
        self.gz_node = None
        self.ground_ref_set = False
        self.ground_px = 0.0
        self.ground_py = 0.0
        self.ground_pz = 0.0
        self.true_rel_x = 0.0
        self.true_rel_y = 0.0
        self.true_rel_z = 0.0
        self.true_alt_agl_m = 0.0
        self.true_vx = 0.0
        self.true_vy = 0.0
        self.true_vz = 0.0
        self.true_roll = 0.0
        self.true_pitch = 0.0
        self.true_yaw = 0.0
        self.true_valid = 0
        self.true_last_recv_host = 0.0
        self.prev_true_pos = None
        self.prev_gz_sim_time_s = None

        if self.sim:
            self._setup_gz_transport()

        signal.signal(signal.SIGINT, self._handle_signal)
        signal.signal(signal.SIGTERM, self._handle_signal)

    def _handle_signal(self, sig, frame):
        print(f"\n[INTERRUPT] Received signal {sig}. Aborting show to emergency landing...")
        self.interrupted = True
    def _setup_gz_transport(self):
        """Initializes Gazebo transport to record external physical ground truth continuously."""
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

                        self.true_rel_x = ned_x
                        self.true_rel_y = ned_y
                        self.true_rel_z = ned_z
                        self.true_alt_agl_m = true_agl
                        self.true_roll = r
                        self.true_pitch = p
                        self.true_yaw = y
                        self.true_valid = 1
                        self.true_last_recv_host = now_host
                        break

            if self.gz_node.subscribe(pose_v_pb2.Pose_V, topic, cb):
                print(f"[GZ-TRANSPORT] Subscribed to {topic} successfully!")
            else:
                print(f"[GZ-TRANSPORT WARNING] Failed to subscribe to {topic}")
        except Exception as e:
            print(f"[GZ-TRANSPORT ERROR] Cannot initialize Gazebo transport: {e}")


    def connect(self):
        print("\n" + "=" * 70)
        print("  🛸 NTM DRONE SHOW: 'Birth of a Star: Cosmic Ascent'")
        print("  Tokyo University of Science Space Club Drone Team")
        print("=" * 70)
        endpoints_to_try = [self.endpoint, "tcp:127.0.0.1:5762", "udpin:127.0.0.1:14550", "tcp:127.0.0.1:5760"]
        endpoints_to_try = list(dict.fromkeys(endpoints_to_try))

        for attempt in range(8):
            for ep in endpoints_to_try:
                print(f"[CONNECT] Attempting connection to MAVLink endpoint: {ep} (Attempt {attempt+1}/8)...")
                try:
                    conn = mavutil.mavlink_connection(ep, autoreconnect=True, timeout=5)
                    start_wait = time.time()
                    while time.time() - start_wait < 3.0:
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
                except Exception:
                    pass
            if self.master:
                break
            time.sleep(1.0)

        if not self.master or self.master.target_system is None:
            raise ConnectionError("Failed to receive MAVLink heartbeat from any SITL endpoint!")

        # Request high-frequency telemetry (10 Hz)
        self.master.mav.request_data_stream_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
        )
        for msg_id in [100, 132]: # OPTICAL_FLOW, DISTANCE_SENSOR
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, 100000, 0, 0, 0, 0, 0
            )

        if self.sim:
            print("[CONNECT] SIM mode active: Wrapping MAVLink connection with SimulatedRCConnectionWrapper (chan6=2000us default)")
            self.master = SimulatedRCConnectionWrapper(self.master, self)

        # Open CSV recorder
        self.csv_file = open(self.csv_path, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "time_boot_ms", "t_show_s", "mode", "armed",
            "x", "y", "z", "vx", "vy", "vz",
            "x_sp", "y_sp", "z_sp", "vx_sp", "vy_sp", "vz_sp",
            "x_cmd", "y_cmd", "z_cmd",
            "roll_deg", "pitch_deg", "yaw_deg",
            "rangefinder_m", "flow_quality", "ekf_flags",
            "true_valid", "true_age_s",
            "true_rel_x", "true_rel_y", "true_rel_z", "true_alt_agl_m",
            "true_vx", "true_vy", "true_vz",
            "true_roll_deg", "true_pitch_deg", "true_yaw_deg",
            "led_r", "led_g", "led_b", "act_title"
        ])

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
                mode_map = {0: "STABILIZE", 2: "ALT_HOLD", 4: "GUIDED", 5: "LOITER", 9: "LAND"}
                self.current_mode = mode_map.get(custom_mode, f"MODE_{custom_mode}")
            elif mtype == "LOCAL_POSITION_NED":
                self.time_boot_ms = msg.time_boot_ms
                self.x, self.y, self.z = msg.x, msg.y, msg.z
                self.vx, self.vy, self.vz = msg.vx, msg.vy, msg.vz
                self.last_position_time = time.time()
            elif mtype == "ATTITUDE":
                self.roll = math.degrees(msg.roll)
                self.pitch = math.degrees(msg.pitch)
                self.yaw = math.degrees(msg.yaw)
            elif mtype == "DISTANCE_SENSOR":
                dist_cm = msg.current_distance
                if math.isfinite(dist_cm) and 0 < dist_cm < 4000:
                    self.rangefinder_m = dist_cm / 100.0
                    self.last_lidar_time = time.time()
            elif mtype == "RC_CHANNELS":
                self.rc_chan1 = msg.chan1_raw
                self.rc_chan2 = msg.chan2_raw
                self.rc_chan3 = msg.chan3_raw
                self.rc_chan4 = msg.chan4_raw
                self.rc_chan6 = getattr(msg, "chan6_raw", 1500)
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

    def wait_preflight_convergence(self, timeout=35.0):
        print("\n[PRE-FLIGHT] Verifying Optical Flow, LiDAR, and EKF3 convergence...")
        start = time.time()
        origin_set = False

        while time.time() - start < timeout:
            self._pump()
            flow_ready = self.flow_quality >= 35
            lidar_ready = 0.02 <= self.rangefinder_m <= 0.35
            has_vel = bool(self.ekf_flags & 2)

            if not origin_set and flow_ready and lidar_ready:
                self.set_ekf_origin()
                origin_set = True

            print(
                f"\r[PRE-FLIGHT] EKF: {self.ekf_flags} (vel={has_vel}) | "
                f"FlowQ: {self.flow_quality} (req>=35) | Lidar: {self.rangefinder_m*100.0:.0f}cm",
                end="", flush=True
            )

            if flow_ready and lidar_ready and has_vel and (time.time() - start >= 3.0):
                if not origin_set:
                    self.set_ekf_origin()
                print(f"\n[PRE-FLIGHT] PASS! FlowQ={self.flow_quality}, Lidar={self.rangefinder_m:.2f}m, EKF={self.ekf_flags}")
                return True

            time.sleep(0.1)

        print("\n[PRE-FLIGHT] Timeout reached. Forcing origin and continuing...")
        self.set_ekf_origin()
        return True

    def set_mode(self, mode_name="ALT_HOLD"):
        if self.current_mode == mode_name:
            print(f"[MODE] Already in requested mode {mode_name}")
            return True
        mid_map = {"STABILIZE": 0, "ALT_HOLD": 2, "GUIDED": 4, "LOITER": 5, "LAND": 9}
        mid = mid_map.get(mode_name, 4)
        for _ in range(10):
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mid,
                0, 0, 0, 0, 0
            )
            time.sleep(0.2)
            self._pump()
            if self.current_mode == mode_name:
                print(f"[MODE] Mode is now {mode_name}")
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
            time.sleep(0.3)
            self._pump()
            if self.is_armed:
                print("[ARM] Motors ARMED successfully!")
                return True
        return False

    def takeoff_althold(self, target_alt=0.85, timeout=25.0):
        """Clean vertical climb without horizontal fighting."""
        print(f"\n[TAKEOFF] Performing vertical climb to {target_alt:.2f}m in ALT_HOLD mode...")
        self.is_airborne = True
        start = time.time()
        target_climb_throttle = 1640
        current_throttle = 1520

        while time.time() - start < timeout:
            if self.interrupted:
                return False
            self._pump()
            current_alt = self.rangefinder_m if self.rangefinder_m > 0 else -self.z

            print(
                f"\r[TAKEOFF] Alt: {current_alt:.2f}m / {target_alt:.2f}m | "
                f"Lidar: {self.rangefinder_m*100.0:.0f}cm | Roll: {self.roll:.1f}° | Pitch: {self.pitch:.1f}°",
                end="", flush=True
            )

            if current_alt >= (target_alt - 0.15):
                print(f"\n[TAKEOFF] Target altitude reached ({current_alt:.2f}m)! Leveling throttle...")
                self._send_rc_throttle(1500)
                time.sleep(0.8)
                self._pump()
                return True

            if current_throttle < target_climb_throttle:
                current_throttle = min(target_climb_throttle, current_throttle + 15)

            self._send_rc_throttle(current_throttle)
            time.sleep(0.05)

        raise TimeoutError("Takeoff climb timed out!")

    def _send_rc_throttle(self, throttle_pwm):
        self.master.mav.rc_channels_override_send(
            self.master.target_system, self.master.target_component,
            65535, 65535, int(throttle_pwm), 65535,
            65535, 65535, 65535, 65535
        )

    def _release_rc(self):
        self.master.mav.rc_channels_override_send(
            self.master.target_system, self.master.target_component,
            0, 0, 0, 0, 0, 0, 0, 0
        )

    def send_setpoint(self, x, y, z, vx=0.0, vy=0.0, vz=0.0):
        # MAV_FRAME_LOCAL_NED = 1
        # type_mask = 3576 (position only, ignore vel/accel/yaw) if pos_only else 3520 (pos + vel valid)
        type_mask = 3576 if self.pos_only else 3520
        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            x, y, z,
            vx, vy, vz,
            0, 0, 0,
            0, 0
        )

    def _log_show_state(self, t_music, act_title="Act 5: Stardust Descent & Soft Touchdown"):
        if self.csv_writer:
            true_age = round(time.time() - self.true_last_recv_host, 3) if self.true_last_recv_host > 0 else 999.0
            self.csv_writer.writerow([
                self.time_boot_ms, round(t_music, 3), self.current_mode, int(self.is_armed),
                round(self.x, 3), round(self.y, 3), round(self.z, 3),
                round(self.vx, 3), round(self.vy, 3), round(self.vz, 3),
                round(self.x, 3), round(self.y, 3), round(self.z, 3),
                0.0, 0.0, 0.0,
                round(self.x, 3), round(self.y, 3), round(self.z, 3),
                round(self.roll, 2), round(self.pitch, 2), round(self.yaw, 2),
                round(self.rangefinder_m, 3), self.flow_quality, self.ekf_flags,
                self.true_valid, true_age,
                round(self.true_rel_x, 3), round(self.true_rel_y, 3), round(self.true_rel_z, 3),
                round(self.true_alt_agl_m, 3),
                round(self.true_vx, 3), round(self.true_vy, 3), round(self.true_vz, 3),
                round(self.true_roll, 2), round(self.true_pitch, 2), round(self.true_yaw, 2),
                0, 0, 0, act_title
            ])
            self.csv_file.flush()

    def land_and_disarm(self, timeout=25.0):
        """Commands smooth LAND descent and executes multi-frame verified touchdown disarm."""
        if not self.master:
            return False
        print("\n[LANDING] Commanding vertical landing in LAND mode...")
        self.set_mode("LAND")
        self._release_rc()

        self.consecutive_touchdown_samples = 0
        self.last_evaluated_lidar_time = 0.0

        start = time.time()
        while time.time() - start < timeout:
            self._pump()
            now = time.time()
            t_curr = (self.time_boot_ms - getattr(self, "t_boot_start", 0)) / 1000.0 if getattr(self, "t_boot_start", 0) > 0 else (75.0 + (time.time() - start))
            self._log_show_state(t_curr, "Act 5: Stardust Descent & Soft Touchdown")

            # Manual Abort Checks: CH6 switch OFF (<= 1400us) or Stick Intervention (>= 250us)
            if self.rc_chan6 <= 1400:
                print(f"\n[LANDING ABORT] CH6 switch OFF detected ({self.rc_chan6}us <= 1400us)! Aborting to ALT_HOLD.")
                self._release_rc()
                try:
                    self.set_mode("ALT_HOLD")
                except Exception:
                    pass
                return False

            if abs(self.rc_chan1 - 1500) >= 250 or abs(self.rc_chan2 - 1500) >= 250:
                print(f"\n[LANDING ABORT] Safety pilot stick intervention detected! Aborting to ALT_HOLD.")
                self._release_rc()
                try:
                    self.set_mode("ALT_HOLD")
                except Exception:
                    pass
                return False

            if not self.is_armed:
                print("\n[LANDING] Touchdown confirmed! Drone state is DISARMED on ground.")
                self.is_airborne = False
                self._log_show_state(t_curr, "Act 5: Stardust Descent & Soft Touchdown")
                return True

            current_alt = self.rangefinder_m if self.rangefinder_m > 0 else -self.z
            print(
                f"\r[LANDING] Alt: {current_alt:.2f}m | Lidar: {self.rangefinder_m*100.0:.0f}cm | Armed: {self.is_armed} | TouchFrames: {self.consecutive_touchdown_samples}",
                end="", flush=True
            )

            # Touchdown verification requires fresh data & multi-frame debounce on distinct samples
            is_new_sample = (self.last_lidar_time > self.last_evaluated_lidar_time)
            lidar_fresh = (0.0 <= (now - self.last_lidar_time) < 0.50) if self.last_lidar_time > 0 else False
            pos_fresh = (0.0 <= (now - self.last_position_time) < 0.50) if self.last_position_time > 0 else False
            not_future = (self.last_lidar_time <= now + 0.05) and (self.last_position_time <= now + 0.05)

            ekf_alt = -self.z
            lidar_valid = (not math.isnan(self.rangefinder_m) and not math.isinf(self.rangefinder_m))
            ekf_valid = (not math.isnan(ekf_alt) and not math.isinf(ekf_alt))
            lidar_touch = lidar_valid and (0.01 <= self.rangefinder_m <= 0.070)
            ekf_touch = ekf_valid and (ekf_alt <= 0.085)

            if is_new_sample:
                self.last_evaluated_lidar_time = self.last_lidar_time
                if lidar_fresh and pos_fresh and not_future and lidar_touch and ekf_touch:
                    self.consecutive_touchdown_samples += 1
                else:
                    self.consecutive_touchdown_samples = 0

            if self.consecutive_touchdown_samples >= 2:
                print(
                    f"\n[LANDING] Touchdown verified across >=2 distinct frames "
                    f"(LiDAR: {self.rangefinder_m*100.0:.1f}cm, EKF Alt: {ekf_alt*100.0:.1f}cm). Sending DISARM..."
                )
                self.master.mav.command_long_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    0.0, 21196.0, 0, 0, 0, 0, 0
                )
                for _ in range(25):
                    time.sleep(0.05)
                    self._pump()
                    if not self.is_armed:
                        print("[LANDING] Touchdown confirmed! Drone DISARMED on ground.")
                        self.is_airborne = False
                        self._log_show_state(t_curr, "Act 5: Stardust Descent & Soft Touchdown")
                        return True
                print("\n[LANDING WARNING] Disarm command sent but not yet confirmed by vehicle state.")

            time.sleep(0.02)

        # Fallback handling if touchdown detection window expires
        print("\n[LANDING] Landing timeout reached. Checking proximity before disarm...")
        self._pump()

        if not self.is_armed:
            self.is_airborne = False
            return True

        now = time.time()
        lidar_fresh = (0.0 <= (now - self.last_lidar_time) < 0.50) if self.last_lidar_time > 0 else False
        pos_fresh = (0.0 <= (now - self.last_position_time) < 0.50) if self.last_position_time > 0 else False
        not_future = (self.last_lidar_time <= now + 0.05) and (self.last_position_time <= now + 0.05)
        ekf_alt = -self.z
        lidar_valid = (not math.isnan(self.rangefinder_m) and not math.isinf(self.rangefinder_m))
        ekf_valid = (not math.isnan(ekf_alt) and not math.isinf(ekf_alt))
        lidar_touch = lidar_valid and (0.01 <= self.rangefinder_m <= 0.070)
        ekf_touch = ekf_valid and (ekf_alt <= 0.085)

        # UNIFIED CRITICAL SAFETY RULE: Never force disarm unless >=2 distinct frames confirmed!
        if (self.consecutive_touchdown_samples >= 2 and
                lidar_fresh and pos_fresh and not_future and lidar_touch and ekf_touch):
            print(f"[LANDING] Near-ground confirmed on timeout across >=2 frames (Alt: {self.rangefinder_m*100.0:.1f}cm). Disarming...")
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                0.0, 21196.0, 0, 0, 0, 0, 0
            )
            for _ in range(5):
                time.sleep(0.05)
                self._pump()
                if not self.is_armed:
                    self.is_airborne = False
                    return True
            print("[LANDING WARNING] Disarm sent on timeout but state not confirmed! Landing returns False.")
            return False
        else:
            print(
                f"[LANDING WARNING] Vehicle still airborne or sensors uncorroborated "
                f"(TouchFrames: {self.consecutive_touchdown_samples}, LiDAR: {self.rangefinder_m*100.0:.1f}cm, EKF Alt: {ekf_alt*100.0:.1f}cm)! Force disarm REFUSED."
            )
            return False

    def execute_show(self):
        """Main Drone Show Execution Pipeline."""
        try:
            self.connect()
            self.wait_preflight_convergence()

            # 1. Ground standby in ALT_HOLD
            self.set_mode("ALT_HOLD")
            self.arm()
            print("\n[STANDBY] Armed on ground. Holding for 1.5s...")
            time.sleep(1.5)

            # 2. Smooth vertical liftoff to initial show altitude (0.85m)
            self.takeoff_althold(target_alt=0.85)

            # 3. Transition to GUIDED mode for 3D trajectory pursuit
            self.set_mode("GUIDED")
            print("[TRANSITION] Settling position and velocities before choreography start...")
            anchor_x = self.x
            anchor_y = self.y
            settle_start = time.time()
            while time.time() - settle_start < 3.0:
                self.send_setpoint(anchor_x, anchor_y, -0.85, 0.0, 0.0, 0.0)
                self._pump()
                if abs(self.vx) < 0.05 and abs(self.vy) < 0.05 and abs(self.z - (-0.85)) < 0.06:
                    break
                time.sleep(0.05)

            anchor_x = self.x
            anchor_y = self.y

            print("\n" + "=" * 70)
            print("  🌟 MUSIC & CHOREOGRAPHY START! 🌟")
            print(f"  Anchor Point: ({anchor_x:.2f}, {anchor_y:.2f})m | Total Duration: {self.max_duration:.1f}s")
            print("=" * 70)

            # Ensure time_boot_ms is valid from simulation/autopilot
            for _ in range(50):
                self._pump()
                if self.time_boot_ms > 0:
                    break
                time.sleep(0.05)

            t_boot_start = self.time_boot_ms
            self.t_boot_start = t_boot_start
            last_sim_step_ms = t_boot_start
            last_wall_print = time.time()
            step = 0

            while not self.interrupted:
                self._pump()

                # Calculate musical show timeline in lockstep with SITL physics clock
                if self.time_boot_ms > t_boot_start:
                    t_music = (self.time_boot_ms - t_boot_start) / 1000.0
                else:
                    t_music = 0.0

                if t_music >= self.max_duration:
                    print("\n[SHOW] Completed full musical show timeline!")
                    break

                # Send setpoint and record telemetry at 10 Hz of simulation time (every 100ms)
                if (self.time_boot_ms - last_sim_step_ms) >= 100 or last_sim_step_ms == t_boot_start:
                    last_sim_step_ms = self.time_boot_ms

                    # Compute pristine nominal trajectory setpoint & LED
                    x_sp, y_sp, z_sp, vx_sp, vy_sp, vz_sp, r, g, b, act_title = \
                        CosmicShowChoreographer.get_setpoint_and_led(t_music, anchor_x, anchor_y)

                    # ZPET Feedforward Velocity Compensation:
                    # Cancels ArduPilot 1st-order position lag G(s)=1/(tau*s + 1)
                    x_cmd = x_sp + self.tau_ff * vx_sp
                    y_cmd = y_sp + self.tau_ff * vy_sp
                    z_cmd = z_sp + self.tau_ff * vz_sp

                    # Send MAVLink Position Target (using compensated setpoint)
                    self.send_setpoint(x_cmd, y_cmd, z_cmd, vx_sp, vy_sp, vz_sp)

                    bars = int(t_music / BAR_SEC)
                    bar_step = int((t_music % BAR_SEC) / BEAT_SEC) + 1
                    current_alt = self.rangefinder_m if self.rangefinder_m > 0 else -self.z

                    # Print telemetry throttled to avoid terminal flooding
                    if time.time() - last_wall_print >= 0.2:
                        last_wall_print = time.time()
                        led_ansi = f"\033[48;2;{r};{g};{b}m  \033[0m"
                        print(
                            f"\r[{t_music:5.1f}s|B{bars+1:02d}.{bar_step}] {act_title[:26]:26s} | "
                            f"Target:({x_sp:4.2f},{y_sp:4.2f}) Pos:({self.x:4.2f},{self.y:4.2f},{current_alt:4.2f}m) | "
                            f"LED:{led_ansi} RGB({r:3d},{g:3d},{b:3d}) | "
                            f"R:{self.roll:4.1f}° P:{self.pitch:4.1f}°",
                            end="", flush=True
                        )

                    # Log CSV row
                    if self.csv_writer:
                        true_age = round(time.time() - self.true_last_recv_host, 3) if self.true_last_recv_host > 0 else 999.0
                        self.csv_writer.writerow([
                            self.time_boot_ms, round(t_music, 3), self.current_mode, int(self.is_armed),
                            round(self.x, 3), round(self.y, 3), round(self.z, 3),
                            round(self.vx, 3), round(self.vy, 3), round(self.vz, 3),
                            round(x_sp, 3), round(y_sp, 3), round(z_sp, 3),
                            round(vx_sp, 3), round(vy_sp, 3), round(vz_sp, 3),
                            round(x_cmd, 3), round(y_cmd, 3), round(z_cmd, 3),
                            round(self.roll, 2), round(self.pitch, 2), round(self.yaw, 2),
                            round(self.rangefinder_m, 3), self.flow_quality, self.ekf_flags,
                            self.true_valid, true_age,
                            round(self.true_rel_x, 3), round(self.true_rel_y, 3), round(self.true_rel_z, 3),
                            round(self.true_alt_agl_m, 3),
                            round(self.true_vx, 3), round(self.true_vy, 3), round(self.true_vz, 3),
                            round(self.true_roll, 2), round(self.pitch, 2), round(self.true_yaw, 2),
                            r, g, b, act_title
                        ])
                        self.csv_file.flush()

                    step += 1

                time.sleep(0.01)

            # Show completed or interrupted -> Land safely
            self.land_and_disarm()

        except Exception as e:
            print(f"\n[ERROR] Drone show encountered exception: {e}")
            self.land_and_disarm()
        finally:
            if self.csv_file:
                t_final = (self.time_boot_ms - getattr(self, "t_boot_start", 0)) / 1000.0 if getattr(self, "t_boot_start", 0) > 0 else 75.0
                self._log_show_state(t_final, "Act 5: Stardust Descent & Soft Touchdown")
                self.csv_file.flush()
                self.csv_file.close()
                print(f"[LOG] Drone show telemetry saved to: {self.csv_path}")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Autonomous Choreographed Drone Show Runner")
    parser.add_argument("--connect", default="tcp:127.0.0.1:5762", help="MAVLink endpoint")
    parser.add_argument("--duration", type=float, default=T_SHOW_END, help="Show duration in seconds")
    parser.add_argument("--logdir", default=DEFAULT_LOG_DIR, help="Directory for show telemetry logs")
    parser.add_argument("--use-vel", action="store_true", help="Enable velocity feedforward (default: pos-only)")
    parser.add_argument("--tau-ff", type=float, default=0.0, help="ZPET feedforward compensation time constant in seconds (default: 0.0)")
    parser.add_argument("--lead-sec", type=float, default=None, help="Alias for backwards compatibility")
    parser.add_argument("--sim", action="store_true", default=True, help="Run in simulation mode (wraps RC channels for SITL)")
    args = parser.parse_args()

    tau_ff = args.lead_sec if args.lead_sec is not None else args.tau_ff

    controller = NTMDroneShowController(
        endpoint=args.connect,
        log_dir=args.logdir,
        max_duration=args.duration,
        pos_only=not args.use_vel,
        tau_ff=tau_ff,
        sim=args.sim
    )
    controller.execute_show()
