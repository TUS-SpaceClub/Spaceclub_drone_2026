"""
Drone Show Ground Control Station (GCS) - 10m x 10m Arena
Designed for Space Club Drone Show & Autonomous Animal/Pattern Flights.
"""
import customtkinter as ctk
import tkinter as tk
import math
import threading
import asyncio
import time
import os
import csv
import datetime
from pathlib import Path
from bleak import BleakClient, BleakScanner

# =====================================================
# BLE Configuration Defaults
# =====================================================
DEFAULT_DEVICE_NAME = "Drone_XIAO_1"
UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
UART_RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
UART_TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

ctk.set_appearance_mode("Dark")
ctk.set_default_color_theme("blue")

# =====================================================
# Preset Drone Show Formations (Coordinates in Meters within 10m x 10m)
# =====================================================
SHOW_PATTERNS = {
    "None (Free Flight)": [],
    "Hover & Hold (0, 0)": [(0.0, 0.0)],
    "Circle (r=2.0m)": [
        (2.0 * math.cos(math.radians(deg)), 2.0 * math.sin(math.radians(deg)))
        for deg in range(0, 360, 15)
    ],
    "Figure 8 (8の字 6m)": [
        (2.2 * math.sin(math.radians(deg)), 1.5 * math.sin(math.radians(2 * deg)))
        for deg in range(0, 360, 10)
    ],
    "Star (星型 5点星 5m)": [
        # Outer r=2.5m, Inner r=1.1m 5-pointed star
        (
            (2.5 if i % 2 == 0 else 1.1) * math.cos(math.radians(i * 36 - 90)),
            (2.5 if i % 2 == 0 else 1.1) * math.sin(math.radians(i * 36 - 90))
        )
        for i in range(11)
    ],
    "Animal: Bird / Wing (鳥 つばさ)": [
        # Nose/Beak -> Right Wingtip -> Breast -> Left Wingtip -> Tail -> Nose
        (2.5, 0.0), (1.5, 1.5), (0.5, 3.5), (-0.5, 2.0), (-0.5, 0.5),
        (-2.2, 0.0), (-0.5, -0.5), (-0.5, -2.0), (0.5, -3.5), (1.5, -1.5), (2.5, 0.0)
    ],
    "Animal: Dolphin Jump (イルカ 跳躍)": [
        # Arched curve mimicking a leaping dolphin
        (1.5, 3.0), (2.5, 1.8), (3.0, 0.0), (2.4, -1.8), (1.2, -3.0),
        (0.2, -3.5), (-1.2, -3.0), (-0.5, -1.5), (0.2, 0.0), (0.6, 1.8), (1.5, 3.0)
    ],
    "Animal: Cat Face (ネコ 輪郭)": [
        # Chin -> Right Cheek -> Right Ear Tip -> Top Head -> Left Ear Tip -> Left Cheek -> Chin
        (-2.0, 0.0), (-1.2, 1.8), (0.5, 2.2), (2.4, 2.0), (1.4, 0.0),
        (2.4, -2.0), (0.5, -2.2), (-1.2, -1.8), (-2.0, 0.0)
    ],
    "Box Orbit (4点周回 4m x 4m)": [
        (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0), (-2.0, -2.0), (2.0, -2.0)
    ]
}


class DroneShowGCS(ctk.CTk):
    """
    Dedicated Drone Show Ground Control Station (GCS).
    Features:
    - 10m x 10m Arena Display with Safety Margins & Grid
    - Live Drone Position, Heading (Yaw), Altitude, and Trajectory Trail
    - Animal / Show Choreography Pattern Overlays (Bird, Dolphin, Cat, Star, Fig8, Circle)
    - Artificial Horizon HUD (Pitch / Roll)
    - Real-time Telemetry (LiDAR Altitude, Optical Flow Quality, Armed, Flight Mode)
    - Pilot Override / RC Intervention Detection
    - BLE Telemetry link with auto-reconnect & device scanner
    - Standalone Demo / Simulation Mode for offline testing
    - Automated CSV Flight Recording
    """

    def __init__(self):
        super().__init__()
        self.title("SPACE CLUB - DRONE SHOW GCS (10m x 10m Arena)")
        self.geometry("1480x1000")
        self.minsize(1280, 850)

        # --- Drone Telemetry State ---
        self.pitch = 0.0
        self.roll = 0.0
        self.yaw = 0.0
        self.pos_x = 0.0       # Forward relative to origin (m)
        self.pos_y = 0.0       # Right relative to origin (m)
        self.raw_pos_x = 0.0
        self.raw_pos_y = 0.0
        self.raw_yaw = 0.0
        self.pos_x_offset = 0.0
        self.pos_y_offset = 0.0
        self.yaw_offset = 0.0
        self.altitude = 0.0    # LiDAR AGL (m)
        self.raw_altitude = 0.0
        self.alt_offset = 0.0
        self.drone_state = 0
        self.is_armed = 0
        self.flight_mode = "DISCONNECTED"
        self.failsafe = 0
        self.flow_qual = 0
        self.reject_reason = "NONE"
        self.pilot_override = False

        # --- Trajectory Trail History ---
        self.trajectory_history = []  # list of (pos_x, pos_y)
        self.max_trail_points = 1200

        # --- Show Mission Timer & State ---
        self.mission_start_time = None
        self.is_mission_running = False
        self.current_pattern_name = "Animal: Bird / Wing (鳥 つばさ)"

        # --- Demo / Simulation Mode ---
        self.demo_mode = False
        self.demo_angle = 0.0

        # --- CSV Logging Setup ---
        self.log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "flight_logs")
        if not os.path.exists(self.log_dir):
            try:
                os.makedirs(self.log_dir)
            except Exception:
                pass

        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = os.path.join(self.log_dir, f"droneshow_log_{timestamp}.csv")
        try:
            self.csv_file = open(self.csv_path, mode='w', newline='', encoding='utf-8')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                "Time", "Armed", "Mode", "Rel_X_m", "Rel_Y_m",
                "Alt_m", "Yaw_deg", "Roll_deg", "Pitch_deg",
                "FlowQual", "Failsafe", "Pattern", "Override"
            ])
            self.csv_file.flush()
        except Exception:
            self.csv_file = None
            self.csv_writer = None

        # --- Async & BLE State ---
        self.packet_count = 0
        self.telemetry_hz = 0.0
        self.last_fps_time = time.time()
        self.ble_client = None
        self.ble_loop = asyncio.new_event_loop()
        self.ble_thread = None
        self.is_connected = False
        self.device_name = DEFAULT_DEVICE_NAME

        # Build UI
        self._setup_layout()
        self._setup_header()
        self._setup_left_panel_arena()
        self._setup_right_panel_hud_telemetry()
        self._setup_right_panel_controls()

        # Initial Canvas Render
        self.draw_hud()
        self.update_arena()

        # Background Periodic Refresh
        self.after(100, self._periodic_ui_update)

    # =====================================================
    # UI Layout & Panels
    # =====================================================
    def _setup_layout(self):
        self.grid_columnconfigure(0, weight=3) # Left: 10m x 10m Arena Map
        self.grid_columnconfigure(1, weight=2) # Right: HUD, Telemetry, Controls
        self.grid_rowconfigure(1, weight=1)

    def _setup_header(self):
        self.header_frame = ctk.CTkFrame(self, height=65, corner_radius=0, fg_color="#181D24")
        self.header_frame.grid(row=0, column=0, columnspan=2, sticky="ew")

        # Title
        self.lbl_title = ctk.CTkLabel(
            self.header_frame,
            text="SPACE CLUB  |  DRONE SHOW GCS",
            font=ctk.CTkFont(size=20, weight="bold"),
            text_color="#00D2D3"
        )
        self.lbl_title.pack(side="left", padx=20, pady=12)

        # Device Name Entry
        self.lbl_dev = ctk.CTkLabel(self.header_frame, text="Device:", font=ctk.CTkFont(size=13))
        self.lbl_dev.pack(side="left", padx=(10, 4), pady=12)

        self.entry_device = ctk.CTkEntry(self.header_frame, width=140)
        self.entry_device.insert(0, DEFAULT_DEVICE_NAME)
        self.entry_device.pack(side="left", padx=(0, 10), pady=12)

        # Connect Button
        self.btn_connect = ctk.CTkButton(
            self.header_frame,
            text="CONNECT BLE",
            fg_color="#0984E3",
            hover_color="#0768B2",
            width=130,
            command=self.toggle_ble_connection
        )
        self.btn_connect.pack(side="left", padx=5, pady=12)

        # Scan Devices Button
        self.btn_scan = ctk.CTkButton(
            self.header_frame,
            text="SCAN",
            fg_color="#636E72",
            hover_color="#4B5458",
            width=70,
            command=self.scan_ble_devices
        )
        self.btn_scan.pack(side="left", padx=5, pady=12)

        # Demo Mode Toggle
        self.btn_demo = ctk.CTkButton(
            self.header_frame,
            text="DEMO SIM: OFF",
            fg_color="#4B6584",
            hover_color="#384C63",
            width=120,
            command=self.toggle_demo_mode
        )
        self.btn_demo.pack(side="left", padx=10, pady=12)

        # Connection Status Badge
        self.lbl_status = ctk.CTkLabel(
            self.header_frame,
            text="BLE: DISCONNECTED",
            text_color="#FF4757",
            font=ctk.CTkFont(size=15, weight="bold")
        )
        self.lbl_status.pack(side="right", padx=20, pady=12)

    def _setup_left_panel_arena(self):
        """10m x 10m Arena Display with High-Contrast Grid & Pattern Overlay."""
        self.left_panel = ctk.CTkFrame(self, fg_color="#12161C")
        self.left_panel.grid(row=1, column=0, padx=(15, 8), pady=15, sticky="nsew")

        # Top Control Bar in Arena Panel
        self.arena_ctrl_frame = ctk.CTkFrame(self.left_panel, fg_color="transparent")
        self.arena_ctrl_frame.pack(fill="x", padx=15, pady=(10, 5))

        self.lbl_arena_title = ctk.CTkLabel(
            self.arena_ctrl_frame,
            text="FLIGHT ARENA (四方 10m × 10m)",
            font=ctk.CTkFont(size=17, weight="bold"),
            text_color="#E0E6ED"
        )
        self.lbl_arena_title.pack(side="left")

        # Pattern Selector Dropdown
        self.pattern_var = ctk.StringVar(value=self.current_pattern_name)
        self.menu_pattern = ctk.CTkOptionMenu(
            self.arena_ctrl_frame,
            values=list(SHOW_PATTERNS.keys()),
            variable=self.pattern_var,
            command=self._on_pattern_selected,
            width=220,
            fg_color="#2D3436",
            button_color="#0984E3"
        )
        self.menu_pattern.pack(side="right", padx=5)

        self.btn_clear_trail = ctk.CTkButton(
            self.arena_ctrl_frame,
            text="CLEAR TRAIL",
            width=100,
            fg_color="#34495E",
            command=self.clear_trajectory_trail
        )
        self.btn_clear_trail.pack(side="right", padx=5)

        self.btn_zero_origin = ctk.CTkButton(
            self.arena_ctrl_frame,
            text="SET ORIGIN (0,0)",
            width=120,
            fg_color="#2C3E50",
            hover_color="#1A252F",
            command=self.reset_origin
        )
        self.btn_zero_origin.pack(side="right", padx=5)

        # 10m x 10m Canvas
        self.arena_canvas = tk.Canvas(
            self.left_panel,
            width=760,
            height=760,
            bg="#0B0E14",
            highlightthickness=2,
            highlightbackground="#232B38"
        )
        self.arena_canvas.pack(pady=5, padx=10, expand=True)

        # Mission Timer & Big Takeoff / Abort Bar below Arena
        self.timer_frame = ctk.CTkFrame(self.left_panel, fg_color="#181D24")
        self.timer_frame.pack(fill="x", padx=15, pady=(5, 12))

        self.lbl_timer_title = ctk.CTkLabel(self.timer_frame, text="SHOW TIME", font=ctk.CTkFont(size=12))
        self.lbl_timer_title.pack(side="left", padx=(15, 5))

        self.lbl_mission_timer = ctk.CTkLabel(
            self.timer_frame,
            text="00:00.0",
            font=ctk.CTkFont(size=30, weight="bold"),
            text_color="#F1C40F"
        )
        self.lbl_mission_timer.pack(side="left", padx=10)

        self.btn_mission_start = ctk.CTkButton(
            self.timer_frame,
            text="START SHOW CHOREOGRAPHY",
            font=ctk.CTkFont(size=14, weight="bold"),
            fg_color="#00B894",
            hover_color="#00A383",
            height=40,
            command=self.toggle_mission
        )
        self.btn_mission_start.pack(side="right", padx=15, pady=8)

    def _setup_right_panel_hud_telemetry(self):
        """Right Top: Artificial Horizon HUD & Live Sensor Telemetry Cards."""
        self.right_panel = ctk.CTkFrame(self, fg_color="#12161C")
        self.right_panel.grid(row=1, column=1, padx=(8, 15), pady=15, sticky="nsew")

        # Top Section: HUD + Large Digital Altitude Readout
        self.hud_box = ctk.CTkFrame(self.right_panel, fg_color="#181D24")
        self.hud_box.pack(fill="x", padx=15, pady=(15, 8))

        self.hud_canvas = tk.Canvas(
            self.hud_box,
            width=230,
            height=230,
            bg="#1B4F72",
            highlightthickness=2,
            highlightbackground="#2E4053"
        )
        self.hud_canvas.pack(side="left", padx=12, pady=12)

        # Altitude & Primary Indicators
        self.alt_display_frame = ctk.CTkFrame(self.hud_box, fg_color="transparent")
        self.alt_display_frame.pack(side="left", fill="both", expand=True, padx=10, pady=10)

        self.lbl_alt_header = ctk.CTkLabel(self.alt_display_frame, text="LiDAR AGL ALTITUDE", font=ctk.CTkFont(size=12), text_color="#A4B0BE")
        self.lbl_alt_header.pack(anchor="w", pady=(5, 0))

        self.lbl_altitude = ctk.CTkLabel(
            self.alt_display_frame,
            text="0.00 m",
            font=ctk.CTkFont(size=36, weight="bold"),
            text_color="#00D2D3"
        )
        self.lbl_altitude.pack(anchor="w", pady=(0, 5))

        self.lbl_pos_coords = ctk.CTkLabel(
            self.alt_display_frame,
            text="X: +0.00 m | Y: +0.00 m",
            font=ctk.CTkFont(size=14, weight="bold"),
            text_color="#F5F6FA"
        )
        self.lbl_pos_coords.pack(anchor="w", pady=2)

        self.lbl_att_deg = ctk.CTkLabel(
            self.alt_display_frame,
            text="Roll: 0.0° | Pitch: 0.0° | Yaw: 0.0°",
            font=ctk.CTkFont(size=12),
            text_color="#747D8C"
        )
        self.lbl_att_deg.pack(anchor="w", pady=2)

        self.lbl_rate = ctk.CTkLabel(
            self.alt_display_frame,
            text="DATA RATE: 0.0 Hz",
            font=ctk.CTkFont(size=11, weight="bold"),
            text_color="#2ED573"
        )
        self.lbl_rate.pack(anchor="w", pady=(8, 0))

        # Status Grid Cards (Armed, Mode, Flow Qual, Override, Failsafe)
        self.status_cards = ctk.CTkFrame(self.right_panel, fg_color="#181D24")
        self.status_cards.pack(fill="x", padx=15, pady=6)
        self.status_cards.grid_columnconfigure((0, 1), weight=1)

        # Armed Card
        self.card_armed = ctk.CTkFrame(self.status_cards, fg_color="#222B38", corner_radius=6)
        self.card_armed.grid(row=0, column=0, padx=5, pady=5, sticky="ew")
        self.lbl_card_armed_title = ctk.CTkLabel(self.card_armed, text="ARM STATUS", font=ctk.CTkFont(size=11))
        self.lbl_card_armed_title.pack(pady=(4, 0))
        self.lbl_card_armed = ctk.CTkLabel(self.card_armed, text="DISARMED", text_color="#FF4757", font=ctk.CTkFont(size=15, weight="bold"))
        self.lbl_card_armed.pack(pady=(0, 4))

        # Flight Mode Card
        self.card_mode = ctk.CTkFrame(self.status_cards, fg_color="#222B38", corner_radius=6)
        self.card_mode.grid(row=0, column=1, padx=5, pady=5, sticky="ew")
        self.lbl_card_mode_title = ctk.CTkLabel(self.card_mode, text="FLIGHT MODE", font=ctk.CTkFont(size=11))
        self.lbl_card_mode_title.pack(pady=(4, 0))
        self.lbl_card_mode = ctk.CTkLabel(self.card_mode, text="STABILIZE", text_color="#ECCC68", font=ctk.CTkFont(size=15, weight="bold"))
        self.lbl_card_mode.pack(pady=(0, 4))

        # Optical Flow Quality Card
        self.card_flow = ctk.CTkFrame(self.status_cards, fg_color="#222B38", corner_radius=6)
        self.card_flow.grid(row=1, column=0, padx=5, pady=5, sticky="ew")
        self.lbl_card_flow_title = ctk.CTkLabel(self.card_flow, text="OPTICAL FLOW QUAL", font=ctk.CTkFont(size=11))
        self.lbl_card_flow_title.pack(pady=(4, 0))
        self.lbl_card_flow = ctk.CTkLabel(self.card_flow, text="QUAL: 0 (NG)", text_color="#FF4757", font=ctk.CTkFont(size=15, weight="bold"))
        self.lbl_card_flow.pack(pady=(0, 4))

        # Pilot Override / Intervention Card
        self.card_override = ctk.CTkFrame(self.status_cards, fg_color="#222B38", corner_radius=6)
        self.card_override.grid(row=1, column=1, padx=5, pady=5, sticky="ew")
        self.lbl_card_override_title = ctk.CTkLabel(self.card_override, text="PILOT RC OVERRIDE", font=ctk.CTkFont(size=11))
        self.lbl_card_override_title.pack(pady=(4, 0))
        self.lbl_card_override = ctk.CTkLabel(self.card_override, text="NORMAL", text_color="#2ED573", font=ctk.CTkFont(size=15, weight="bold"))
        self.lbl_card_override.pack(pady=(0, 4))

    def _setup_right_panel_controls(self):
        """Right Bottom: Quick Flight Action Buttons, Manual Send & Event Log."""
        self.ctrl_frame = ctk.CTkFrame(self.right_panel, fg_color="#181D24")
        self.ctrl_frame.pack(fill="both", expand=True, padx=15, pady=(6, 15))

        self.lbl_actions = ctk.CTkLabel(self.ctrl_frame, text="FLIGHT CONTROL & ACTIONS", font=ctk.CTkFont(size=14, weight="bold"))
        self.lbl_actions.pack(pady=(8, 6))

        # Action Buttons Grid
        self.btn_grid = ctk.CTkFrame(self.ctrl_frame, fg_color="transparent")
        self.btn_grid.pack(fill="x", padx=10)
        self.btn_grid.grid_columnconfigure((0, 1, 2), weight=1)

        # Takeoff (Guided 0.8m)
        self.btn_takeoff = ctk.CTkButton(
            self.btn_grid,
            text="AUTO TAKEOFF",
            fg_color="#0984E3",
            hover_color="#0768B2",
            height=34,
            command=lambda: self.send_command("TAKEOFF")
        )
        self.btn_takeoff.grid(row=0, column=0, padx=4, pady=4, sticky="ew")

        # Loiter Hold
        self.btn_loiter = ctk.CTkButton(
            self.btn_grid,
            text="LOITER HOLD",
            fg_color="#00CEC9",
            hover_color="#00A8A3",
            text_color="#1E272E",
            font=ctk.CTkFont(weight="bold"),
            height=34,
            command=lambda: self.send_command("LOITER")
        )
        self.btn_loiter.grid(row=0, column=1, padx=4, pady=4, sticky="ew")

        # Land
        self.btn_land = ctk.CTkButton(
            self.btn_grid,
            text="AUTO LAND",
            fg_color="#E17055",
            hover_color="#B8553F",
            height=34,
            command=lambda: self.send_command("LAND")
        )
        self.btn_land.grid(row=0, column=2, padx=4, pady=4, sticky="ew")

        # Row 2: AltHold, Stabilize, Emergency Disarm
        self.btn_althold = ctk.CTkButton(
            self.btn_grid,
            text="ALT_HOLD",
            fg_color="#6C5CE7",
            hover_color="#5646C0",
            height=34,
            command=lambda: self.send_command("ALTHOLD")
        )
        self.btn_althold.grid(row=1, column=0, padx=4, pady=4, sticky="ew")

        self.btn_stabilize = ctk.CTkButton(
            self.btn_grid,
            text="STABILIZE",
            fg_color="#636E72",
            hover_color="#4B5458",
            height=34,
            command=lambda: self.send_command("STABILIZE")
        )
        self.btn_stabilize.grid(row=1, column=1, padx=4, pady=4, sticky="ew")

        self.btn_emergency = ctk.CTkButton(
            self.btn_grid,
            text="EMERGENCY STOP",
            fg_color="#D63031",
            hover_color="#A82324",
            font=ctk.CTkFont(weight="bold"),
            height=34,
            command=lambda: self.send_command("EMERGENCY_DISARM")
        )
        self.btn_emergency.grid(row=1, column=2, padx=4, pady=4, sticky="ew")

        # Manual Command Bar
        self.cmd_bar = ctk.CTkFrame(self.ctrl_frame, fg_color="transparent")
        self.cmd_bar.pack(fill="x", padx=10, pady=(10, 4))

        self.entry_cmd = ctk.CTkEntry(self.cmd_bar, placeholder_text="Enter custom command (e.g. CIRCLE, PATTERN, ALT)...")
        self.entry_cmd.pack(side="left", fill="x", expand=True, padx=(0, 6))

        self.btn_send_cmd = ctk.CTkButton(self.cmd_bar, text="SEND", width=80, command=self.send_manual_entry)
        self.btn_send_cmd.pack(side="right")

        # Scrollable Terminal Log Box
        self.log_box = ctk.CTkTextbox(self.ctrl_frame, height=110, font=ctk.CTkFont(family="Consolas", size=12))
        self.log_box.pack(fill="both", expand=True, padx=10, pady=(6, 10))
        self.log_msg("Space Club Drone Show GCS Initialized.")
        self.log_msg(f"Arena: 10.0m x 10.0m | Log file: {os.path.basename(self.csv_path)}")

    # =====================================================
    # 10m x 10m Arena Rendering
    # =====================================================
    def update_arena(self):
        """Renders the 10m x 10m Drone Show arena, trajectory, and drone."""
        self.arena_canvas.delete("all")
        cw = max(200, self.arena_canvas.winfo_width())
        ch = max(200, self.arena_canvas.winfo_height())
        cx, cy = cw / 2.0, ch / 2.0

        # Arena bounds: 10.0m x 10.0m (-5.0m to +5.0m in X and Y)
        # Margin around canvas edges: 40px
        margin = 45.0
        drawable_size = min(cw - 2 * margin, ch - 2 * margin)
        scale = drawable_size / 10.0 # pixels per meter (approx 65 px/m)

        def to_canvas(x_m, y_m):
            """
            Converts arena coordinates (X forward, Y right) to canvas pixels.
            X+ is UP (North, -screen Y), Y+ is RIGHT (East, +screen X).
            """
            px = cx + (y_m * scale)
            py = cy - (x_m * scale)
            return px, py

        # 1. Outer Arena Boundary (10m x 10m)
        p_tl = to_canvas(5.0, -5.0)
        p_br = to_canvas(-5.0, 5.0)
        self.arena_canvas.create_rectangle(
            p_tl[0], p_tl[1], p_br[0], p_br[1],
            outline="#E74C3C", width=3, fill="#0F1318"
        )

        # 2. Safety Caution Keep-In Perimeter (8m x 8m inner boundary: -4m to +4m)
        s_tl = to_canvas(4.0, -4.0)
        s_br = to_canvas(-4.0, 4.0)
        self.arena_canvas.create_rectangle(
            s_tl[0], s_tl[1], s_br[0], s_br[1],
            outline="#F39C12", width=1, dash=(4, 4)
        )

        # 3. Grid Lines (Every 1m fine, every 5m major)
        for m in range(-5, 6):
            # Horizontal lines (along Y)
            y1_x, y1_y = to_canvas(m, -5.0)
            y2_x, y2_y = to_canvas(m, 5.0)
            is_axis = (m == 0)
            color = "#3A4750" if is_axis else "#1E272E"
            width = 2 if is_axis else 1
            self.arena_canvas.create_line(y1_x, y1_y, y2_x, y2_y, fill=color, width=width)

            # Vertical lines (along X)
            x1_x, x1_y = to_canvas(5.0, m)
            x2_x, x2_y = to_canvas(-5.0, m)
            self.arena_canvas.create_line(x1_x, x1_y, x2_x, x2_y, fill=color, width=width)

            # Axis coordinate labels
            if m != 0 and m % 2 == 0:
                lx, ly = to_canvas(-5.3, m)
                self.arena_canvas.create_text(lx, ly, text=f"{m:+d}m", fill="#747D8C", font=("Arial", 9))
                ty_x, ty_y = to_canvas(m, -5.4)
                self.arena_canvas.create_text(ty_x, ty_y, text=f"{m:+d}m", fill="#747D8C", font=("Arial", 9))

        # 4. Concentric Range Circles (Radius 1m, 2m, 3m, 4m)
        for r in [1.0, 2.0, 3.0, 4.0]:
            r_px = r * scale
            self.arena_canvas.create_oval(
                cx - r_px, cy - r_px, cx + r_px, cy + r_px,
                outline="#2C3E50", width=1, dash=(3, 3)
            )

        # 5. Takeoff Pad (Center 1m diameter Circle + "H")
        pad_r = 0.5 * scale
        self.arena_canvas.create_oval(
            cx - pad_r, cy - pad_r, cx + pad_r, cy + pad_r,
            outline="#00CEC9", width=2, fill="#12232E"
        )
        self.arena_canvas.create_text(cx, cy, text="H", fill="#00CEC9", font=("Arial", 16, "bold"))

        # 6. Dimension Labels & Arrows (10.0m on Left and Top)
        # Left side dimension arrow
        arr_lx = p_tl[0] - 18
        self.arena_canvas.create_line(arr_lx, p_tl[1], arr_lx, p_br[1], fill="#E74C3C", arrow=tk.BOTH, width=2)
        self.arena_canvas.create_text(arr_lx - 12, cy, text="10.0 m", fill="#E74C3C", font=("Arial", 11, "bold"), angle=90)

        # Top dimension arrow
        arr_ty = p_tl[1] - 18
        self.arena_canvas.create_line(p_tl[0], arr_ty, p_br[0], arr_ty, fill="#E74C3C", arrow=tk.BOTH, width=2)
        self.arena_canvas.create_text(cx, arr_ty - 12, text="10.0 m", fill="#E74C3C", font=("Arial", 11, "bold"))

        # 7. Selected Show Formation Choreography Path Overlay
        pattern_pts = SHOW_PATTERNS.get(self.current_pattern_name, [])
        if len(pattern_pts) >= 2:
            poly_coords = []
            for pt in pattern_pts:
                px, py = to_canvas(pt[0], pt[1])
                poly_coords.extend([px, py])
            self.arena_canvas.create_line(
                *poly_coords,
                fill="#F1C40F", width=2, dash=(6, 4)
            )
            # Draw waypoints as small gold dots
            for idx, pt in enumerate(pattern_pts):
                px, py = to_canvas(pt[0], pt[1])
                self.arena_canvas.create_oval(px-3, py-3, px+3, py+3, fill="#F39C12", outline="")

        # 8. Trajectory Trail History (Drone actual path)
        if len(self.trajectory_history) >= 2:
            trail_coords = []
            for (hx, hy) in self.trajectory_history:
                tx, ty = to_canvas(hx, hy)
                trail_coords.extend([tx, ty])
            self.arena_canvas.create_line(
                *trail_coords,
                fill="#2ED573", width=2
            )

        # 9. Drone Icon & Heading Vector
        dx, dy = to_canvas(self.pos_x, self.pos_y)

        # Drone heading direction from Yaw (yaw in radians; 0 rad = +X forward = upwards on screen)
        # In screen coords: up is -Y, right is +X
        yaw_rad = self.yaw
        head_len = 24.0
        hx = dx + head_len * math.sin(yaw_rad)
        hy = dy - head_len * math.cos(yaw_rad)

        # Heading pointer arrow
        self.arena_canvas.create_line(dx, dy, hx, hy, fill="#FF4757", arrow=tk.LAST, width=3)

        # Drone Body (Quadcopter Cross + Rotors)
        arm_len = 14.0
        # 4 arms at 45 deg relative to heading
        for angle_deg in [45, 135, 225, 315]:
            rad = yaw_rad + math.radians(angle_deg)
            rx = dx + arm_len * math.sin(rad)
            ry = dy - arm_len * math.cos(rad)
            self.arena_canvas.create_line(dx, dy, rx, ry, fill="#E0E6ED", width=2)
            # Motor / Rotor disc
            rotor_color = "#00D2D3" if self.is_armed else "#747D8C"
            self.arena_canvas.create_oval(rx-4, ry-4, rx+4, ry+4, fill=rotor_color, outline="#FFFFFF", width=1)

        # Central drone hub dot
        hub_color = "#2ED573" if self.is_armed else "#E74C3C"
        self.arena_canvas.create_oval(dx-6, dy-6, dx+6, dy+6, fill=hub_color, outline="#FFFFFF", width=2)

        # Drone altitude & coordinate text tag
        tag_text = f"Alt: {self.altitude:.2f}m\n({self.pos_x:+.2f}, {self.pos_y:+.2f})"
        self.arena_canvas.create_text(dx + 20, dy - 15, text=tag_text, fill="#F5F6FA", font=("Arial", 10, "bold"), anchor="w")

    # =====================================================
    # HUD Artificial Horizon
    # =====================================================
    def draw_hud(self):
        """Draws the Head-Up Display (Pitch / Roll artificial horizon)."""
        self.hud_canvas.delete("all")
        cx, cy = 115, 115
        w, h = 230, 230

        # Sky background
        self.hud_canvas.create_rectangle(0, 0, w, h, fill="#2980B9", width=0)

        angle_rad = self.roll
        px_per_deg = 2.8
        pitch_offset = self.pitch * 57.2958 * px_per_deg

        dx = 300 * math.cos(angle_rad)
        dy = 300 * math.sin(angle_rad)
        x1, y1 = cx - dx, cy + dy + pitch_offset
        x2, y2 = cx + dx, cy - dy + pitch_offset

        px = 300 * math.sin(angle_rad)
        py = 300 * math.cos(angle_rad)

        # Ground Polygon
        self.hud_canvas.create_polygon(x1, y1, x2, y2, x2-px, y2+py, x1-px, y1+py, fill="#6E473B", outline="")

        # Horizon Line
        self.hud_canvas.create_line(x1, y1, x2, y2, fill="#FFFFFF", width=2)

        # Pitch Ladder
        for p in [-20, -10, 10, 20]:
            poff = p * px_per_deg
            lx1 = cx - 25 * math.cos(angle_rad) - px * (poff / 300)
            ly1 = cy + 25 * math.sin(angle_rad) + py * (poff / 300) + pitch_offset
            lx2 = cx + 25 * math.cos(angle_rad) - px * (poff / 300)
            ly2 = cy - 25 * math.sin(angle_rad) + py * (poff / 300) + pitch_offset
            self.hud_canvas.create_line(lx1, ly1, lx2, ly2, fill="#FFFFFF", width=1)

        # Center Aircraft Reticle
        self.hud_canvas.create_line(cx - 18, cy, cx - 6, cy, fill="#F1C40F", width=3)
        self.hud_canvas.create_line(cx + 6, cy, cx + 18, cy, fill="#F1C40F", width=3)
        self.hud_canvas.create_line(cx, cy - 6, cx, cy + 6, fill="#F1C40F", width=3)

    # =====================================================
    # Telemetry Updates & Periodic Loop
    # =====================================================
    def _periodic_ui_update(self):
        """Called every 100ms on the main GUI thread to refresh displays."""
        if self.demo_mode:
            self._update_demo_step()

        # Update labels
        self.lbl_altitude.configure(text=f"{self.altitude:.2f} m")
        self.lbl_pos_coords.configure(text=f"X: {self.pos_x:+.2f} m | Y: {self.pos_y:+.2f} m")
        self.lbl_att_deg.configure(
            text=f"Roll: {math.degrees(self.roll):.1f}° | Pitch: {math.degrees(self.pitch):.1f}° | Yaw: {math.degrees(self.yaw):.1f}°"
        )
        self.lbl_rate.configure(text=f"DATA RATE: {self.telemetry_hz:.1f} Hz")

        # Status Cards
        if self.is_armed:
            self.card_armed.configure(fg_color="#1E372F")
            self.lbl_card_armed.configure(text="ARMED", text_color="#2ED573")
        else:
            self.card_armed.configure(fg_color="#371E24")
            self.lbl_card_armed.configure(text="DISARMED", text_color="#FF4757")

        mode_colors = {
            "LOI": "#00CEC9", "LOITER": "#00CEC9",
            "GUI": "#0984E3", "GUIDED": "#0984E3",
            "ALT": "#F1C40F", "ALTHOLD": "#F1C40F",
            "STB": "#E67E22", "STABILIZE": "#E67E22",
            "LAND": "#9B59B6", "FLW": "#2ECC71"
        }
        m_color = mode_colors.get(self.flight_mode.upper(), "#ECCC68")
        self.lbl_card_mode.configure(text=self.flight_mode, text_color=m_color)

        # Flow quality
        if self.flow_qual >= 35:
            self.lbl_card_flow.configure(text=f"QUAL: {self.flow_qual} (OK)", text_color="#2ED573")
        else:
            self.lbl_card_flow.configure(text=f"QUAL: {self.flow_qual} (LOW)", text_color="#FF4757")

        # Pilot override
        if self.pilot_override:
            self.card_override.configure(fg_color="#3D2E14")
            self.lbl_card_override.configure(text="OVERRIDE ACTIVE", text_color="#FFA502")
        else:
            self.card_override.configure(fg_color="#222B38")
            self.lbl_card_override.configure(text="NORMAL", text_color="#2ED573")

        # Update Show Mission Timer
        if self.is_mission_running and self.mission_start_time:
            elapsed = time.time() - self.mission_start_time
            mins = int(elapsed // 60)
            secs = int(elapsed % 60)
            tenths = int((elapsed * 10) % 10)
            self.lbl_mission_timer.configure(text=f"{mins:02d}:{secs:02d}.{tenths}")

        # Re-render Canvas
        self.draw_hud()
        self.update_arena()

        self.after(100, self._periodic_ui_update)

    def log_msg(self, msg):
        self.log_box.insert("end", f"[{datetime.datetime.now().strftime('%H:%M:%S')}] {msg}\n")
        self.log_box.see("end")

    def reset_origin(self):
        """Sets the current position as (0, 0, 0) origin."""
        self.pos_x_offset = self.raw_pos_x
        self.pos_y_offset = self.raw_pos_y
        self.alt_offset = self.raw_altitude
        self.clear_trajectory_trail()
        self.log_msg("Origin reset: current position set to (0, 0).")

    def clear_trajectory_trail(self):
        self.trajectory_history.clear()
        self.update_arena()

    def _on_pattern_selected(self, choice):
        self.current_pattern_name = choice
        self.log_msg(f"Selected show pattern: {choice}")
        self.update_arena()

    def toggle_mission(self):
        if not self.is_mission_running:
            self.is_mission_running = True
            self.mission_start_time = time.time()
            self.btn_mission_start.configure(text="STOP SHOW / HOLD", fg_color="#E74C3C", hover_color="#C0392B")
            self.log_msg(f"SHOW STARTED: Executing '{self.current_pattern_name}'")
            # Send pattern trigger to drone
            self.send_command("CIRCLE" if "Circle" in self.current_pattern_name else "PATTERN")
        else:
            self.is_mission_running = False
            self.btn_mission_start.configure(text="START SHOW CHOREOGRAPHY", fg_color="#00B894", hover_color="#00A383")
            self.log_msg("SHOW STOPPED: Returned to Loiter/AltHold.")
            self.send_command("LOITER")

    # =====================================================
    # Demo Simulation Mode (Offline Testing)
    # =====================================================
    def toggle_demo_mode(self):
        self.demo_mode = not self.demo_mode
        if self.demo_mode:
            self.btn_demo.configure(text="DEMO SIM: ON", fg_color="#00B894")
            self.is_armed = 1
            self.flight_mode = "LOI"
            self.flow_qual = 92
            self.log_msg("Demo Simulation Mode activated. Synthetic flight active.")
        else:
            self.btn_demo.configure(text="DEMO SIM: OFF", fg_color="#4B6584")
            self.is_armed = 0
            self.flight_mode = "DISCONNECTED"
            self.flow_qual = 0
            self.log_msg("Demo Simulation Mode stopped.")

    def _update_demo_step(self):
        """Simulates drone flying along the selected pattern."""
        self.demo_angle += 0.04
        pts = SHOW_PATTERNS.get(self.current_pattern_name, [])
        if pts and len(pts) > 2:
            idx = int(self.demo_angle * 3) % len(pts)
            target = pts[idx]
            # Smooth interpolation
            self.pos_x += (target[0] - self.pos_x) * 0.12
            self.pos_y += (target[1] - self.pos_y) * 0.12
            self.yaw = math.atan2(target[1] - self.pos_y, target[0] - self.pos_x + 1e-5)
        else:
            # Gentle hover noise
            self.pos_x = 0.3 * math.sin(self.demo_angle * 0.7)
            self.pos_y = 0.2 * math.cos(self.demo_angle * 0.5)
            self.yaw = 0.1 * math.sin(self.demo_angle * 0.3)

        self.altitude = 0.80 + 0.04 * math.sin(self.demo_angle * 1.5)
        self.roll = 0.05 * math.sin(self.demo_angle * 2.0)
        self.pitch = 0.04 * math.cos(self.demo_angle * 1.8)

        # Record trail
        self.trajectory_history.append((self.pos_x, self.pos_y))
        if len(self.trajectory_history) > self.max_trail_points:
            self.trajectory_history.pop(0)

        # Write simulated telemetry to CSV log
        if self.csv_writer:
            now = time.time()
            self.csv_writer.writerow([
                round(now, 3), self.is_armed, self.flight_mode,
                round(self.pos_x, 3), round(self.pos_y, 3), round(self.altitude, 3),
                round(math.degrees(self.yaw), 1), round(math.degrees(self.roll), 1),
                round(math.degrees(self.pitch), 1), self.flow_qual, self.failsafe,
                f"DEMO:{self.current_pattern_name}", int(self.pilot_override)
            ])
            self.csv_file.flush()

    # =====================================================
    # BLE Async Communication
    # =====================================================
    def toggle_ble_connection(self):
        if self.is_connected:
            self.log_msg("Disconnecting BLE...")
            if self.ble_loop and self.ble_loop.is_running():
                asyncio.run_coroutine_threadsafe(self.ble_disconnect_async(), self.ble_loop)
        else:
            dev_name = self.entry_device.get().strip() or DEFAULT_DEVICE_NAME
            self.device_name = dev_name
            self.log_msg(f"Initiating BLE connection to '{self.device_name}'...")
            self.btn_connect.configure(text="CONNECTING...", state="disabled")
            self.lbl_status.configure(text="BLE: SCANNING...", text_color="#FFA502")
            self.ble_thread = threading.Thread(target=self._start_ble_loop, daemon=True)
            self.ble_thread.start()

    def _start_ble_loop(self):
        asyncio.set_event_loop(self.ble_loop)
        self.ble_loop.run_until_complete(self.ble_connect_async())

    async def ble_connect_async(self):
        try:
            device = await BleakScanner.find_device_by_name(self.device_name, timeout=6.0)
            if not device:
                self.log_msg(f"ERROR: Device '{self.device_name}' not found. Check power and name.")
                self.after(0, lambda: self.btn_connect.configure(text="CONNECT BLE", state="normal", fg_color="#0984E3"))
                self.after(0, lambda: self.lbl_status.configure(text="BLE: NOT FOUND", text_color="#FF4757"))
                return

            self.ble_client = BleakClient(device, disconnected_callback=self._on_ble_disconnected)
            await self.ble_client.connect()
            self.is_connected = True
            self.log_msg(f"Connected to '{self.device_name}' successfully!")
            self.after(0, self._on_ble_connected_ui)

            await self.ble_client.start_notify(UART_TX_CHAR_UUID, self._ble_rx_handler)
            while self.is_connected:
                await asyncio.sleep(1.0)

        except Exception as e:
            self.log_msg(f"BLE Exception: {e}")
            self.is_connected = False
            self.after(0, lambda: self.btn_connect.configure(text="CONNECT BLE", state="normal", fg_color="#0984E3"))
            self.after(0, lambda: self.lbl_status.configure(text="BLE: ERROR", text_color="#FF4757"))

    async def ble_disconnect_async(self):
        if self.ble_client and self.ble_client.is_connected:
            await self.ble_client.disconnect()

    def _on_ble_connected_ui(self):
        self.btn_connect.configure(text="DISCONNECT", state="normal", fg_color="#C0392B")
        self.lbl_status.configure(text="BLE: CONNECTED", text_color="#2ED573")

    def _on_ble_disconnected(self, client):
        self.is_connected = False
        self.log_msg("BLE Disconnected.")
        self.after(0, lambda: self.btn_connect.configure(text="CONNECT BLE", state="normal", fg_color="#0984E3"))
        self.after(0, lambda: self.lbl_status.configure(text="BLE: DISCONNECTED", text_color="#FF4757"))

    def scan_ble_devices(self):
        """Scans nearby BLE devices and lists their names in the log box."""
        self.log_msg("Scanning nearby BLE devices for 4 seconds...")
        threading.Thread(target=self._scan_thread, daemon=True).start()

    def _scan_thread(self):
        async def _scan():
            devices = await BleakScanner.discover(timeout=4.0)
            self.log_msg(f"Discovered {len(devices)} BLE devices:")
            found_target = False
            for d in devices:
                name = d.name or "Unknown"
                if "xiao" in name.lower() or "drone" in name.lower():
                    self.log_msg(f"  ★ MATCH: {name} ({d.address})")
                    found_target = True
                else:
                    self.log_msg(f"    {name} ({d.address})")
            if not found_target:
                self.log_msg("Tip: If XIAO is not listed, re-plug USB/battery and verify Bluetooth.")

        new_loop = asyncio.new_event_loop()
        new_loop.run_until_complete(_scan())

    def _ble_rx_handler(self, sender, data):
        """Parses telemetry lines sent by XIAO over BLE."""
        try:
            line = data.decode('utf-8', errors='ignore').strip()
            # Calculate Hz
            now = time.time()
            self.packet_count += 1
            if now - self.last_fps_time >= 1.0:
                self.telemetry_hz = self.packet_count / (now - self.last_fps_time)
                self.packet_count = 0
                self.last_fps_time = now

            parts = line.split(',')
            # Format A (12 fields - direct telemetry): armed, mode, posX, posY, alt, yawDeg, rollDeg, pitchDeg, flowQual, failsafe, pattern, override
            # Example: "0,STB,0.00,-0.00,0.03,-0.0,0.5,-0.3,38,0,Seq,0"
            if len(parts) == 12:
                self.is_armed = int(parts[0])
                self.flight_mode = parts[1]
                self.raw_pos_x = float(parts[2])
                self.raw_pos_y = float(parts[3])
                self.raw_altitude = float(parts[4])
                self.raw_yaw = math.radians(float(parts[5]))
                self.roll = math.radians(float(parts[6]))
                self.pitch = math.radians(float(parts[7]))
                self.flow_qual = int(parts[8])
                self.failsafe = int(parts[9])
                self.pilot_override = (int(parts[11]) != 0)
                self.drone_state = 1

            # Format B (13 fields - legacy format): timeMs, rollRad, pitchRad, yawRad, localX, localY, alt, state, armed, mode, failsafe, flowQual, rejectReason
            elif len(parts) >= 8:
                self.roll = float(parts[1])
                self.pitch = float(parts[2])
                self.raw_yaw = float(parts[3])
                self.raw_pos_x = float(parts[4])
                self.raw_pos_y = float(parts[5])
                self.raw_altitude = float(parts[6])
                self.drone_state = int(parts[7])

                if len(parts) >= 13:
                    self.is_armed = int(parts[8])
                    self.flight_mode = parts[9]
                    self.failsafe = int(parts[10])
                    self.flow_qual = int(parts[11])
                    self.reject_reason = parts[12]
                    self.pilot_override = ("STICK" in self.reject_reason or "OVERRIDE" in self.reject_reason)
            else:
                return

            # Relative offsets
            self.pos_x = self.raw_pos_x - self.pos_x_offset
            self.pos_y = self.raw_pos_y - self.pos_y_offset
            self.yaw = self.raw_yaw - self.yaw_offset
            self.altitude = self.raw_altitude - self.alt_offset

            # Update trajectory trail
            self.trajectory_history.append((self.pos_x, self.pos_y))
            if len(self.trajectory_history) > self.max_trail_points:
                self.trajectory_history.pop(0)

            # Write to CSV log
            if self.csv_writer:
                self.csv_writer.writerow([
                    round(now, 3), self.is_armed, self.flight_mode,
                    round(self.pos_x, 3), round(self.pos_y, 3), round(self.altitude, 3),
                    round(math.degrees(self.yaw), 1), round(math.degrees(self.roll), 1),
                    round(math.degrees(self.pitch), 1), self.flow_qual, self.failsafe,
                    self.current_pattern_name, int(self.pilot_override)
                ])
                self.csv_file.flush()

        except Exception as e:
            pass

    # =====================================================
    # Command Dispatching
    # =====================================================
    def send_manual_entry(self):
        cmd = self.entry_cmd.get().strip()
        if cmd:
            self.send_command(cmd)
            self.entry_cmd.delete(0, "end")

    def send_command(self, cmd_str):
        self.log_msg(f"Sending Command: {cmd_str}")
        if self.demo_mode:
            self.log_msg(f"[DEMO SIM] Executed {cmd_str}")
            return

        if not self.is_connected or not self.ble_client:
            self.log_msg("ERROR: Cannot send command. BLE is not connected.")
            return

        async def _write():
            try:
                payload = (cmd_str + "\n").encode('utf-8')
                await self.ble_client.write_gatt_char(UART_RX_CHAR_UUID, payload, response=False)
                self.log_msg(f"Sent: {cmd_str}")
            except Exception as ex:
                self.log_msg(f"Command Error: {ex}")

        asyncio.run_coroutine_threadsafe(_write(), self.ble_loop)


if __name__ == "__main__":
    app = DroneShowGCS()
    app.mainloop()
