import customtkinter as ctk
import tkinter as tk
import math
import threading
import asyncio
import time
import os
import sys
import csv
import datetime
from bleak import BleakClient, BleakScanner

# Local trajectory generator for individual maneuvers
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    import trajectory_generator as tg
except ImportError:
    tg = None

# =====================================================
# BLE Configuration Settings
# =====================================================
DEVICE_NAME = "Drone_XIAO_1"
UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
UART_RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
UART_TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

ctk.set_appearance_mode("Dark")
ctk.set_default_color_theme("blue")

class ModernDroneGCS(ctk.CTk):
    """
    Main Ground Control Station (GCS) UI Class.
    Handles rendering of the Radar, HUD, Telemetry, and BLE commands.
    """
    def __init__(self):
        super().__init__()
        self.title("DRONE_CONTROL")
        self.geometry("1200x720")
        
        # --- Drone Telemetry State ---
        self.pitch = 0.0
        self.roll = 0.0
        self.yaw = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.raw_pos_x = 0.0
        self.raw_pos_y = 0.0
        self.raw_yaw = 0.0
        self.pos_x_offset = 0.0
        self.pos_y_offset = 0.0
        self.yaw_offset = 0.0
        self.altitude = 0.0
        self.raw_altitude = 0.0
        self.alt_offset = 0.0
        self.drone_state = 0
        self.is_armed = 0
        self.was_armed = 0
        self.flight_mode = "UNKNOWN"
        self.failsafe = 0
        self.flow_qual = 0
        self.reject_reason = "NONE"
        
        # --- Trajectory Trail State ---
        self.trajectory = []

        # --- Mission Timer State ---
        self.mission_start_time = None
        self.is_mission_running = False
        
        # --- CSV Logging Setup ---
        self.log_dir = "flight_logs"
        if not os.path.exists(self.log_dir):
            os.makedirs(self.log_dir)
        
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = os.path.join(self.log_dir, f"flight_log_{timestamp}.csv")
        self.csv_file = open(self.csv_path, mode='w', newline='', encoding='utf-8')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time", "Armed", "Mode", "Flow_Qual", "Rel_X_m", "Rel_Y_m", 
            "Rel_Alt_m", "Yaw_rad", "Roll_rad", "Pitch_rad", 
            "Raw_X", "Raw_Y", "Failsafe", "Reject_Reason"
        ])
        self.csv_file.flush()
        
        # --- Async Loop Setup ---
        self.packet_count = 0
        self.telemetry_hz = 0.0
        self.last_fps_time = time.time()
        
        # --- BLE State ---
        self.ble_client = None
        self.ble_loop = asyncio.new_event_loop()
        self.ble_thread = None
        self.is_connected = False

        # --- Trajectory Streaming State ---
        self.active_trajectory_task = None
        self.is_trajectory_streaming = False
        
        # Initialize UI Components
        self._setup_layout()
        self._setup_header()
        self._setup_left_panel_radar()
        self._setup_right_panel_hud()
        self._setup_right_panel_controls()
        
        # Initial Render
        self.draw_hud()
        self.update_radar()

    # =================================================
    # UI Setup Methods
    # =================================================

    def _setup_layout(self):
        """Configure main grid weights."""
        self.grid_columnconfigure(0, weight=1) # Extra window space goes to the map.
        self.grid_columnconfigure(1, weight=0) # Right panel keeps fixed comfortable width
        self.grid_rowconfigure(1, weight=1)
        
    def _setup_header(self):
        """Setup the top header bar with title and connection status."""
        self.header_frame = ctk.CTkFrame(self, height=60, corner_radius=0)
        self.header_frame.grid(row=0, column=0, columnspan=2, sticky="ew")
        
        self.lbl_title = ctk.CTkLabel(self.header_frame, text="DRONE_CONTROL", font=ctk.CTkFont(size=20, weight="bold"))
        self.lbl_title.pack(side="left", padx=20, pady=15)
        
        self.btn_connect = ctk.CTkButton(self.header_frame, text="CONNECT BLE", fg_color="#2980B9", command=self.toggle_ble_connection)
        self.btn_connect.pack(side="left", padx=20, pady=15)

        self.lbl_status = ctk.CTkLabel(self.header_frame, text="BLE_STATE: DISCONNECTED", text_color="#FF0000", font=ctk.CTkFont(size=16, weight="bold"))
        self.lbl_status.pack(side="right", padx=20, pady=15)
        
    def _setup_left_panel_radar(self):
        """Setup the left panel containing the large responsive radar view."""
        self.left_panel = ctk.CTkFrame(self)
        self.left_panel.grid(row=1, column=0, padx=(10, 5), pady=10, sticky="nsew")
        
        self.lbl_radar = ctk.CTkLabel(self.left_panel, text="RADAR / RELATIVE POSITION", font=ctk.CTkFont(size=18, weight="bold"))
        self.lbl_radar.pack(pady=(8, 0))

        self.map_zoom = 1.0
        toolbar = ctk.CTkFrame(self.left_panel, fg_color="transparent")
        toolbar.pack(fill="x", padx=10, pady=4)
        ctk.CTkButton(toolbar, text="−", width=36, command=lambda: self.set_map_zoom(self.map_zoom / 1.25)).pack(side="left", padx=2)
        ctk.CTkButton(toolbar, text="＋", width=36, command=lambda: self.set_map_zoom(self.map_zoom * 1.25)).pack(side="left", padx=2)
        ctk.CTkButton(toolbar, text="全体表示", width=78, command=lambda: self.set_map_zoom(1.0)).pack(side="left", padx=2)
        self.lbl_map_zoom = ctk.CTkLabel(toolbar, text="1.0× / 会場全体")
        self.lbl_map_zoom.pack(side="left", padx=8)
        
        self.btn_mission_start = ctk.CTkButton(self.left_panel, text="MISSION START", fg_color="#27AE60", hover_color="#1E8449", command=self.toggle_mission)
        self.btn_mission_start.pack(side="bottom", pady=(2, 8), padx=10, fill="x")

        self.lbl_mission_timer = ctk.CTkLabel(self.left_panel, text="00:00.0", font=ctk.CTkFont(size=26, weight="bold"), text_color="#F1C40F")
        self.lbl_mission_timer.pack(side="bottom", pady=0)

        self.radar_canvas = tk.Canvas(self.left_panel, width=320, height=300, bg="#1a1a1a", highlightthickness=0)
        self.radar_canvas.pack(padx=5, pady=5, fill="both", expand=True)
        self.radar_canvas.bind("<Configure>", lambda event: self.update_radar())
        # Dummy drone dot (will be replaced by polygon on update)
        self.drone_dot = self.radar_canvas.create_oval(0, 0, 0, 0, fill="#00FF00")
        
    def _setup_right_panel_hud(self):
        """Setup the top half of the right panel containing HUD and Altitude metrics."""
        self.right_panel = ctk.CTkScrollableFrame(self, label_text="TELEMETRY & CONTROLS")
        self.right_panel.grid(row=1, column=1, padx=15, pady=10, sticky="nsew")
        
        # HUD & Altitude Frame
        self.hud_frame = ctk.CTkFrame(self.right_panel, fg_color="transparent")
        self.hud_frame.pack(pady=5, fill="x")
        
        # HUD Canvas
        self.hud_canvas = tk.Canvas(self.hud_frame, width=200, height=200, bg="#2980B9", highlightthickness=2, highlightbackground="#34495E")
        self.hud_canvas.pack(side="left", padx=5)
        
        # Altitude & Hz Text Display
        self.data_frame = ctk.CTkFrame(self.hud_frame, fg_color="transparent")
        self.data_frame.pack(side="left", padx=5, fill="y", expand=True)
        
        self.lbl_alt_title = ctk.CTkLabel(self.data_frame, text="ALTITUDE", font=ctk.CTkFont(size=12))
        self.lbl_alt_title.pack(pady=(5,0))
        
        self.lbl_altitude = ctk.CTkLabel(self.data_frame, text="0.00 m", text_color="#00FFFF", font=ctk.CTkFont(size=28, weight="bold"))
        self.lbl_altitude.pack(pady=2)
        
        self.lbl_freq = ctk.CTkLabel(self.data_frame, text="RATE: 0.0 Hz", text_color="#00FF00", font=ctk.CTkFont(size=12))
        self.lbl_freq.pack(pady=1)
        
        self.lbl_armed = ctk.CTkLabel(self.data_frame, text="ARMED: NO", font=ctk.CTkFont(size=12))
        self.lbl_armed.pack(pady=1)
        
        self.lbl_mode = ctk.CTkLabel(self.data_frame, text="MODE: UNKNOWN", font=ctk.CTkFont(size=13, weight="bold"))
        self.lbl_mode.pack(pady=1)

        self.lbl_state = ctk.CTkLabel(self.data_frame, text="STATE: STANDBY", text_color="#3498DB", font=ctk.CTkFont(size=12, weight="bold"))
        self.lbl_state.pack(pady=1)
        
        self.lbl_failsafe = ctk.CTkLabel(self.data_frame, text="FAILSAFE: OK", font=ctk.CTkFont(size=12))
        self.lbl_failsafe.pack(pady=1)
        
        self.lbl_flow = ctk.CTkLabel(self.data_frame, text="FLOW QUAL: 0", font=ctk.CTkFont(size=12))
        self.lbl_flow.pack(pady=1)

        self.lbl_reject = ctk.CTkLabel(self.right_panel, text="REJECT REASON: NONE", text_color="#FF9900", font=ctk.CTkFont(size=12, weight="bold"))
        self.lbl_reject.pack(pady=(2, 6))

    def _setup_right_panel_controls(self):
        """Setup the bottom half of the right panel containing Buttons and Terminal."""
        self.lbl_cmd = ctk.CTkLabel(self.right_panel, text="FLIGHT & MISSION CONTROLS", font=ctk.CTkFont(size=14, weight="bold"))
        self.lbl_cmd.pack(pady=(10,5))
        
        # Flight Mode & Intervention Buttons (Side by Side in a subframe)
        self.mode_btn_frame = ctk.CTkFrame(self.right_panel, fg_color="transparent")
        self.mode_btn_frame.pack(fill="x", padx=10, pady=4)
        self.mode_btn_frame.grid_columnconfigure(0, weight=1)
        self.mode_btn_frame.grid_columnconfigure(1, weight=1)

        self.btn_loiter = ctk.CTkButton(self.mode_btn_frame, text="LOITER (5)", fg_color="#27AE60", hover_color="#1E8449", height=38, font=ctk.CTkFont(size=12, weight="bold"), command=lambda: self.send_auto_command("LOITER", self.btn_loiter))
        self.btn_loiter.grid(row=0, column=0, padx=4, sticky="ew")

        self.btn_althold = ctk.CTkButton(self.mode_btn_frame, text="ALTHOLD (2)", fg_color="#2980B9", hover_color="#1F618D", height=38, font=ctk.CTkFont(size=12, weight="bold"), command=lambda: self.send_auto_command("ALTHOLD", self.btn_althold))
        self.btn_althold.grid(row=0, column=1, padx=4, sticky="ew")

        # Emergency & Auto Mission Buttons
        self.safety_btn_frame = ctk.CTkFrame(self.right_panel, fg_color="transparent")
        self.safety_btn_frame.pack(fill="x", padx=10, pady=4)
        self.safety_btn_frame.grid_columnconfigure(0, weight=1)
        self.safety_btn_frame.grid_columnconfigure(1, weight=1)

        self.btn_abort = ctk.CTkButton(self.safety_btn_frame, text="⚠ ABORT (手動奪還)", fg_color="#C0392B", hover_color="#922B21", height=38, font=ctk.CTkFont(size=12, weight="bold"), command=lambda: self.send_auto_command("ABORT", self.btn_abort))
        self.btn_abort.grid(row=0, column=0, padx=4, sticky="ew")

        self.btn_land = ctk.CTkButton(self.safety_btn_frame, text="LAND (自動着陸)", fg_color="#D35400", hover_color="#A04000", height=38, font=ctk.CTkFont(size=12, weight="bold"), command=lambda: self.send_auto_command("LAND", self.btn_land))
        self.btn_land.grid(row=0, column=1, padx=4, sticky="ew")

        self.btn_test_mission = ctk.CTkButton(self.right_panel, text="START TAKEOFF TEST MISSION", fg_color="#8E44AD", hover_color="#732D91", height=34, font=ctk.CTkFont(size=12, weight="bold"), command=lambda: self.send_auto_command("START", self.btn_test_mission))
        self.btn_test_mission.pack(pady=4, padx=10, fill="x")

        # --- Individual Flight Maneuver Verification Buttons ---
        self.lbl_maneuvers = ctk.CTkLabel(self.right_panel, text="INDIVIDUAL MANEUVER VERIFICATION (実機演目検証)", font=ctk.CTkFont(size=13, weight="bold"), text_color="#3498DB")
        self.lbl_maneuvers.pack(pady=(12, 4))

        self.maneuver_frame1 = ctk.CTkFrame(self.right_panel, fg_color="transparent")
        self.maneuver_frame1.pack(fill="x", padx=10, pady=2)
        self.maneuver_frame1.grid_columnconfigure(0, weight=1)
        self.maneuver_frame1.grid_columnconfigure(1, weight=1)

        self.btn_m_hover = ctk.CTkButton(self.maneuver_frame1, text="1. ホバリング (Hover 3s)", fg_color="#16A085", hover_color="#117A65", height=32, font=ctk.CTkFont(size=11, weight="bold"), command=lambda: self.start_maneuver_verification("hover", 3.0, self.btn_m_hover))
        self.btn_m_hover.grid(row=0, column=0, padx=3, pady=2, sticky="ew")

        self.btn_m_step1 = ctk.CTkButton(self.maneuver_frame1, text="2. 50cm往復 (Step1 50cm)", fg_color="#16A085", hover_color="#117A65", height=32, font=ctk.CTkFont(size=11, weight="bold"), command=lambda: self.start_maneuver_verification("step1_50cm", 10.0, self.btn_m_step1))
        self.btn_m_step1.grid(row=0, column=1, padx=3, pady=2, sticky="ew")

        self.maneuver_frame2 = ctk.CTkFrame(self.right_panel, fg_color="transparent")
        self.maneuver_frame2.pack(fill="x", padx=10, pady=2)
        self.maneuver_frame2.grid_columnconfigure(0, weight=1)
        self.maneuver_frame2.grid_columnconfigure(1, weight=1)

        self.btn_m_hcircle = ctk.CTkButton(self.maneuver_frame2, text="3. 水平円旋回 (Horiz Circle)", fg_color="#2980B9", hover_color="#1F618D", height=32, font=ctk.CTkFont(size=11, weight="bold"), command=lambda: self.start_maneuver_verification("hcircle", 12.0, self.btn_m_hcircle))
        self.btn_m_hcircle.grid(row=0, column=0, padx=3, pady=2, sticky="ew")

        self.btn_m_vcircle = ctk.CTkButton(self.maneuver_frame2, text="4. 垂直円旋回 (Vert Circle)", fg_color="#2980B9", hover_color="#1F618D", height=32, font=ctk.CTkFont(size=11, weight="bold"), command=lambda: self.start_maneuver_verification("vcircle", 12.0, self.btn_m_vcircle))
        self.btn_m_vcircle.grid(row=0, column=1, padx=3, pady=2, sticky="ew")

        self.maneuver_frame3 = ctk.CTkFrame(self.right_panel, fg_color="transparent")
        self.maneuver_frame3.pack(fill="x", padx=10, pady=2)
        self.maneuver_frame3.grid_columnconfigure(0, weight=1)
        self.maneuver_frame3.grid_columnconfigure(1, weight=1)

        self.btn_m_spiral = ctk.CTkButton(self.maneuver_frame3, text="5. 上昇旋回 (Spiral +0.5m)", fg_color="#8E44AD", hover_color="#732D91", height=32, font=ctk.CTkFont(size=11, weight="bold"), command=lambda: self.start_maneuver_verification("spiral", 14.0, self.btn_m_spiral))
        self.btn_m_spiral.grid(row=0, column=0, padx=3, pady=2, sticky="ew")

        self.btn_m_fig8 = ctk.CTkButton(self.maneuver_frame3, text="6. 水平8の字 (Figure-8)", fg_color="#8E44AD", hover_color="#732D91", height=32, font=ctk.CTkFont(size=11, weight="bold"), command=lambda: self.start_maneuver_verification("figure8", 16.0, self.btn_m_fig8))
        self.btn_m_fig8.grid(row=0, column=1, padx=3, pady=2, sticky="ew")

        self.maneuver_frame4 = ctk.CTkFrame(self.right_panel, fg_color="transparent")
        self.maneuver_frame4.pack(fill="x", padx=10, pady=2)
        self.maneuver_frame4.grid_columnconfigure(0, weight=1)
        self.maneuver_frame4.grid_columnconfigure(1, weight=1)

        self.btn_m_diamond = ctk.CTkButton(self.maneuver_frame4, text="7. ダイヤモンド (Diamond)", fg_color="#D35400", hover_color="#BA4A00", height=32, font=ctk.CTkFont(size=11, weight="bold"), command=lambda: self.start_maneuver_verification("diamond", 14.0, self.btn_m_diamond))
        self.btn_m_diamond.grid(row=0, column=0, padx=3, pady=2, sticky="ew")

        self.btn_m_stop = ctk.CTkButton(self.maneuver_frame4, text="⏹ STOP MANEUVER (LOITER)", fg_color="#C0392B", hover_color="#922B21", height=32, font=ctk.CTkFont(size=11, weight="bold"), command=self.stop_maneuver_trajectory)
        self.btn_m_stop.grid(row=0, column=1, padx=3, pady=2, sticky="ew")
        
        self.cmd_entry = ctk.CTkEntry(self.right_panel, placeholder_text="Manual Command string (e.g. FLOW, ALT, STB)...")
        self.cmd_entry.pack(pady=(8,3), padx=10, fill="x")
        
        self.btn_send = ctk.CTkButton(self.right_panel, text="SEND COMMAND", height=28, command=self.send_manual_command)
        self.btn_send.pack(pady=2, padx=10, fill="x")
        
        self.log_box = ctk.CTkTextbox(self.right_panel, height=90)
        self.log_box.pack(pady=6, padx=10, fill="x")
        self.log_msg("GCS Initialized. Press Connect BLE.")

    # =================================================
    # Drawing & Rendering
    # =================================================

    def log_msg(self, msg):
        self.log_box.insert("end", f"> {msg}\n")
        self.log_box.see("end")

    def toggle_mission(self):
        if not self.is_mission_running:
            self.is_mission_running = True
            self.mission_start_time = time.time()
            self.btn_mission_start.configure(text="MISSION STOP", fg_color="#C0392B", hover_color="#922B21")
            self.log_msg("Mission Timer Started")
            self.update_timer()
        else:
            self.is_mission_running = False
            self.btn_mission_start.configure(text="MISSION START", fg_color="#27AE60", hover_color="#1E8449")
            self.log_msg("Mission Timer Stopped")

    def update_timer(self):
        if self.is_mission_running and self.mission_start_time is not None:
            elapsed = time.time() - self.mission_start_time
            mins = int(elapsed // 60)
            secs = int(elapsed % 60)
            decis = int((elapsed * 10) % 10)
            self.lbl_mission_timer.configure(text=f"{mins:02d}:{secs:02d}.{decis}")
            self.after(100, self.update_timer)

    def draw_hud(self):
        """Draw the Head-Up Display showing artificial horizon (Pitch/Roll)."""
        self.hud_canvas.delete("all")
        cx, cy = 125, 125
        w, h = 250, 250
        
        # Background Sky
        self.hud_canvas.create_rectangle(0, 0, w, h, fill="#3498DB", width=0)
        
        angle_rad = self.roll
        px_per_deg = 3.0 # Scaling factor for pitch translation
        pitch_offset = self.pitch * 57.2958 * px_per_deg 
        
        # Ground Polygon points calculated dynamically
        dx = 400 * math.cos(angle_rad)
        dy = 400 * math.sin(angle_rad)
        x1, y1 = cx - dx, cy + dy + pitch_offset
        x2, y2 = cx + dx, cy - dy + pitch_offset
        
        px = 400 * math.sin(angle_rad)
        py = 400 * math.cos(angle_rad)
        
        self.hud_canvas.create_polygon(x1, y1, x2, y2, x2-px, y2+py, x1-px, y1+py, fill="#8D6E63", outline="") 
        
        # Horizon Line
        self.hud_canvas.create_line(x1, y1, x2, y2, fill="#FFFFFF", width=2)
        
        # Pitch Ladder (Fixed to horizon)
        for p in [-20, -10, 10, 20]:
            poff = p * px_per_deg
            lx1 = cx - 30 * math.cos(angle_rad) - px*(poff/400)
            ly1 = cy + 30 * math.sin(angle_rad) + py*(poff/400) + pitch_offset
            lx2 = cx + 30 * math.cos(angle_rad) - px*(poff/400)
            ly2 = cy - 30 * math.sin(angle_rad) + py*(poff/400) + pitch_offset
            self.hud_canvas.create_line(lx1, ly1, lx2, ly2, fill="#FFFFFF", width=1)
        
        # Fixed Center Crosshair
        self.hud_canvas.create_line(cx-20, cy, cx+20, cy, fill="#F1C40F", width=3)
        self.hud_canvas.create_line(cx, cy-10, cx, cy+10, fill="#F1C40F", width=3)

    def set_map_zoom(self, zoom):
        self.map_zoom = min(6.0, max(1.0, zoom))
        self.lbl_map_zoom.configure(
            text=f"{self.map_zoom:.1f}× / " +
                 ("会場全体" if abs(self.map_zoom - 1.0) < 1e-6 else "機体を中心に表示")
        )
        self.update_radar()

    def update_radar(self):
        """Draw the relative position of the drone on the 5m x 5m arena map."""
        self.radar_canvas.delete("grid")
        cw = max(1, self.radar_canvas.winfo_width())
        ch = max(1, self.radar_canvas.winfo_height())
        if cw <= 1 or ch <= 1:
            cw, ch = 520, 520
        
        # Arena dimensions: 5m x 5m (X: -2.5m .. +2.5m, Y: -2.5m .. +2.5m)
        arena_size_m = 5.0
        padding = 30
        draw_size = max(100, min(cw, ch) - (padding * 2))
        scale = (draw_size / arena_size_m) * self.map_zoom

        center_mx, center_my = (0.0, 0.0) if abs(self.map_zoom - 1.0) < 1e-6 else (self.pos_y, self.pos_x)
        cx_canvas = cw / 2 - center_mx * scale
        cy_canvas = ch / 2 + center_my * scale
        
        def pt(mx, my):
            """Map local NED coordinates (mx: Right/East +Y, my: Forward/North +X) to canvas (px, py)."""
            return cx_canvas + (mx * scale), cy_canvas - (my * scale)

        # Draw Arena Outer Boundary (5m x 5m)
        p_tl = pt(-2.5, 2.5)
        p_br = pt(2.5, -2.5)
        self.radar_canvas.create_rectangle(p_tl[0], p_tl[1], p_br[0], p_br[1], outline="#3498DB", width=2, fill="#111822", tags="grid")

        # Draw Safety Boundary (4m x 4m internal zone)
        s_tl = pt(-2.0, 2.0)
        s_br = pt(2.0, -2.0)
        self.radar_canvas.create_rectangle(s_tl[0], s_tl[1], s_br[0], s_br[1], outline="#E67E22", width=1, dash=(4, 4), tags="grid")

        # Draw 1m Grid Lines
        for m in range(-2, 3):
            # Vertical grid lines (every 1m X)
            l_top = pt(m, 2.5)
            l_bot = pt(m, -2.5)
            line_col = "#2C3E50" if m != 0 else "#7F8C8D"
            line_w = 1 if m != 0 else 2
            self.radar_canvas.create_line(l_top[0], l_top[1], l_bot[0], l_bot[1], fill=line_col, width=line_w, tags="grid")
            if m != 0:
                self.radar_canvas.create_text(l_bot[0], l_bot[1] + 12, text=f"{m:+}m", fill="#7F8C8D", font=("Arial", 9), tags="grid")

            # Horizontal grid lines (every 1m Y)
            l_left = pt(-2.5, m)
            l_right = pt(2.5, m)
            self.radar_canvas.create_line(l_left[0], l_left[1], l_right[0], l_right[1], fill=line_col, width=line_w, tags="grid")
            if m != 0:
                self.radar_canvas.create_text(l_left[0] - 16, l_left[1], text=f"{m:+}m", fill="#7F8C8D", font=("Arial", 9), tags="grid")

        # Center Origin / Takeoff Pad (0, 0)
        c_r = 0.35 * scale  # 35cm takeoff radius
        self.radar_canvas.create_oval(cx_canvas - c_r, cy_canvas - c_r, cx_canvas + c_r, cy_canvas + c_r, outline="#2ECC71", width=2, tags="grid")
        self.radar_canvas.create_line(cx_canvas - 15, cy_canvas, cx_canvas + 15, cy_canvas, fill="#2ECC71", width=2, tags="grid")
        self.radar_canvas.create_line(cx_canvas, cy_canvas - 15, cx_canvas, cy_canvas + 15, fill="#2ECC71", width=2, tags="grid")
        self.radar_canvas.create_text(cx_canvas + 25, cy_canvas - 12, text="ORIGIN (0,0)", fill="#2ECC71", font=("Arial", 9, "bold"), tags="grid")

        # 5m x 5m Arena Header and Dimension Labels
        self.radar_canvas.create_text(cw / 2, 14, text="--- EXPERIMENT ARENA (5.0m × 5.0m) ---", fill="#3498DB", font=("Arial", 11, "bold"), tags="grid")
        self.radar_canvas.create_text(cw - 55, ch - 12, text="±2.5m Range", fill="#7F8C8D", font=("Arial", 9), tags="grid")

        # Record & draw flight trail in metres so zoom/resize never distorts it
        if self.is_armed:
            if not self.trajectory:
                self.trajectory.append((self.pos_y, self.pos_x))
            else:
                last_mx, last_my = self.trajectory[-1]
                if (self.pos_y - last_mx)**2 + (self.pos_x - last_my)**2 > 0.0025: # >5cm move
                    self.trajectory.append((self.pos_y, self.pos_x))
                    self.trajectory = self.trajectory[-10000:]

        if len(self.trajectory) > 1:
            flat_coords = [coord for mx, my in self.trajectory for coord in pt(mx, my)]
            self.radar_canvas.create_line(*flat_coords, fill="#00FFFF", width=2, tags="grid")

        # Drone coordinates mapping
        # In GCS coordinate frame: self.pos_x = Forward/North (+), self.pos_y = Right/East (+)
        # Map: mx = self.pos_y, my = self.pos_x
        drone_cx, drone_cy = pt(self.pos_y, self.pos_x)

        # Draw Drone Polygon with Heading Arrow
        yaw = self.yaw
        size = 14
        # Nose point (forward along heading)
        p1_x = drone_cx + size * math.sin(yaw)
        p1_y = drone_cy - size * math.cos(yaw)
        # Left rear
        p2_x = drone_cx - size * math.cos(yaw - 0.5)
        p2_y = drone_cy - size * math.sin(yaw - 0.5)
        # Right rear
        p3_x = drone_cx + size * math.cos(yaw + 0.5)
        p3_y = drone_cy + size * math.sin(yaw + 0.5)

        self.radar_canvas.delete("drone")
        drone_color = "#00FF00" if self.is_armed else "#3498DB"
        if abs(self.roll) > 0.35 or abs(self.pitch) > 0.35:
            drone_color = "#E74C3C"  # Tilt warning
        elif math.sqrt(self.pos_x**2 + self.pos_y**2) > 2.0:
            drone_color = "#E67E22"  # Out-of-safety-zone warning

        self.radar_canvas.create_polygon(p1_x, p1_y, p2_x, p2_y, p3_x, p3_y, fill=drone_color, outline="#FFFFFF", width=1, tags="drone")
        # Position label next to drone
        self.radar_canvas.create_text(drone_cx + 18, drone_cy - 12, text=f"X:{self.pos_x:+.2f} Y:{self.pos_y:+.2f}m", fill="#FFFFFF", font=("Arial", 9, "bold"), tags="drone")

    def update_ui_elements(self):
        """Update dynamic text fields and trigger redraws."""
        self.lbl_altitude.configure(text=f"{self.altitude:.2f} m")
        self.lbl_freq.configure(text=f"RATE: {self.telemetry_hz:.1f} Hz")
        self.lbl_armed.configure(text=f"ARMED: {'YES' if self.is_armed else 'NO'}", text_color="#00FF00" if self.is_armed else "#FF0000")
        mode_color = "#FFFFFF"
        if self.flight_mode in ["FLW", "LOI"]:
            mode_color = "#00FF7F"  # Spring green for FlowHold / Loiter
        elif self.flight_mode == "ALT":
            mode_color = "#00FFFF"  # Cyan for AltHold
        elif self.flight_mode == "LND":
            mode_color = "#F39C12"  # Amber for Land
        elif self.flight_mode == "GUI":
            mode_color = "#E67E22"  # Orange for Guided
        self.lbl_mode.configure(text=f"MODE: {self.flight_mode}", text_color=mode_color)

        # State mapping
        STATE_NAMES = {
            0: ("STANDBY", "#3498DB"),
            1: ("CLIMBING", "#E67E22"),
            2: ("LOITER_HOVER", "#00FF7F"),
            3: ("DESCENT", "#F1C40F"),
            4: ("TOUCHDOWN", "#1ABC9C"),
            5: ("MANUAL_OVERRIDE", "#E74C3C")
        }
        st_name, st_col = STATE_NAMES.get(self.drone_state, (f"STATE_{self.drone_state}", "#FFFFFF"))
        self.lbl_state.configure(text=f"STATE: {st_name}", text_color=st_col)

        self.lbl_failsafe.configure(text=f"FAILSAFE: {'TRIGGERED' if self.failsafe else 'OK'}", text_color="#FF0000" if self.failsafe else "#00FF00")
        self.lbl_flow.configure(text=f"FLOW QUAL: {self.flow_qual}", text_color="#00FF00" if self.flow_qual >= 35 else "#FF0000")
        self.lbl_reject.configure(text=f"REJECT REASON: {self.reject_reason}")
        self.draw_hud()
        self.update_radar()

    # =================================================
    # BLE Async Communication & Logic
    # =================================================

    def toggle_ble_connection(self):
        """Handle UI click for BLE connect/disconnect."""
        if self.is_connected:
            self.log_msg("Disconnecting...")
            asyncio.run_coroutine_threadsafe(self.ble_disconnect_async(), self.ble_loop)
        else:
            self.log_msg(f"Scanning for {DEVICE_NAME}...")
            self.btn_connect.configure(text="SCANNING...", state="disabled")
            self.ble_thread = threading.Thread(target=self.start_ble_loop, daemon=True)
            self.ble_thread.start()

    def start_ble_loop(self):
        """Background thread to run the asyncio BLE loop."""
        asyncio.set_event_loop(self.ble_loop)
        self.ble_loop.run_until_complete(self.ble_connect_async())

    async def ble_connect_async(self):
        """Locate and connect to the XIAO over BLE."""
        try:
            device = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=5.0)
            if not device:
                self.log_msg("Device not found.")
                self.after(0, lambda: self.btn_connect.configure(text="CONNECT BLE", state="normal"))
                return
            
            self.ble_client = BleakClient(device, disconnected_callback=self.on_ble_disconnect)
            await self.ble_client.connect()
            self.is_connected = True
            
            self.after(0, self.on_connected_ui)
            await self.ble_client.start_notify(UART_TX_CHAR_UUID, self.ble_rx_handler)
            while self.is_connected:
                await asyncio.sleep(1.0)
                
        except Exception as e:
            self.log_msg(f"BLE Error: {e}")
            self.after(0, lambda: self.btn_connect.configure(text="CONNECT BLE", state="normal"))
            self.is_connected = False

    async def ble_disconnect_async(self):
        if self.ble_client and self.ble_client.is_connected:
            await self.ble_client.disconnect()

    def on_ble_disconnect(self, client):
        self.is_connected = False
        self.log_msg("BLE Disconnected.")
        self.after(0, self.on_disconnected_ui)

    def on_connected_ui(self):
        self.btn_connect.configure(text="DISCONNECT", state="normal", fg_color="#C0392B")
        self.lbl_status.configure(text="BLE_STATE: CONNECTED", text_color="#00FF00")
        self.log_msg("Connected to XIAO!")

    def on_disconnected_ui(self):
        self.btn_connect.configure(text="CONNECT BLE", state="normal", fg_color="#2980B9")
        self.lbl_status.configure(text="BLE_STATE: DISCONNECTED", text_color="#FF0000")

    def ble_rx_handler(self, sender, data):
        """Callback triggered when XIAO sends a telemetry line."""
        try:
            msg = data.decode('utf-8').strip()
            print(f"RAW BLE RX: {msg}") # DEBUG
            
            # Update Hz metric
            now = time.time()
            self.packet_count += 1
            if now - self.last_fps_time >= 1.0:
                self.telemetry_hz = self.packet_count / (now - self.last_fps_time)
                self.packet_count = 0
                self.last_fps_time = now
            
            parts = msg.split(',')
            if len(parts) >= 8:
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
                    
                    # Zero position and altitude on arming
                    if not self.was_armed and self.is_armed:
                        self.alt_offset = self.raw_altitude
                        self.pos_x_offset = self.raw_pos_x
                        self.pos_y_offset = self.raw_pos_y
                        self.yaw_offset = self.raw_yaw
                        self.trajectory = []
                    self.was_armed = self.is_armed

                self.altitude = self.raw_altitude - self.alt_offset
                
                # Calculate relative position (rotate by yaw_offset)
                dx = self.raw_pos_x - self.pos_x_offset
                dy = self.raw_pos_y - self.pos_y_offset
                cos_y = math.cos(-self.yaw_offset)
                sin_y = math.sin(-self.yaw_offset)
                
                self.pos_x = dx * cos_y - dy * sin_y
                self.pos_y = dx * sin_y + dy * cos_y
                
                self.yaw = self.raw_yaw - self.yaw_offset
                
                # --- Write to CSV Log ---
                try:
                    t_str = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
                    self.csv_writer.writerow([
                        t_str,
                        self.is_armed,
                        self.flight_mode,
                        self.flow_qual,
                        round(self.pos_x, 3),
                        round(self.pos_y, 3),
                        round(self.altitude, 3),
                        round(self.yaw, 3),
                        round(self.roll, 3),
                        round(self.pitch, 3),
                        round(self.raw_pos_x, 3),
                        round(self.raw_pos_y, 3),
                        self.failsafe,
                        self.reject_reason
                    ])
                    self.csv_file.flush()
                except Exception as e:
                    pass
                
                # Trigger a UI update on the main thread
                self.after(0, self.update_ui_elements)
            else:
                print(f"TRUNCATED MSG (len={len(parts)}): {msg}")
        except Exception as e:
            print(f"BLE PARSE ERROR: {e} | DATA: {data}")

    def send_ble_command(self, cmd_str):
        """Send a string command directly to the XIAO via BLE."""
        if not self.is_connected or not self.ble_client:
            self.log_msg("Cannot send, BLE not connected.")
            return
        self.log_msg(f"Sent: {cmd_str}")
        asyncio.run_coroutine_threadsafe(
            self.ble_client.write_gatt_char(UART_RX_CHAR_UUID, cmd_str.encode('utf-8')),
            self.ble_loop
        )

    def send_auto_command(self, cmd_str, button_widget):
        """Send command and provide visual button feedback."""
        self.send_ble_command(cmd_str)
        original_color = button_widget.cget("fg_color")
        original_text = button_widget.cget("text")
        button_widget.configure(fg_color="#2ECC71", text="COMMAND SENT...")
        self.after(2000, lambda: button_widget.configure(fg_color=original_color, text=original_text))

    def send_manual_command(self):
        """Handler for the manual string input entry."""
        cmd = self.cmd_entry.get()
        if cmd:
            self.send_ble_command(cmd)
            self.cmd_entry.delete(0, tk.END)

    # =================================================
    # Individual Maneuver Verification & Streaming
    # =================================================

    def start_maneuver_verification(self, motion_type, duration, button_widget):
        """Dispatches an individual flight maneuver and streams C1 continuous setpoints."""
        if not self.is_connected:
            self.log_msg(f"[ERROR] Cannot start {motion_type}: BLE is not connected!")
            return

        if tg is None:
            self.log_msg("[ERROR] trajectory_generator module not available!")
            return

        # Notify XIAO of commanded maneuver
        cmd_notify = f"CMD:{motion_type.upper()}"
        self.send_ble_command(cmd_notify)
        self.log_msg(f"Starting Maneuver: {motion_type.upper()} ({duration:.1f}s)...")

        # Provide button feedback
        original_color = button_widget.cget("fg_color")
        original_text = button_widget.cget("text")
        button_widget.configure(fg_color="#F39C12", text=f"RUNNING {motion_type.upper()}...")

        # If a trajectory is already streaming, cancel it first
        self.stop_maneuver_trajectory(silent=True)

        # Launch async trajectory streaming task
        self.is_trajectory_streaming = True
        self.active_trajectory_task = asyncio.run_coroutine_threadsafe(
            self._async_stream_maneuver(motion_type, duration, button_widget, original_color, original_text),
            self.ble_loop
        )

    async def _async_stream_maneuver(self, motion_type, duration, button_widget, orig_color, orig_text):
        """Streams TGT setpoints at 10Hz over BLE GATT characteristic."""
        hz = 10
        dt = 1.0 / hz
        start_t = time.time()
        anchor_x = self.pos_x
        anchor_y = self.pos_y
        target_alt = self.altitude if self.altitude > 0.3 else 0.75

        try:
            while self.is_trajectory_streaming:
                elapsed = time.time() - start_t
                if elapsed >= duration:
                    break

                # Compute instantaneous setpoint
                sp = tg.get_maneuver_setpoint(
                    motion_type=motion_type,
                    elapsed_sec=elapsed,
                    duration=duration,
                    radius=0.45,
                    target_alt=target_alt,
                    anchor_x=anchor_x,
                    anchor_y=anchor_y
                )

                tgt_line = tg.format_tgt_command(sp)
                if self.is_connected and self.ble_client:
                    await self.ble_client.write_gatt_char(UART_RX_CHAR_UUID, tgt_line.encode('utf-8'))

                await asyncio.sleep(dt)

            # Hold stationary setpoint at anchor upon trajectory completion
            if self.is_connected and self.ble_client:
                hold_sp = tg.get_maneuver_setpoint("hover", 0.0, anchor_x=anchor_x, anchor_y=anchor_y, target_alt=target_alt)
                await self.ble_client.write_gatt_char(UART_RX_CHAR_UUID, tg.format_tgt_command(hold_sp).encode('utf-8'))

            self.after(0, lambda: self.log_msg(f"[MANEUVER COMPLETE] {motion_type.upper()} finished!"))
        except asyncio.CancelledError:
            self.after(0, lambda: self.log_msg(f"[MANEUVER STOPPED] {motion_type.upper()} cancelled by user."))
        except Exception as e:
            self.after(0, lambda: self.log_msg(f"[ERROR in Stream] {e}"))
        finally:
            self.is_trajectory_streaming = False
            self.after(0, lambda: button_widget.configure(fg_color=orig_color, text=orig_text))

    def stop_maneuver_trajectory(self, silent=False):
        """Immediately stops trajectory streaming and commands drone to LOITER hold."""
        self.is_trajectory_streaming = False
        if self.active_trajectory_task and not self.active_trajectory_task.done():
            self.active_trajectory_task.cancel()
            self.active_trajectory_task = None
        if not silent:
            self.log_msg("Maneuver stopped. Commanding LOITER...")
            self.send_ble_command("LOITER")


if __name__ == "__main__":
    app = ModernDroneGCS()
    app.mainloop()
