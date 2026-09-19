import customtkinter as ctk
import tkinter as tk
import math
import threading
import asyncio
import time
import os
import csv
import datetime
import queue
from pathlib import Path
from telemetry_protocol import Reassembler, IDLE_STATES, STATE_NAMES
from bleak import BleakClient, BleakScanner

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
        self.geometry("1200x850")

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

        # --- CSV Logging Setup ---
        self.log_dir = str(Path(__file__).resolve().parent / "flight_logs")
        if not os.path.exists(self.log_dir):
            os.makedirs(self.log_dir)

        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.csv_path = os.path.join(self.log_dir, f"flight_log_{timestamp}.csv")
        self.csv_file = open(self.csv_path, mode='w', newline='', encoding='utf-8')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time", "Armed", "Mode", "Rel_X_m", "Rel_Y_m",
            "Rel_Alt_m", "Yaw_rad", "Roll_rad", "Pitch_rad",
            "Raw_X", "Raw_Y", "FC_Time_ms", "AGL_m", "State", "Pattern",
            "Run_ID", "Leg", "Completed_Legs", "Event", "FC_Fresh", "RC_Fresh",
            "Sensors_Ready", "Target_Rel_X_m", "Target_Rel_Y_m", "Target_Rel_Alt_m",
            "Flight_ID", "Baseline", "Command_ID", "Command_Result"
        ])
        self.csv_file.flush()

        # --- Async Loop Setup ---
        self.packet_count = 0
        self.telemetry_hz = 0.0
        self.last_fps_time = time.time()

        # --- BLE State ---
        self.ble_client = None
        self.ble_loop = asyncio.new_event_loop()
        self.events = queue.Queue(maxsize=256)
        self.reassembler = Reassembler()
        self.last_snapshot = None
        self.last_rx_time = 0.0
        self.pending_command = None
        self.next_command_id = int(time.time()) & 0x7fffffff
        self.flight_id = 0
        self.baseline_kind = "UNSET"
        self.origin_pending = True
        self.origin_reason = "FIRST_VALID_SAMPLE"
        self.closing = False
        self.ble_thread = threading.Thread(target=self.start_ble_loop, daemon=True)
        self.ble_thread.start()
        self.is_connected = False

        # Initialize UI Components
        self._setup_layout()
        self._setup_header()
        self._setup_left_panel_radar()
        self._setup_right_panel_hud()
        self._setup_right_panel_controls()

        # Initial Render
        self.draw_hud()
        self.update_radar()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(50, self.process_events)

    # =================================================
    # UI Setup Methods
    # =================================================

    def _setup_layout(self):
        """Configure main grid weights."""
        self.grid_columnconfigure(0, weight=1) # Extra window space goes to the map.
        self.grid_columnconfigure(1, weight=0)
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
        """Setup the left panel containing the large radar view."""
        self.left_panel = ctk.CTkFrame(self)
        self.left_panel.grid(row=1, column=0, padx=(10, 5), pady=10, sticky="nsew")

        self.lbl_radar = ctk.CTkLabel(self.left_panel, text="RADAR / RELATIVE POSITION", font=ctk.CTkFont(size=18, weight="bold"))
        self.lbl_radar.pack(pady=(10,0))

        self.map_zoom = 2.0
        toolbar = ctk.CTkFrame(self.left_panel, fg_color="transparent")
        toolbar.pack(fill="x", padx=10, pady=5)
        ctk.CTkButton(toolbar, text="−", width=36, command=lambda: self.set_map_zoom(self.map_zoom / 1.25)).pack(side="left", padx=2)
        ctk.CTkButton(toolbar, text="＋", width=36, command=lambda: self.set_map_zoom(self.map_zoom * 1.25)).pack(side="left", padx=2)
        ctk.CTkButton(toolbar, text="全体表示", width=78, command=lambda: self.set_map_zoom(1)).pack(side="left", padx=2)
        self.lbl_map_zoom = ctk.CTkLabel(toolbar, text="2.0× / 機体を中心に表示")
        self.lbl_map_zoom.pack(side="left", padx=8)

        self.btn_mission_start = ctk.CTkButton(self.left_panel, text="MISSION START", fg_color="#27AE60", hover_color="#1E8449", command=self.toggle_mission)
        self.btn_mission_start.pack(side="bottom", pady=(0, 8), padx=10, fill="x")

        self.lbl_mission_timer = ctk.CTkLabel(self.left_panel, text="00:00.0", font=ctk.CTkFont(size=32, weight="bold"), text_color="#F1C40F")
        self.lbl_mission_timer.pack(side="bottom", pady=0)

        self.radar_canvas = tk.Canvas(self.left_panel, width=320, height=300, bg="#1a1a1a", highlightthickness=0)
        self.radar_canvas.pack(padx=5, pady=5, fill="both", expand=True)
        self.radar_canvas.bind("<Configure>", lambda event: self.update_radar())

    def _setup_right_panel_hud(self):
        """Setup the top half of the right panel containing HUD and Altitude metrics."""
        self.right_panel = ctk.CTkFrame(self)
        self.right_panel.grid(row=1, column=1, padx=(5, 10), pady=10, sticky="nsew")

        # HUD & Altitude Frame
        self.hud_frame = ctk.CTkFrame(self.right_panel, fg_color="transparent")
        self.hud_frame.pack(pady=10, fill="x")

        # HUD Canvas
        self.hud_canvas = tk.Canvas(self.hud_frame, width=250, height=250, bg="#2980B9", highlightthickness=2, highlightbackground="#34495E")
        self.hud_canvas.pack(side="left", padx=10)

        # Altitude & Hz Text Display
        self.data_frame = ctk.CTkFrame(self.hud_frame, fg_color="transparent")
        self.data_frame.pack(side="left", padx=10, fill="y", expand=True)

        self.lbl_alt_title = ctk.CTkLabel(self.data_frame, text="HEIGHT ABOVE GROUND", font=ctk.CTkFont(size=14))
        self.lbl_alt_title.pack(pady=(30,0))

        self.lbl_altitude = ctk.CTkLabel(self.data_frame, text="0.00 m", text_color="#00FFFF", font=ctk.CTkFont(size=36, weight="bold"))
        self.lbl_altitude.pack(pady=5)

        self.lbl_freq = ctk.CTkLabel(self.data_frame, text="RATE: 0.0 Hz", text_color="#00FF00", font=ctk.CTkFont(size=14))
        self.lbl_freq.pack(pady=(10, 0))

        self.lbl_armed = ctk.CTkLabel(self.data_frame, text="ARMED: NO", font=ctk.CTkFont(size=14))
        self.lbl_armed.pack(pady=2)

        self.lbl_mode = ctk.CTkLabel(self.data_frame, text="MODE: UNKNOWN", font=ctk.CTkFont(size=14))
        self.lbl_mode.pack(pady=2)

        self.lbl_failsafe = ctk.CTkLabel(self.data_frame, text="FAILSAFE: OK", font=ctk.CTkFont(size=14))
        self.lbl_failsafe.pack(pady=2)

        self.lbl_flow = ctk.CTkLabel(self.data_frame, text="FLOW QUAL: 0", font=ctk.CTkFont(size=14))
        self.lbl_flow.pack(pady=2)

        self.lbl_reject = ctk.CTkLabel(self.right_panel, text="REJECT REASON: NONE", text_color="#FF9900", font=ctk.CTkFont(size=14, weight="bold"))
        self.lbl_reject.pack(pady=(5, 10))

    def _setup_right_panel_controls(self):
        """Setup the bottom half of the right panel containing Buttons and Terminal."""
        self.lbl_cmd = ctk.CTkLabel(self.right_panel, text="AUTONOMOUS COMMANDS", font=ctk.CTkFont(size=14, weight="bold"))
        self.lbl_cmd.pack(pady=(20,10))

        self.btn_circle = ctk.CTkButton(self.right_panel, text="START CIRCLE", fg_color="#E67E22", hover_color="#D35400", command=lambda: self.send_auto_command("CIRCLE", self.btn_circle))
        self.btn_circle.pack(pady=5, padx=20, fill="x")

        self.btn_fig8 = ctk.CTkButton(self.right_panel, text="START FIGURE8", fg_color="#8E44AD", hover_color="#732D91", command=lambda: self.send_auto_command("FIGURE8", self.btn_fig8))
        self.btn_fig8.pack(pady=5, padx=20, fill="x")

        self.cmd_entry = ctk.CTkEntry(self.right_panel, placeholder_text="Manual Command string...")
        self.cmd_entry.pack(pady=(20,5), padx=20, fill="x")

        self.btn_send = ctk.CTkButton(self.right_panel, text="SEND MANUAL", command=self.send_manual_command)
        self.btn_send.pack(pady=5, padx=20, fill="x")

        self.log_box = ctk.CTkTextbox(self.right_panel, height=80)
        self.log_box.pack(pady=10, padx=20, fill="both", expand=True)
        self.log_msg("GCS Initialized. Press Connect BLE.")

    # =================================================
    # Drawing & Rendering
    # =================================================

    def toggle_mission(self):
        if not hasattr(self, 'is_mission_running') or not self.is_mission_running:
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
        if hasattr(self, 'is_mission_running') and self.is_mission_running:
            elapsed = time.time() - self.mission_start_time
            mins = int(elapsed // 60)
            secs = int(elapsed % 60)
            msecs = int((elapsed * 10) % 10)
            self.lbl_mission_timer.configure(text=f"{mins:02d}:{secs:02d}.{msecs}")
            self.after(100, self.update_timer)

    def log_msg(self, msg):
        self.log_box.insert("end", f"> {msg}\n")
        self.log_box.see("end")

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
        self.lbl_map_zoom.configure(text=f"{self.map_zoom:.1f}× / " +
                                   ("会場全体" if self.map_zoom == 1 else "機体を中心に表示"))
        self.update_radar()

    def update_radar(self):
        """Draw the relative position of the drone on the competition field map."""
        self.radar_canvas.delete("grid")
        cw = max(1, self.radar_canvas.winfo_width())
        ch = max(1, self.radar_canvas.winfo_height())
        # Include dimension labels in the full-field bounds; keep equal X/Y scale.
        scale = min(cw / 36.0, ch / 47.0) * self.map_zoom
        center_x, center_y = (14.0, 20.0) if self.map_zoom == 1 else (13.0 + self.pos_y, 36.5 - self.pos_x)
        off_x = cw / 2 - center_x * scale
        off_y = ch / 2 - center_y * scale

        def pt(mx, my):
            return off_x + mx * scale, off_y + my * scale

        # Draw Field Boundaries
        self.radar_canvas.create_rectangle(*pt(0,0), *pt(30,42), outline="#555555", fill="#111111", tags="grid")

        # Draw Marginal Areas (Left & Right 2m in rotated map)
        self.radar_canvas.create_rectangle(*pt(0,0), *pt(2,42), fill="#222222", outline="#444444", tags="grid")
        self.radar_canvas.create_rectangle(*pt(28,0), *pt(30,42), fill="#222222", outline="#444444", tags="grid")

        # Draw Area 2 (Top 10m)
        self.radar_canvas.create_rectangle(*pt(2,0), *pt(28,10), fill="#1A1A1A", outline="#444444", tags="grid")
        self.radar_canvas.create_text(*pt(15, 5), text="離着陸エリア②", fill="#444444", font=("Arial", 16, "bold"), tags="grid")

        # Draw Mission Area (Middle 22m)
        self.radar_canvas.create_rectangle(*pt(2,10), *pt(28,32), fill="#112211", outline="#444444", tags="grid")

        # Draw Area 1 (Bottom 10m)
        self.radar_canvas.create_rectangle(*pt(2,32), *pt(28,42), fill="#1A1A1A", outline="#444444", tags="grid")
        self.radar_canvas.create_text(*pt(15, 37), text="離着陸エリア①", fill="#444444", font=("Arial", 16, "bold"), tags="grid")

        # Draw Runways in Area 1 (Bottom)
        # Takeoff Runway (Center is exactly at X=13.0, Y=36.5) (1m wide x 9m long)
        self.radar_canvas.create_rectangle(*pt(12.5,32), *pt(13.5,41), fill="#555555", outline="#777777", tags="grid")
        self.radar_canvas.create_text(*pt(13, 38), text="滑走路", fill="#FFFFFF", font=("Arial", 9), angle=90, tags="grid")

        # Auto-landing Runway (X=25..28, Y=32..41) (3m wide x 9m long)
        self.radar_canvas.create_rectangle(*pt(25,32), *pt(28,41), fill="#444444", tags="grid")
        self.radar_canvas.create_text(*pt(26.5, 36.5), text="自動着陸用", fill="#AAAAAA", font=("Arial", 9), angle=90, tags="grid")

        # Draw Runway in Area 2 (Top) (X=18.5..19.5, Y=2..10)
        self.radar_canvas.create_rectangle(*pt(18.5,2), *pt(19.5,10), fill="#555555", outline="#777777", tags="grid")
        self.radar_canvas.create_text(*pt(19, 6), text="滑走路", fill="#FFFFFF", font=("Arial", 9), angle=90, tags="grid")

        # Heavy Cargo Landing Position (X=19.5..22.5, Y=1..4)
        self.radar_canvas.create_rectangle(*pt(19.5,1), *pt(22.5,4), fill="#332211", outline="#AA6622", tags="grid")
        self.radar_canvas.create_text(*pt(21, 2.5), text="大型貨物", fill="#AA6622", font=("Arial", 9), tags="grid")

        # Target Circle
        self.radar_canvas.create_oval(*pt(15-7, 21-7), *pt(15+7, 21+7), outline="#00FF00", dash=(4,4), tags="grid")

        # Drop Zone (Center of circle: X=15, Y=21. W=12, H=5 in rotated)
        self.radar_canvas.create_rectangle(*pt(9, 18.5), *pt(21, 23.5), outline="#FFFF00", dash=(2,2), tags="grid")
        # Bonus 1 (Left 3m)
        self.radar_canvas.create_rectangle(*pt(9, 18.5), *pt(12, 23.5), outline="#AAAA00", dash=(2,2), tags="grid")
        # Bonus 2 (Middle 3x4m)
        self.radar_canvas.create_rectangle(*pt(14, 19.5), *pt(18, 22.5), outline="#AAAA00", dash=(2,2), tags="grid")
        # Bonus 3 (Top-Right 2x1m)
        self.radar_canvas.create_rectangle(*pt(20, 18.5), *pt(21, 20.5), outline="#AAAA00", dash=(2,2), tags="grid")

        # Gauges (External Dimensions)
        # Vertical Gauge (Left side)
        self.radar_canvas.create_line(*pt(-1.5, 0), *pt(-1.5, 42), fill="#888888", arrow=tk.BOTH, tags="grid")
        self.radar_canvas.create_text(*pt(-2.5, 21), text="42m", fill="#888888", font=("Arial", 14, "bold"), angle=90, tags="grid")
        # Sub-vertical gauges
        self.radar_canvas.create_line(*pt(-0.5, 0), *pt(-0.5, 10), fill="#666666", tags="grid")
        self.radar_canvas.create_text(*pt(-1, 5), text="10m", fill="#666666", font=("Arial", 12), angle=90, tags="grid")
        self.radar_canvas.create_line(*pt(-0.5, 10), *pt(-0.5, 32), fill="#666666", tags="grid")
        self.radar_canvas.create_text(*pt(-1, 21), text="22m", fill="#666666", font=("Arial", 12), angle=90, tags="grid")
        self.radar_canvas.create_line(*pt(-0.5, 32), *pt(-0.5, 42), fill="#666666", tags="grid")
        self.radar_canvas.create_text(*pt(-1, 37), text="10m", fill="#666666", font=("Arial", 12), angle=90, tags="grid")

        # Horizontal Gauge (Top side)
        self.radar_canvas.create_line(*pt(0, -1.0), *pt(30, -1.0), fill="#888888", arrow=tk.BOTH, tags="grid")
        self.radar_canvas.create_text(*pt(15, -2.0), text="30m", fill="#888888", font=("Arial", 14, "bold"), tags="grid")

        # Drone coordinates mapping
        # Takeoff at Area 1 Runway Center (Rotated: X=13.0, Y=36.5)
        # Drone NED: Forward(+X) = Canvas UP(-Y), Right(+Y) = Canvas RIGHT(+X)
        drone_map_x = 13.0 + self.pos_y
        drone_map_y = 36.5 - self.pos_x

        cx, cy = pt(drone_map_x, drone_map_y)

        # Draw Drone Trajectory Trail
        # Only record trajectory if armed, and clear it when newly armed
        if self.is_armed and self.last_snapshot and self.last_snapshot.sensors_ready:
            if not getattr(self, "trajectory", None):
                self.trajectory = []

            # Store metres, not pixels, so resizing/zooming never distorts the trail.
            if not self.trajectory:
                self.trajectory.append((drone_map_x, drone_map_y))
            else:
                last_x, last_y = self.trajectory[-1]
                if (drone_map_x - last_x)**2 + (drone_map_y - last_y)**2 > 0.01:
                    self.trajectory.append((drone_map_x, drone_map_y))
                    self.trajectory = self.trajectory[-10000:]
        elif not self.was_armed:
            # Not armed and wasn't armed (e.g. startup). Do nothing to preserve last flight trail.
            pass

        if getattr(self, "trajectory", None) and len(self.trajectory) > 1:
            flat_coords = [coord for mx, my in self.trajectory for coord in pt(mx, my)]
            self.radar_canvas.create_line(*flat_coords, fill="#00FFFF", width=2, tags="grid")

        # Draw Drone Polygon
        yaw = self.yaw
        size = 12
        p1_x = cx + size * math.sin(yaw)
        p1_y = cy - size * math.cos(yaw)
        p2_x = cx - size * math.cos(yaw - 0.5)
        p2_y = cy - size * math.sin(yaw - 0.5)
        p3_x = cx + size * math.cos(yaw + 0.5)
        p3_y = cy + size * math.sin(yaw + 0.5)

        self.radar_canvas.delete("drone")
        self.radar_canvas.create_polygon(p1_x, p1_y, p2_x, p2_y, p3_x, p3_y, fill="#00FF00", tags="drone")

        # Warn if roll is dangerously high (> 20 degrees)
        if abs(self.roll) > 0.35:
            self.radar_canvas.itemconfig("drone", fill="#FF9900")

    def update_ui_elements(self):
        """Update dynamic text fields and trigger redraws."""
        agl = self.last_snapshot.agl if self.last_snapshot else -1
        self.lbl_altitude.configure(text=f"{agl:.2f} m" if agl >= 0 else "NO RANGE")
        self.lbl_freq.configure(text=f"RATE: {self.telemetry_hz:.1f} Hz")
        self.lbl_armed.configure(text=f"ARMED: {'YES' if self.is_armed else 'NO'}", text_color="#00FF00" if self.is_armed else "#FF0000")
        self.lbl_mode.configure(text=f"MODE: {self.flight_mode}", text_color="#00FFFF" if self.flight_mode == "ALT" else "#FFFFFF")
        self.lbl_failsafe.configure(text=f"FAILSAFE: {'TRIGGERED' if self.failsafe else 'OK'}", text_color="#FF0000" if self.failsafe else "#00FF00")
        self.lbl_flow.configure(text=f"FLOW QUAL: {self.flow_qual}", text_color="#00FF00" if self.flow_qual >= 35 else "#FF0000")
        state = STATE_NAMES[self.drone_state]
        self.lbl_reject.configure(text=f"{state} | {self.reject_reason}\n"
                                 f"{self.last_snapshot.pattern}: {self.last_snapshot.event} | "
                                 f"verified circles {self.last_snapshot.completed_legs}")
        self.draw_hud()
        self.update_radar()


    # =================================================
    # BLE Async Communication & Logic
    # =================================================


    def post(self, kind, value=None):
        try:
            self.events.put_nowait((kind, value))
        except queue.Full:
            # Bounded queue: stalled UI must not exhaust memory.
            pass

    def start_ble_loop(self):
        asyncio.set_event_loop(self.ble_loop)
        self.ble_loop.run_forever()
        tasks = asyncio.all_tasks(self.ble_loop)
        for task in tasks:
            task.cancel()
        if tasks:
            self.ble_loop.run_until_complete(asyncio.gather(*tasks, return_exceptions=True))
        self.ble_loop.close()

    def toggle_ble_connection(self):
        self.btn_connect.configure(state="disabled")
        coroutine = self.ble_disconnect_async() if self.is_connected else self.ble_connect_async()
        asyncio.run_coroutine_threadsafe(coroutine, self.ble_loop)

    async def ble_connect_async(self):
        try:
            self.post("log", f"Scanning for {DEVICE_NAME}...")
            device = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=5.0)
            if not device:
                raise RuntimeError("Device not found")
            self.reassembler.reset()
            self.ble_client = BleakClient(device, disconnected_callback=lambda _: self.post("disconnected"))
            await self.ble_client.connect()
            await self.ble_client.start_notify(UART_TX_CHAR_UUID, self.ble_rx_handler)
            self.post("connected")
        except Exception as error:
            self.post("log", f"BLE error: {error}")
            await self.ble_disconnect_async()

    async def ble_disconnect_async(self):
        try:
            if self.ble_client and self.ble_client.is_connected:
                await self.ble_client.disconnect()
        except Exception as error:
            self.post("log", f"Disconnect error: {error}")
        finally:
            self.post("disconnected")

    def ble_rx_handler(self, sender, data):
        snapshot = self.reassembler.feed(data)
        if snapshot is not None:
            self.post("snapshot", (snapshot, time.monotonic()))

    def process_events(self):
        if self.closing:
            return
        for _ in range(100):
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "log":
                self.log_msg(value)
            elif kind == "connected":
                self.is_connected = True
                self.last_rx_time = 0
                self.btn_connect.configure(text="DISCONNECT", state="normal", fg_color="#C0392B")
                self.log_msg("Connected. Waiting for complete telemetry.")
            elif kind == "disconnected":
                self.is_connected = False
                self.last_rx_time = 0
                self.pending_command = None
                self.btn_connect.configure(text="CONNECT BLE", state="normal", fg_color="#2980B9")
            elif kind == "snapshot" and self.is_connected:
                self.apply_snapshot(*value)
        now = time.monotonic()
        fresh = self.is_connected and self.last_rx_time > 0 and now - self.last_rx_time < 1.5
        fc_ok = fresh and self.last_snapshot and self.last_snapshot.fc_fresh
        label = "DISCONNECTED" if not self.is_connected else (
            "TELEMETRY STALE" if not fresh else "FC STALE" if not fc_ok else "LIVE")
        age = f" | age {now-self.last_rx_time:.1f}s" if self.last_rx_time else ""
        self.lbl_status.configure(text=f"BLE: {label}{age}", text_color="#00FF00" if fc_ok else "#FF5555")
        self.lbl_altitude.configure(text_color="#00FFFF" if fc_ok else "#888888")
        if not fresh:
            self.lbl_freq.configure(text="RATE: 0.0 Hz (stale)")
        if self.pending_command and now - self.pending_command[1] > 6:
            self.log_msg("Command acknowledgment timeout; execution is unknown. Check FC/state before retrying.")
            self.pending_command = None
        ready = bool(fc_ok and self.last_snapshot.rc_fresh and not self.last_snapshot.failsafe
                     and self.drone_state in IDLE_STATES and self.flight_mode in ("ALT", "LOI", "FLW")
                     and self.pending_command is None)
        for button in (self.btn_circle, self.btn_fig8, self.btn_send):
            button.configure(state="normal" if ready else "disabled")
        self.after(50, self.process_events)

    def relative_xy(self, x, y):
        dx, dy = x - self.pos_x_offset, y - self.pos_y_offset
        c, s = math.cos(self.yaw_offset), math.sin(self.yaw_offset)
        return dx*c + dy*s, -dx*s + dy*c

    def apply_snapshot(self, snapshot, received_at):
        previous = self.last_snapshot
        reboot = previous is not None and snapshot.time_ms < previous.time_ms
        self.last_snapshot = snapshot
        self.last_rx_time = received_at
        self.roll, self.pitch, self.raw_yaw = snapshot.roll, snapshot.pitch, snapshot.yaw
        self.raw_pos_x, self.raw_pos_y, self.raw_altitude = snapshot.x, snapshot.y, snapshot.local_alt
        self.drone_state, self.is_armed, self.flight_mode = snapshot.state, snapshot.armed, snapshot.mode
        self.failsafe, self.flow_qual, self.reject_reason = snapshot.failsafe, snapshot.flow, snapshot.reason
        valid_position = bool(snapshot.fc_fresh and snapshot.sensors_ready)
        if reboot:
            self.origin_pending = True
            self.origin_reason = "FIRST_VALID_SAMPLE"
        if snapshot.fc_fresh:
            if not self.was_armed and self.is_armed:
                self.origin_pending = True
                self.origin_reason = "ARM_TRANSITION" if previous and previous.fc_fresh and not previous.armed else "FIRST_VALID_SAMPLE"
            self.was_armed = self.is_armed
        if valid_position and self.origin_pending:
            self.pos_x_offset, self.pos_y_offset = snapshot.x, snapshot.y
            self.alt_offset, self.yaw_offset = snapshot.local_alt, snapshot.yaw
            self.baseline_kind = self.origin_reason
            self.origin_pending = False
            self.flight_id += 1
            self.trajectory = []
            self.log_msg(f"Display origin: {self.baseline_kind}; not surveyed takeoff coordinates.")
        self.altitude = self.raw_altitude - self.alt_offset
        self.pos_x, self.pos_y = self.relative_xy(snapshot.x, snapshot.y)
        self.yaw = self.raw_yaw - self.yaw_offset
        tx, ty = self.relative_xy(snapshot.target_x, snapshot.target_y)
        if self.pending_command and snapshot.command_id == self.pending_command[0]:
            self.log_msg(f"Command {snapshot.command_id}: {snapshot.command_result}; reason={snapshot.reason}")
            self.pending_command = None
        self.packet_count += 1
        now = time.time()
        if now - self.last_fps_time >= 1:
            self.telemetry_hz = self.packet_count / (now - self.last_fps_time)
            self.packet_count, self.last_fps_time = 0, now
        try:
            self.csv_writer.writerow([
                datetime.datetime.now().isoformat(timespec="milliseconds"), self.is_armed, self.flight_mode,
                self.pos_x, self.pos_y, self.altitude, self.yaw, self.roll, self.pitch,
                snapshot.x, snapshot.y, snapshot.time_ms, snapshot.agl, STATE_NAMES[snapshot.state],
                snapshot.pattern, snapshot.run_id, snapshot.leg, snapshot.completed_legs, snapshot.event,
                snapshot.fc_fresh, snapshot.rc_fresh, snapshot.sensors_ready, tx, ty,
                snapshot.target_alt-self.alt_offset, self.flight_id, self.baseline_kind,
                snapshot.command_id, snapshot.command_result])
            self.csv_file.flush()
        except OSError as error:
            self.log_msg(f"CSV write failed: {error}")
        self.update_ui_elements()

    def send_ble_command(self, cmd_str):
        name = cmd_str.strip().upper()
        if name not in ("CIRCLE", "FIGURE8"):
            self.log_msg("Supported commands: CIRCLE, FIGURE8")
            return
        snap = self.last_snapshot
        if (not self.is_connected or not snap or time.monotonic()-self.last_rx_time >= 1.5
                or not snap.fc_fresh or not snap.rc_fresh or snap.failsafe
                or snap.state not in IDLE_STATES or snap.mode not in ("ALT", "LOI", "FLW")
                or self.pending_command):
            self.log_msg("Start unavailable: check fresh FC/RC telemetry, hover mode and idle state.")
            return
        self.next_command_id = self.next_command_id % 2147483647 + 1
        command_id = self.next_command_id
        self.pending_command = (command_id, time.monotonic())
        for button in (self.btn_circle, self.btn_fig8, self.btn_send):
            button.configure(state="disabled")
        self.log_msg(f"Request {command_id}: {name}; waiting for XIAO admission.")
        asyncio.run_coroutine_threadsafe(self.write_command(f"{name}:{command_id}"), self.ble_loop)

    async def write_command(self, text):
        try:
            await self.ble_client.write_gatt_char(UART_RX_CHAR_UUID, text.encode("ascii"), response=True)
        except Exception as error:
            self.post("log", f"Command write failed/uncertain: {error}")

    def send_auto_command(self, cmd_str, button_widget):
        self.send_ble_command(cmd_str)

    def send_manual_command(self):
        self.send_ble_command(self.cmd_entry.get())
        self.cmd_entry.delete(0, tk.END)

    def on_close(self):
        self.closing = True
        self.csv_file.close()
        future = asyncio.run_coroutine_threadsafe(self.ble_disconnect_async(), self.ble_loop)
        future.add_done_callback(lambda _: self.ble_loop.call_soon_threadsafe(self.ble_loop.stop))
        self.destroy()


if __name__ == "__main__":
    app = ModernDroneGCS()
    app.mainloop()
