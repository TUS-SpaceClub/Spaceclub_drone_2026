# -*- coding: utf-8 -*-
"""
Space Club Drone Show GCS - 6m x 6m Arena, Left HUD & 5 Flight Maneuvers Edition
東京理科大学 宇宙クラブ ドローンプロジェクト
"""

import sys
import os
import time
import math
import asyncio
import threading
import tkinter as tk
import customtkinter as ctk
from bleak import BleakClient, BleakScanner
import csv
from datetime import datetime

# BLE UART UUIDs (Nordic UART Service)
UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
UART_RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  # Write without response
UART_TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  # Notify

DEFAULT_DEVICE_NAME = "Drone_XIAO_1"

# Target Trajectory Previews for the 5 Maneuvers (X_m, Y_m, Z_m)
# X = Forward(+)/Back(-), Y = Right(+)/Left(-), Z = Altitude(m)
# Sequence definition for Full Drone Show (Phase -> Maneuver Key to preview)
SHOW_PHASE_SEQUENCE = {
    "SHOW_TAKEOFF": {
        "key": "ATT_CIRCLE",
        "act_name": "離陸上昇中 -> 次の動作: Act 1 真円自律旋回 (360°)",
        "color": "#1ABC9C"
    },
    "SHOW_HOVER_1": {
        "key": "ATT_CIRCLE",
        "act_name": "ホバリング待機中 (3.0s) -> 次の動作: Act 1 真円自律旋回 (360°)",
        "color": "#1ABC9C"
    },
    "SHOW_CIRCLE": {
        "key": "ATT_CIRCLE",
        "act_name": "Act 1: 真円自律旋回中 (360°/10s)",
        "color": "#00E5FF"
    },
    "SHOW_HOVER_2": {
        "key": "SPIRAL",
        "act_name": "ホバリング待機中 (2.0s) -> 次の動作: Act 2 螺旋上昇旋回 (60->105cm)",
        "color": "#3498DB"
    },
    "SHOW_SPIRAL": {
        "key": "SPIRAL",
        "act_name": "Act 2: 螺旋上昇旋回中 (60cm->105cm/10s)",
        "color": "#2980B9"
    },
    "SHOW_HOVER_3": {
        "key": "SEMICIRCLE_RT",
        "act_name": "上空ホバリング待機中 (2.0s) -> 次の動作: Act 3 半円往復 (180°往復)",
        "color": "#00BCD4"
    },
    "SHOW_SEMICIRCLE": {
        "key": "SEMICIRCLE_RT",
        "act_name": "Act 3: 半円往復マニューバ中 (180°往復/12s)",
        "color": "#0097A7"
    },
    "SHOW_HOVER_FINAL": {
        "key": "NONE",
        "act_name": "最終安定ホバリング中 (2.0s) -> 次の動作: 自律接地ソフト着陸",
        "color": "#F1C40F"
    },
    "SHOW_LANDING": {
        "key": "NONE",
        "act_name": "自律接地ソフト着陸中 -> 接地時即時自動DISARM",
        "color": "#E67E22"
    },
    "SHOW_COMPLETE": {
        "key": "NONE",
        "act_name": "ショーが終了しました (安全DISARM停止)",
        "color": "#2ECC71"
    }
}

MANEUVER_INFO = {
    "NONE": {
        "label": "待機 / ホバリング (LOITER)",
        "desc": "現在位置・高度60cmでオプティカルフロー定点保持",
        "xy_points": [],
        "yz_points": [],
    },
    "CIRCLE": {
        "label": "① 円を描く (360°自律旋回)",
        "desc": "高度60cmを完全キープし、半径0.7mの綺麗な真円を描いて自律停止します (約10秒) [水色点灯]",
        "xy_points": [
            (0.70 * math.sin(math.radians(d)), 0.70 * (1.0 - math.cos(math.radians(d))))
            for d in range(0, 365, 10)
        ],
        "yz_points": [
            (0.70 * (1.0 - math.cos(math.radians(d))), 0.60)
            for d in range(0, 365, 15)
        ],
    },
    "ATT_CIRCLE": {
        "label": "① 円を描く (360°自律旋回)",
        "desc": "高度60cmを完全キープし、半径0.7mの綺麗な真円を描いて自律停止します (約10秒) [水色点灯]",
        "xy_points": [
            (0.70 * math.sin(math.radians(d)), 0.70 * (1.0 - math.cos(math.radians(d))))
            for d in range(0, 365, 10)
        ],
        "yz_points": [
            (0.70 * (1.0 - math.cos(math.radians(d))), 0.60)
            for d in range(0, 365, 15)
        ],
    },
    "SPIRAL": {
        "label": "② 上昇旋回する (SPIRAL)",
        "desc": "半径0.7mで円を描きながら高度60cm→105cmへ螺旋上昇し自律停止します (約10秒) [青点灯]",
        "xy_points": [
            (0.70 * math.sin(math.radians(d)), 0.70 * (1.0 - math.cos(math.radians(d))))
            for d in range(0, 365, 10)
        ],
        "yz_points": [
            (0.70 * (1.0 - math.cos(math.radians(d))), 0.60 + 0.45 * (d / 360.0))
            for d in range(0, 365, 15)
        ],
    },
    "VERT_ELLIPSE": {
        "label": "③ 楕円を垂直面で描く (VERT_ELLIPSE)",
        "desc": "正面の垂直面(左右Y×高度Z)で横幅1.2m×高さ40cmの楕円を描きます(8秒) [紫点灯]",
        "xy_points": [
            (0.0, 0.6 * math.sin(math.radians(d)))
            for d in range(0, 365, 10)
        ],
        "yz_points": [
            (0.6 * math.sin(math.radians(d)), 0.65 + 0.20 * math.cos(math.radians(d)))
            for d in range(0, 365, 10)
        ],
    },
    "LEFT_RIGHT_1M": {
        "label": "④ 左右に1メートル動く (LEFT_RIGHT_1M)",
        "desc": "高度60cmを維持し、右へ1.0m移動→1秒停止→左へ1.0m戻ります(7秒) [金点灯]",
        "xy_points": [
            (0.0, 0.0), (0.0, 1.0), (0.0, 0.0)
        ],
        "yz_points": [
            (0.0, 0.60), (1.0, 0.60), (0.0, 0.60)
        ],
    },
    "FULL_SHOW": {
        "label": "★ 本番フル自動ドローンショー (FULL SHOW SEQUENCE)",
        "desc": "【全自動進行】離陸 -> ①真円(360°) -> ②螺旋上昇(105cm) -> ③半円往復 -> 接地ソフト着陸",
        "xy_points": [
            (0.70 * math.sin(math.radians(d)), 0.70 * (1.0 - math.cos(math.radians(d))))
            for d in range(0, 365, 10)
        ] + [
            (0.70 * math.sin(math.radians(d)), 0.70 * (1.0 - math.cos(math.radians(d))))
            for d in range(0, 185, 10)
        ] + [
            (0.70 * math.sin(math.radians(180 - d)), 0.70 * (1.0 - math.cos(math.radians(180 - d))))
            for d in range(0, 185, 10)
        ],
        "yz_points": [
            (0.70 * (1.0 - math.cos(math.radians(d))), 0.60)
            for d in range(0, 365, 15)
        ] + [
            (0.70 * (1.0 - math.cos(math.radians(d))), 0.60 + 0.45 * (d / 360.0))
            for d in range(0, 365, 15)
        ] + [
            (0.70 * (1.0 - math.cos(math.radians(d))), 1.05)
            for d in range(0, 185, 15)
        ],
    },
    "SEMICIRCLE_RT": {
        "label": "⑤ 半円を描いて往復する (SEMICIRCLE_RT)",
        "desc": "半径0.7mの半円弧を描いて前進(5秒)→1.5秒空中で静止→逆半円弧で元の位置・向きへ完全復帰します (約12秒) [ターコイズ点灯]",
        "xy_points": [
            (0.70 * math.sin(math.radians(d)), 0.70 * (1.0 - math.cos(math.radians(d))))
            for d in range(0, 185, 10)
        ] + [
            (0.70 * math.sin(math.radians(180 - d)), 0.70 * (1.0 - math.cos(math.radians(180 - d))))
            for d in range(0, 185, 10)
        ],
        "yz_points": [
            (0.70 * (1.0 - math.cos(math.radians(d))), 0.60)
            for d in range(0, 185, 15)
        ],
    },
}


class DroneShowGCS(ctk.CTk):
    def __init__(self):
        super().__init__()
        self.title("SPACE CLUB - DRONE SHOW GCS (6m × 6m Arena & HUD & 5 Maneuvers)")
        self.geometry("1440x860")
        self.minsize(1180, 720)
        ctk.set_appearance_mode("dark")

        # Telemetry State
        self.pitch = 0.0
        self.roll = 0.0
        self.yaw = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.state_code = 0
        self.armed = False
        self.flight_mode = "DISARMED"
        self.failsafe = False
        self.flow_quality = 0
        self.override_str = "NORMAL"

        self.origin_x = 0.0
        self.origin_y = 0.0
        self.has_origin = False

        self.trajectory_history = []  # List of (x_m, y_m)
        self.vertical_history = []    # List of (y_m, z_m)
        self.active_maneuver = "NONE"
        self.show_target_path = True
        self.current_show_act_title = ""
        self.maneuver_start_x = 0.0
        self.maneuver_start_y = 0.0
        self.maneuver_start_yaw = 0.0
        self.demo_mode = False
        self.demo_maneuver_start = time.time()

        self.packet_count = 0
        self.last_rate_calc_time = time.time()
        self.telemetry_rate_hz = 0.0

        # CSV Logging (utf-8-sig ensures Excel opens with correct encoding and BOM without garbling!)
        log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "flight_logs")
        os.makedirs(log_dir, exist_ok=True)
        self.csv_path = os.path.join(log_dir, f"droneshow_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
        self.csv_file = open(self.csv_path, mode="w", newline="", encoding="utf-8-sig")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time", "Armed", "Mode", "Rel_X_m", "Rel_Y_m", "Alt_m",
            "Yaw_deg", "Roll_deg", "Pitch_deg", "FlowQual", "Failsafe",
            "Pattern", "Override",
            "Cmd_Roll_PWM", "Cmd_Pitch_PWM", "Cmd_Thr_PWM", "Cmd_Yaw_PWM"
        ])
        self.csv_file.flush()

        # BLE Event Loop Thread (run_forever keeps loop alive for continuous notifications!)
        self.ble_client = None
        self.ble_loop = asyncio.new_event_loop()
        self.ble_thread = threading.Thread(target=self._start_ble_event_loop, daemon=True)
        self.ble_thread.start()
        self.is_connected = False
        self.device_name = DEFAULT_DEVICE_NAME

        # Build UI: Left Half (6m×6m Arena + HUD + Flight Control & 5 Maneuvers), Right Half (Telemetry + Vertical View + Logs)
        self._setup_layout()
        self._setup_header()
        self._setup_left_panel()
        self._setup_right_panel()

        self.update_arena()
        self.draw_hud()
        self.after(100, self._periodic_ui_update)

    def _start_ble_event_loop(self):
        """Dedicated background thread running the asyncio event loop indefinitely."""
        asyncio.set_event_loop(self.ble_loop)
        self.ble_loop.run_forever()

    def _setup_layout(self):
        # Left half (weight=5) and Right half (weight=4)
        self.grid_columnconfigure(0, weight=5)
        self.grid_columnconfigure(1, weight=4)
        self.grid_rowconfigure(0, weight=0)  # Header
        self.grid_rowconfigure(1, weight=1)  # Main Body

    # =====================================================
    # Header: Connection, Device Scan, Simulator Demo
    # =====================================================
    def _setup_header(self):
        self.header_frame = ctk.CTkFrame(self, fg_color="#181D24", corner_radius=0, height=52)
        self.header_frame.grid(row=0, column=0, columnspan=2, sticky="ew")

        self.logo_label = ctk.CTkLabel(
            self.header_frame,
            text="SPACE CLUB  |  DRONE SHOW GROUND STATION",
            font=ctk.CTkFont(size=16, weight="bold"),
            text_color="#00D2D3"
        )
        self.logo_label.pack(side="left", padx=18, pady=10)

        self.combo_devices = ctk.CTkComboBox(
            self.header_frame,
            values=[DEFAULT_DEVICE_NAME],
            width=165,
            command=self._on_device_selected
        )
        self.combo_devices.pack(side="left", padx=(8, 4), pady=10)

        self.btn_connect = ctk.CTkButton(
            self.header_frame,
            text="CONNECT BLE",
            fg_color="#0984E3",
            hover_color="#0768B2",
            width=120,
            command=self.toggle_ble_connection
        )
        self.btn_connect.pack(side="left", padx=4, pady=10)

        self.btn_scan = ctk.CTkButton(
            self.header_frame,
            text="SCAN",
            fg_color="#2D3436",
            hover_color="#636E72",
            width=70,
            command=self.start_device_scan
        )
        self.btn_scan.pack(side="left", padx=4, pady=10)

        self.switch_demo = ctk.CTkSwitch(
            self.header_frame,
            text="SIMULATOR DEMO",
            command=self.toggle_demo_mode,
            progress_color="#00B894"
        )
        self.switch_demo.pack(side="left", padx=14, pady=10)

        self.lbl_status = ctk.CTkLabel(
            self.header_frame,
            text="STATUS: DISCONNECTED",
            text_color="#FF4757",
            font=ctk.CTkFont(size=14, weight="bold")
        )
        self.lbl_status.pack(side="right", padx=18, pady=10)

    # =====================================================
    # Left Half Panel:
    #   Top: 6m × 6m Flight Arena (Left) + HUD Display (Right of Arena)
    #   Bottom: FLIGHT CONTROL & ACTIONS + 5 Maneuver Buttons
    # =====================================================
    def _setup_left_panel(self):
        self.left_panel = ctk.CTkFrame(self, fg_color="#12161C", corner_radius=8)
        self.left_panel.grid(row=1, column=0, padx=(12, 6), pady=10, sticky="nsew")
        self.left_panel.grid_rowconfigure(0, weight=1)  # Arena + HUD row expands
        self.left_panel.grid_rowconfigure(1, weight=0)  # Controls row fixed height
        self.left_panel.grid_columnconfigure(0, weight=1)

        # --- Top Container inside Left Panel: Arena (left) + HUD (right) ---
        self.left_top_frame = ctk.CTkFrame(self.left_panel, fg_color="transparent")
        self.left_top_frame.grid(row=0, column=0, sticky="nsew", padx=10, pady=(8, 4))
        self.left_top_frame.grid_columnconfigure(0, weight=3)  # 6m x 6m Arena pushed to left
        self.left_top_frame.grid_columnconfigure(1, weight=2)  # HUD Display alongside it on the left panel
        self.left_top_frame.grid_rowconfigure(1, weight=1)

        # 1A. Arena Title & Buttons
        self.arena_header = ctk.CTkFrame(self.left_top_frame, fg_color="transparent")
        self.arena_header.grid(row=0, column=0, sticky="ew", padx=(2, 6), pady=(0, 4))

        self.lbl_arena_title = ctk.CTkLabel(
            self.arena_header,
            text="FLIGHT ARENA (6m × 6m)",
            font=ctk.CTkFont(size=15, weight="bold"),
            text_color="#00D2D3"
        )
        self.lbl_arena_title.pack(side="left")

        self.btn_toggle_path = ctk.CTkButton(
            self.arena_header,
            text="経路表示: ON",
            width=96,
            height=26,
            fg_color="#16A085",
            hover_color="#1ABC9C",
            command=self.toggle_trajectory_preview
        )
        self.btn_toggle_path.pack(side="right", padx=3)

        self.btn_clear_trail = ctk.CTkButton(
            self.arena_header,
            text="CLEAR TRAIL",
            width=86,
            height=26,
            fg_color="#34495E",
            command=self.clear_trajectory_trail
        )
        self.btn_clear_trail.pack(side="right", padx=3)

        self.btn_zero_origin = ctk.CTkButton(
            self.arena_header,
            text="ORIGIN (0,0)",
            width=92,
            height=26,
            fg_color="#2C3E50",
            hover_color="#1A252F",
            command=self.reset_origin
        )
        self.btn_zero_origin.pack(side="right", padx=3)

        # 1B. 6m x 6m Arena Canvas (Left side, fixed min size)
        self.arena_canvas = tk.Canvas(
            self.left_top_frame,
            width=360,
            height=320,
            bg="#0B0E14",
            highlightthickness=2,
            highlightbackground="#232B38"
        )
        self.arena_canvas.grid(row=1, column=0, sticky="nsew", padx=(2, 6), pady=2)

        # 2A. HUD Header (Head-Up Display / Artificial Horizon + Vertical Profile)
        self.hud_header = ctk.CTkFrame(self.left_top_frame, fg_color="transparent")
        self.hud_header.grid(row=0, column=1, sticky="ew", padx=(6, 2), pady=(0, 4))

        self.lbl_hud_title = ctk.CTkLabel(
            self.hud_header,
            text="HUD (姿勢・人工水平儀 & 高度断面)",
            font=ctk.CTkFont(size=14, weight="bold"),
            text_color="#F1C40F"
        )
        self.lbl_hud_title.pack(side="left")

        # 2B. HUD Canvas (Artificial Horizon + Vertical Z-Y Plane Preview)
        self.hud_canvas = tk.Canvas(
            self.left_top_frame,
            width=240,
            height=320,
            bg="#18202C",
            highlightthickness=2,
            highlightbackground="#34495E"
        )
        self.hud_canvas.grid(row=1, column=1, sticky="nsew", padx=(6, 2), pady=2)

        # =================================================
        # Bottom of Left Panel: FLIGHT CONTROL & ACTIONS
        # =================================================
        self.ctrl_frame = ctk.CTkFrame(self.left_panel, fg_color="#181D24", corner_radius=8)
        self.ctrl_frame.grid(row=1, column=0, sticky="ew", padx=10, pady=(4, 10))

        self.lbl_actions = ctk.CTkLabel(
            self.ctrl_frame,
            text="FLIGHT CONTROL & ACTIONS (基本制御 & 5種マニューバ実行)",
            font=ctk.CTkFont(size=14, weight="bold"),
            text_color="#00D2D3"
        )
        self.lbl_actions.pack(pady=(6, 4))

        # --- Section 1: Basic Flight Mode Controls (2 rows x 3 cols) ---
        self.btn_grid = ctk.CTkFrame(self.ctrl_frame, fg_color="transparent")
        self.btn_grid.pack(fill="x", padx=8, pady=(0, 4))
        self.btn_grid.grid_columnconfigure((0, 1, 2), weight=1)

        self.btn_takeoff = ctk.CTkButton(
            self.btn_grid,
            text="🚀 AUTO TAKEOFF (離陸60cm)",
            fg_color="#0984E3",
            hover_color="#0768B2",
            height=36,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.send_command("TAKEOFF")
        )
        self.btn_takeoff.grid(row=0, column=0, padx=3, pady=3, sticky="ew")

        self.btn_loiter = ctk.CTkButton(
            self.btn_grid,
            text="📍 LOITER (現在地ホバリング)",
            fg_color="#00B894",
            hover_color="#008B70",
            height=36,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.execute_maneuver("NONE", "LOITER")
        )
        self.btn_loiter.grid(row=0, column=1, padx=3, pady=3, sticky="ew")

        self.btn_land = ctk.CTkButton(
            self.btn_grid,
            text="🛬 AUTO LAND (自動着陸)",
            fg_color="#E67E22",
            hover_color="#D35400",
            height=36,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.send_command("LAND")
        )
        self.btn_land.grid(row=0, column=2, padx=3, pady=3, sticky="ew")

        self.btn_althold = ctk.CTkButton(
            self.btn_grid,
            text="ALT_HOLD",
            fg_color="#2D3436",
            hover_color="#636E72",
            height=32,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.send_command("ALTHOLD")
        )
        self.btn_althold.grid(row=1, column=0, padx=3, pady=3, sticky="ew")

        self.btn_stabilize = ctk.CTkButton(
            self.btn_grid,
            text="STABILIZE",
            fg_color="#2D3436",
            hover_color="#636E72",
            height=32,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.send_command("STABILIZE")
        )
        self.btn_stabilize.grid(row=1, column=1, padx=3, pady=3, sticky="ew")

        self.btn_emergency = ctk.CTkButton(
            self.btn_grid,
            text="⚠️ EMERGENCY STOP",
            fg_color="#D63031",
            hover_color="#A82324",
            height=32,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.send_command("EMERGENCY_DISARM")
        )
        self.btn_emergency.grid(row=1, column=2, padx=3, pady=3, sticky="ew")

        # --- Section 2: 5 Autonomous Maneuver Buttons (2 rows x 3 cols) ---
        self.lbl_maneuver_sec = ctk.CTkLabel(
            self.ctrl_frame,
            text="▼ 軌道飛行アクション (離陸後ホバリング中にクリックで実行)",
            font=ctk.CTkFont(size=12, weight="bold"),
            text_color="#F1C40F"
        )
        self.lbl_maneuver_sec.pack(pady=(4, 2))

        # ★ 本番フル自動ドローンショー 開始ボタン (大型ゴールド)
        self.btn_full_show = ctk.CTkButton(
            self.ctrl_frame,
            text="★ 本番フル自動ドローンショー 開始 (START FULL SHOW)",
            fg_color="#D35400",
            hover_color="#E67E22",
            height=42,
            corner_radius=8,
            border_width=2,
            border_color="#F39C12",
            font=ctk.CTkFont(size=13, weight="bold"),
            command=lambda: self.execute_maneuver("FULL_SHOW", "CMD:SHOW")
        )
        self.btn_full_show.pack(fill="x", padx=8, pady=(2, 6))

        self.maneuver_grid = ctk.CTkFrame(self.ctrl_frame, fg_color="transparent")
        self.maneuver_grid.pack(fill="x", padx=8, pady=(0, 4))
        self.maneuver_grid.grid_columnconfigure((0, 1, 2), weight=1)

        # 1. 円を描く (ATT_CIRCLE)
        self.btn_m_circle = ctk.CTkButton(
            self.maneuver_grid,
            text="① 円を描く (CIRCLE)",
            fg_color="#16A085",
            hover_color="#1ABC9C",
            height=36,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.execute_maneuver("ATT_CIRCLE", "ATT_CIRCLE")
        )
        self.btn_m_circle.grid(row=0, column=0, padx=3, pady=3, sticky="ew")

        # 2. 上昇旋回する (SPIRAL)
        self.btn_m_spiral = ctk.CTkButton(
            self.maneuver_grid,
            text="② 上昇旋回する (SPIRAL)",
            fg_color="#2980B9",
            hover_color="#3498DB",
            height=36,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.execute_maneuver("SPIRAL", "SPIRAL")
        )
        self.btn_m_spiral.grid(row=0, column=1, padx=3, pady=3, sticky="ew")

        # 3. 楕円を垂直面で描く (VERT_ELLIPSE)
        self.btn_m_vellipse = ctk.CTkButton(
            self.maneuver_grid,
            text="③ 楕円を垂直面で描く",
            fg_color="#8E44AD",
            hover_color="#9B59B6",
            height=36,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.execute_maneuver("VERT_ELLIPSE", "VERT_ELLIPSE")
        )
        self.btn_m_vellipse.grid(row=0, column=2, padx=3, pady=3, sticky="ew")

        # 4. 左右に1メートル動く (LEFT_RIGHT_1M)
        self.btn_m_lr1m = ctk.CTkButton(
            self.maneuver_grid,
            text="④ 左右に1m動く",
            fg_color="#D35400",
            hover_color="#E67E22",
            height=36,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.execute_maneuver("LEFT_RIGHT_1M", "LEFT_RIGHT_1M")
        )
        self.btn_m_lr1m.grid(row=1, column=0, padx=3, pady=3, sticky="ew")

        # 5. 半円を描いて往復する (SEMICIRCLE_RT)
        self.btn_m_semicircle = ctk.CTkButton(
            self.maneuver_grid,
            text="⑤ 半円を描いて往復する",
            fg_color="#0097A7",
            hover_color="#00BCD4",
            height=36,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.execute_maneuver("SEMICIRCLE_RT", "SEMICIRCLE_RT")
        )
        self.btn_m_semicircle.grid(row=1, column=1, padx=3, pady=3, sticky="ew")

        # 6. 軌道停止・ホバリング復帰 (STOP MANEUVER -> LOITER)
        self.btn_m_stop = ctk.CTkButton(
            self.maneuver_grid,
            text="⏹ 軌道停止 (ホバリング保持)",
            fg_color="#576574",
            hover_color="#8395A7",
            height=36,
            corner_radius=6,
            border_width=0,
            font=ctk.CTkFont(size=12, weight="bold"),
            command=lambda: self.execute_maneuver("NONE", "LOITER")
        )
        self.btn_m_stop.grid(row=1, column=2, padx=3, pady=3, sticky="ew")

        # Active maneuver description banner (Fixed height & wraplength to prevent layout shift)
        self.lbl_active_maneuver = ctk.CTkLabel(
            self.ctrl_frame,
            text="選択中: 待機 / ホバリング (LOITER)",
            font=ctk.CTkFont(size=11, weight="bold"),
            text_color="#A4B0BE",
            height=28,
            wraplength=620
        )
        self.lbl_active_maneuver.pack(fill="x", padx=10, pady=(1, 3))

        # --- Section 3: Manual Command Input Bar ---
        self.cmd_bar = ctk.CTkFrame(self.ctrl_frame, fg_color="transparent")
        self.cmd_bar.pack(fill="x", padx=8, pady=(2, 6))

        self.entry_cmd = ctk.CTkEntry(
            self.cmd_bar,
            placeholder_text="コマンド直接入力 (例: YAW_DEG 90, YAW_DEG 180, ATT_CIRCLE 60 80 8.0, STOP)...",
            height=30
        )
        self.entry_cmd.pack(side="left", fill="x", expand=True, padx=(0, 6))
        self.entry_cmd.bind("<Return>", lambda event: self.send_manual_entry())

        self.btn_send_cmd = ctk.CTkButton(
            self.cmd_bar,
            text="SEND",
            width=70,
            height=30,
            command=self.send_manual_entry
        )
        self.btn_send_cmd.pack(side="right")

    # =====================================================
    # Right Panel: Large Telemetry + Status Cards + Logs
    # =====================================================
    def _setup_right_panel(self):
        self.right_panel = ctk.CTkFrame(self, fg_color="#12161C", corner_radius=8)
        self.right_panel.grid(row=1, column=1, padx=(6, 12), pady=10, sticky="nsew")

        # 1. Large Altitude & Position Readout
        self.alt_card = ctk.CTkFrame(self.right_panel, fg_color="#181D24", corner_radius=8)
        self.alt_card.pack(fill="x", padx=12, pady=(12, 6))

        self.lbl_alt_title = ctk.CTkLabel(
            self.alt_card,
            text="LiDAR AGL ALTITUDE (対地高度)",
            font=ctk.CTkFont(size=13, weight="bold"),
            text_color="#A4B0BE"
        )
        self.lbl_alt_title.pack(anchor="w", padx=15, pady=(8, 0))

        self.lbl_altitude = ctk.CTkLabel(
            self.alt_card,
            text="0.00 m",
            font=ctk.CTkFont(size=44, weight="bold"),
            text_color="#00D2D3"
        )
        self.lbl_altitude.pack(anchor="w", padx=15, pady=0)

        self.coords_frame = ctk.CTkFrame(self.alt_card, fg_color="transparent")
        self.coords_frame.pack(fill="x", padx=15, pady=(0, 8))

        self.lbl_pos_coords = ctk.CTkLabel(
            self.coords_frame,
            text="X: +0.00 m  |  Y: +0.00 m  |  Yaw: +0°",
            font=ctk.CTkFont(size=15, weight="bold"),
            text_color="#F5F6FA"
        )
        self.lbl_pos_coords.pack(side="left")

        self.lbl_rate = ctk.CTkLabel(
            self.coords_frame,
            text="RATE: 0.0 Hz",
            font=ctk.CTkFont(size=12, weight="bold"),
            text_color="#2ED573"
        )
        self.lbl_rate.pack(side="right")

        # 2. Status Cards Grid (Armed, Mode, Flow Qual, Override)
        self.status_cards = ctk.CTkFrame(self.right_panel, fg_color="#181D24", corner_radius=8)
        self.status_cards.pack(fill="x", padx=12, pady=6)
        self.status_cards.grid_columnconfigure((0, 1), weight=1)

        # Card 1: ARM STATUS
        self.card_armed = ctk.CTkFrame(self.status_cards, fg_color="#222B38", corner_radius=6)
        self.card_armed.grid(row=0, column=0, padx=6, pady=6, sticky="ew")
        self.lbl_card_armed_title = ctk.CTkLabel(self.card_armed, text="ARM STATUS", font=ctk.CTkFont(size=12))
        self.lbl_card_armed_title.pack(pady=(6, 0))
        self.lbl_card_armed = ctk.CTkLabel(self.card_armed, text="DISARMED", text_color="#FF4757", font=ctk.CTkFont(size=17, weight="bold"))
        self.lbl_card_armed.pack(pady=(0, 6))

        # Card 2: FLIGHT MODE
        self.card_mode = ctk.CTkFrame(self.status_cards, fg_color="#222B38", corner_radius=6)
        self.card_mode.grid(row=0, column=1, padx=6, pady=6, sticky="ew")
        self.lbl_card_mode_title = ctk.CTkLabel(self.card_mode, text="FLIGHT MODE", font=ctk.CTkFont(size=12))
        self.lbl_card_mode_title.pack(pady=(6, 0))
        self.lbl_card_mode = ctk.CTkLabel(self.card_mode, text="STABILIZE", text_color="#ECCC68", font=ctk.CTkFont(size=17, weight="bold"))
        self.lbl_card_mode.pack(pady=(0, 6))

        # Card 3: OPTICAL FLOW QUALITY
        self.card_flow = ctk.CTkFrame(self.status_cards, fg_color="#222B38", corner_radius=6)
        self.card_flow.grid(row=1, column=0, padx=6, pady=6, sticky="ew")
        self.lbl_card_flow_title = ctk.CTkLabel(self.card_flow, text="OPTICAL FLOW QUALITY", font=ctk.CTkFont(size=12))
        self.lbl_card_flow_title.pack(pady=(6, 0))
        self.lbl_card_flow = ctk.CTkLabel(self.card_flow, text="QUAL: 0 (NG)", text_color="#FF4757", font=ctk.CTkFont(size=17, weight="bold"))
        self.lbl_card_flow.pack(pady=(0, 6))

        # Card 4: PILOT RC OVERRIDE
        self.card_override = ctk.CTkFrame(self.status_cards, fg_color="#222B38", corner_radius=6)
        self.card_override.grid(row=1, column=1, padx=6, pady=6, sticky="ew")
        self.lbl_card_override_title = ctk.CTkLabel(self.card_override, text="PILOT RC INTERVENTION", font=ctk.CTkFont(size=12))
        self.lbl_card_override_title.pack(pady=(6, 0))
        self.lbl_card_override = ctk.CTkLabel(self.card_override, text="NORMAL", text_color="#2ED573", font=ctk.CTkFont(size=17, weight="bold"))
        self.lbl_card_override.pack(pady=(0, 6))

        # 3. Terminal Event Log Box
        self.log_frame = ctk.CTkFrame(self.right_panel, fg_color="#181D24", corner_radius=8)
        self.log_frame.pack(fill="both", expand=True, padx=12, pady=(6, 12))

        self.lbl_log_title = ctk.CTkLabel(
            self.log_frame,
            text="COMMUNICATION & EVENT LOG",
            font=ctk.CTkFont(size=13, weight="bold"),
            text_color="#A4B0BE"
        )
        self.lbl_log_title.pack(anchor="w", padx=12, pady=(8, 2))

        self.log_box = ctk.CTkTextbox(self.log_frame, font=ctk.CTkFont(family="Consolas", size=12))
        self.log_box.pack(fill="both", expand=True, padx=10, pady=(2, 10))
        self.log_msg("Space Club GCS (6m × 6m Arena + Left HUD + 5 Maneuvers) Ready.")
        self.log_msg(f"Log file: {os.path.basename(self.csv_path)}")

    # =====================================================
    # Left-Side HUD (Head-Up Display: Artificial Horizon + Vertical Profile)
    # =====================================================
    def draw_hud(self):
        """Draws the Artificial Horizon (top half) and Vertical Z-Y Plane Preview (bottom half) on the left panel."""
        self.hud_canvas.delete("all")
        cw = max(180, self.hud_canvas.winfo_width())
        ch = max(240, self.hud_canvas.winfo_height())

        # Split HUD canvas into:
        #   Top 55%: Artificial Horizon (Pitch / Roll HUD)
        #   Bottom 45%: Vertical Plane (Y-Z) Altitude & Vertical Ellipse / Spiral Preview
        hud_h = int(ch * 0.54)
        cx, cy = cw / 2.0, hud_h / 2.0

        # --- PART 1: Artificial Horizon (Sky & Ground) ---
        self.hud_canvas.create_rectangle(0, 0, cw, hud_h, fill="#2980B9", width=0)

        angle_rad = self.roll
        px_per_deg = 2.5
        pitch_offset = math.degrees(self.pitch) * px_per_deg

        dx = 350 * math.cos(angle_rad)
        dy = 350 * math.sin(angle_rad)
        x1, y1 = cx - dx, cy + dy + pitch_offset
        x2, y2 = cx + dx, cy - dy + pitch_offset

        px = 350 * math.sin(angle_rad)
        py = 350 * math.cos(angle_rad)

        # Ground polygon
        self.hud_canvas.create_polygon(
            x1, y1, x2, y2, x2 - px, y2 + py, x1 - px, y1 + py,
            fill="#795548", outline=""
        )
        # Horizon line
        self.hud_canvas.create_line(x1, y1, x2, y2, fill="#FFFFFF", width=2)

        # Pitch ladder lines
        for p in [-20, -10, 10, 20]:
            poff = p * px_per_deg
            lx1 = cx - 24 * math.cos(angle_rad) - px * (poff / 350.0)
            ly1 = cy + 24 * math.sin(angle_rad) + py * (poff / 350.0) + pitch_offset
            lx2 = cx + 24 * math.cos(angle_rad) - px * (poff / 350.0)
            ly2 = cy - 24 * math.sin(angle_rad) + py * (poff / 350.0) + pitch_offset
            self.hud_canvas.create_line(lx1, ly1, lx2, ly2, fill="#ECF0F1", width=1)

        # Fixed Center Reticle (Yellow Crosshair)
        self.hud_canvas.create_line(cx - 22, cy, cx - 6, cy, fill="#F1C40F", width=3)
        self.hud_canvas.create_line(cx + 6, cy, cx + 22, cy, fill="#F1C40F", width=3)
        self.hud_canvas.create_line(cx, cy - 10, cx, cy + 10, fill="#F1C40F", width=3)

        # HUD Roll/Pitch text overlay
        self.hud_canvas.create_rectangle(0, 0, cw, 22, fill="#111722", outline="")
        self.hud_canvas.create_text(
            cw / 2.0, 11,
            text=f"Roll: {math.degrees(self.roll):+4.1f}°   Pitch: {math.degrees(self.pitch):+4.1f}°",
            fill="#F1C40F", font=("Consolas", 10, "bold")
        )

        # --- PART 2: Vertical Plane (Left-Right Y vs Altitude Z) ---
        v_top = hud_h + 4
        v_h = ch - v_top
        self.hud_canvas.create_rectangle(0, v_top, cw, ch, fill="#0D1219", outline="#2C3E50", width=1)
        self.hud_canvas.create_text(
            cw / 2.0, v_top + 12,
            text="垂直面ビュー (横Y × 高度Z: 0〜1.4m)",
            fill="#00D2D3", font=("Arial", 9, "bold")
        )

        # Map Y in [-1.5m, +1.5m] -> [25, cw-20], Z in [0.0m, 1.4m] -> [ch-18, v_top+26]
        plot_left, plot_right = 32.0, cw - 16.0
        plot_bottom, plot_top = ch - 18.0, v_top + 26.0
        plot_w = max(40.0, plot_right - plot_left)
        plot_h = max(40.0, plot_bottom - plot_top)

        def to_vz(y_m, z_m):
            vx = plot_left + ((y_m + 1.5) / 3.0) * plot_w
            vz = plot_bottom - (min(max(z_m, 0.0), 1.4) / 1.4) * plot_h
            return vx, vz

        # Altitude grid lines (0.0m, 0.6m target hover, 1.0m, 1.2m ceiling)
        for gz, col in [(0.0, "#576574"), (0.60, "#2C3E50"), (1.00, "#1E272E"), (1.20, "#C0392B")]:
            gx1, gy1 = to_vz(-1.5, gz)
            gx2, gy2 = to_vz(1.5, gz)
            dash_pat = (3, 3) if gz in (0.60, 1.20) else None
            self.hud_canvas.create_line(gx1, gy1, gx2, gy2, fill=col, width=1, dash=dash_pat)
            self.hud_canvas.create_text(16, gy1, text=f"{gz:.1f}m", fill="#7F8C8D", font=("Arial", 8))

        # Target maneuver vertical path preview (e.g. VERT_ELLIPSE or SPIRAL)
        prev_key, m_info, act_title, prev_color = self.get_effective_preview_maneuver()
        if self.show_target_path:
            yz_pts = m_info.get("yz_points", [])
            if len(yz_pts) >= 2:
                v_coords = [coord for ym, zm in yz_pts for coord in to_vz(ym, zm)]
                self.hud_canvas.create_line(v_coords, fill=prev_color, width=2, dash=(4, 2))

        # Actual vertical trail
        if len(self.vertical_history) >= 2:
            vh_coords = [coord for ym, zm in self.vertical_history for coord in to_vz(ym, zm)]
            self.hud_canvas.create_line(vh_coords, fill="#00D2D3", width=2)

        # Current Drone Position in Vertical Plane
        dvx, dvz = to_vz(self.pos_y, self.pos_z)
        d_col = "#2ECC71" if self.armed else "#E74C3C"
        self.hud_canvas.create_oval(dvx - 6, dvz - 6, dvx + 6, dvz + 6, fill=d_col, outline="#FFFFFF", width=2)
        self.hud_canvas.create_text(
            dvx, max(v_top + 28, dvz - 12),
            text=f"Z:{self.pos_z:.2f}m",
            fill="#FFFFFF", font=("Arial", 8, "bold")
        )

    # =====================================================
    # 6m x 6m Arena Rendering (Top-Left)
    # =====================================================
    def update_arena(self):
        """Renders the 6m x 6m Drone Show arena, target maneuver preview, trajectory, and drone."""
        self.arena_canvas.delete("all")
        cw = max(200, self.arena_canvas.winfo_width())
        ch = max(200, self.arena_canvas.winfo_height())
        cx, cy = cw / 2.0, ch / 2.0

        # Arena bounds: 6.0m x 6.0m (-3.0m to +3.0m in X and Y)
        margin = 32.0
        drawable_size = min(cw - 2 * margin, ch - 2 * margin)
        scale = drawable_size / 6.0  # Pixels per meter

        def to_canvas(x_m, y_m):
            px = cx + (y_m * scale)
            py = cy - (x_m * scale)
            return px, py

        # 1. Outer Arena Boundary (6m x 6m)
        p_tl = to_canvas(3.0, -3.0)
        p_br = to_canvas(-3.0, 3.0)
        self.arena_canvas.create_rectangle(
            p_tl[0], p_tl[1], p_br[0], p_br[1],
            outline="#00D2D3", width=2, fill="#0F1318"
        )

        # 2. Safety Keep-In Perimeter (5m x 5m inner: -2.5m to +2.5m)
        s_tl = to_canvas(2.5, -2.5)
        s_br = to_canvas(-2.5, 2.5)
        self.arena_canvas.create_rectangle(
            s_tl[0], s_tl[1], s_br[0], s_br[1],
            outline="#F39C12", width=1, dash=(4, 4)
        )

        # 3. Grid Lines (Every 1m)
        for m in range(-3, 4):
            y1_x, y1_y = to_canvas(m, -3.0)
            y2_x, y2_y = to_canvas(m, 3.0)
            is_axis = (m == 0)
            color = "#3A4750" if is_axis else "#1E272E"
            width = 2 if is_axis else 1
            self.arena_canvas.create_line(y1_x, y1_y, y2_x, y2_y, fill=color, width=width)

            x1_x, x1_y = to_canvas(3.0, m)
            x2_x, x2_y = to_canvas(-3.0, m)
            self.arena_canvas.create_line(x1_x, x1_y, x2_x, x2_y, fill=color, width=width)

            if m != 0:
                lx, ly = to_canvas(-3.25, m)
                self.arena_canvas.create_text(lx, ly, text=f"{m:+d}m", fill="#747D8C", font=("Arial", 8))
                ty_x, ty_y = to_canvas(m, -3.3)
                self.arena_canvas.create_text(ty_x, ty_y, text=f"{m:+d}m", fill="#747D8C", font=("Arial", 8))

        # 4. Concentric Range Circles (Radius 1m, 2m)
        for r in [1.0, 2.0]:
            r_px = r * scale
            self.arena_canvas.create_oval(
                cx - r_px, cy - r_px, cx + r_px, cy + r_px,
                outline="#2C3E50", width=1, dash=(3, 3)
            )

        # 5. Takeoff Pad (Center 0.8m Circle + "H")
        pad_r = 0.4 * scale
        self.arena_canvas.create_oval(
            cx - pad_r, cy - pad_r, cx + pad_r, cy + pad_r,
            outline="#00CEC9", width=2, fill="#12232E"
        )
        self.arena_canvas.create_text(cx, cy, text="H", fill="#00CEC9", font=("Arial", 12, "bold"))

        # 6. Target Maneuver Guide Trajectory (Dynamic Next-Action Preview during Hovering)
        prev_key, m_info, act_title, prev_color = self.get_effective_preview_maneuver()
        if self.show_target_path:
            xy_pts = m_info.get("xy_points", [])
            if len(xy_pts) >= 2:
                # Rotate Body coordinates relative to drone start / current hover reference
                cos_yaw = math.cos(self.maneuver_start_yaw)
                sin_yaw = math.sin(self.maneuver_start_yaw)
                guide_pts = []
                for gx, gy in xy_pts:
                    rot_x = self.maneuver_start_x + (gx * cos_yaw - gy * sin_yaw)
                    rot_y = self.maneuver_start_y + (gx * sin_yaw + gy * cos_yaw)
                    guide_pts.extend(to_canvas(rot_x, rot_y))
                self.arena_canvas.create_line(guide_pts, fill=prev_color, width=2, dash=(6, 3))

            # Banner overlay showing current/next action on Arena Top
            if act_title and self.active_maneuver != "NONE":
                self.arena_canvas.create_rectangle(
                    10, 10, cw - 10, 32, fill="#121820", outline=prev_color, width=1
                )
                self.arena_canvas.create_text(
                    cw / 2.0, 21,
                    text=f">> {act_title}",
                    fill=prev_color, font=("Consolas", 10, "bold")
                )

        # 7. Actual Flight Trajectory Trail
        if len(self.trajectory_history) >= 2:
            trail_pts = [to_canvas(px, py) for px, py in self.trajectory_history]
            flat_pts = [coord for pt in trail_pts for coord in pt]
            self.arena_canvas.create_line(flat_pts, fill="#00D2D3", width=2, smooth=True)

        # 8. Drone Icon with Heading Arrow
        cur_x, cur_y = to_canvas(self.pos_x, self.pos_y)
        dr_color = "#2ECC71" if self.armed else "#E74C3C"

        drone_size = 12
        self.arena_canvas.create_oval(
            cur_x - drone_size, cur_y - drone_size,
            cur_x + drone_size, cur_y + drone_size,
            fill=dr_color, outline="#FFFFFF", width=2
        )

        arrow_len = 22
        hx = cur_x + arrow_len * math.sin(self.yaw)
        hy = cur_y - arrow_len * math.cos(self.yaw)
        self.arena_canvas.create_line(cur_x, cur_y, hx, hy, fill="#F1C40F", width=3, arrow=tk.LAST)

        self.arena_canvas.create_text(
            cur_x, cur_y + 20,
            text=f"({self.pos_x:+.2f}m, {self.pos_y:+.2f}m)",
            fill="#FFFFFF", font=("Arial", 9, "bold")
        )

    # =====================================================
    # Maneuver Execution & BLE Communication
    # =====================================================
    def toggle_trajectory_preview(self):
        """Toggles scheduled flight trajectory preview line on/off."""
        self.show_target_path = not self.show_target_path
        if self.show_target_path:
            self.btn_toggle_path.configure(text="経路表示: ON", fg_color="#16A085", hover_color="#1ABC9C")
            self.log_msg("予定飛行経路表示: ON (ホバリング中に次の動作経路へ自動切替)")
        else:
            self.btn_toggle_path.configure(text="経路表示: OFF", fg_color="#7F8C8D", hover_color="#95A5A6")
            self.log_msg("予定飛行経路表示: OFF (実飛行軌跡のみ表示)")
        self.update_arena()
        self.draw_hud()

    def get_effective_preview_maneuver(self):
        """
        Returns (preview_key, info_dict, display_title, preview_color)
        If FULL_SHOW is active: automatically switches to the NEXT upcoming maneuver
        during hovering phases (SHOW_HOVER_1 -> CIRCLE, SHOW_HOVER_2 -> SPIRAL, SHOW_HOVER_3 -> SEMICIRCLE).
        """
        if self.active_maneuver == "FULL_SHOW":
            tag = self.override_str.strip()
            # If in demo simulator mode, infer tag from flight_mode
            if self.demo_mode and tag == "NORMAL":
                mode_clean = self.flight_mode.replace("SHOW:", "SHOW_")
                if mode_clean in SHOW_PHASE_SEQUENCE:
                    tag = mode_clean
                elif self.flight_mode == "SHOW:HOVER1":
                    tag = "SHOW_HOVER_1"
                elif self.flight_mode == "SHOW:HOVER2":
                    tag = "SHOW_HOVER_2"
                elif self.flight_mode == "SHOW:HOVER3":
                    tag = "SHOW_HOVER_3"

            phase_cfg = SHOW_PHASE_SEQUENCE.get(tag, None)
            if phase_cfg:
                target_key = phase_cfg["key"]
                title = phase_cfg["act_name"]
                color = phase_cfg["color"]
                info = MANEUVER_INFO.get(target_key, MANEUVER_INFO["NONE"])
                return target_key, info, title, color
            else:
                info = MANEUVER_INFO["ATT_CIRCLE"]
                return "ATT_CIRCLE", info, "★ 本番フルショー: 次の動作 Act 1 真円旋回 (360°)", "#1ABC9C"
        else:
            m_key = self.active_maneuver
            info = MANEUVER_INFO.get(m_key, MANEUVER_INFO["NONE"])
            return m_key, info, info.get("label", ""), "#F1C40F"

    def execute_maneuver(self, maneuver_key, ble_cmd):
        """Selects the maneuver preview and sends the BLE command to the drone."""
        self.active_maneuver = maneuver_key
        self.maneuver_start_x = self.pos_x
        self.maneuver_start_y = self.pos_y
        self.maneuver_start_yaw = self.yaw
        self.demo_maneuver_start = time.time()
        info = MANEUVER_INFO.get(maneuver_key, MANEUVER_INFO["NONE"])
        short_desc = info['desc'][:65] + "..." if len(info['desc']) > 65 else info['desc']
        self.lbl_active_maneuver.configure(
            text=f"実行中: {info['label']} ({short_desc})",
            text_color="#F1C40F" if maneuver_key != "NONE" else "#A4B0BE"
        )
        self.send_command(ble_cmd)
        self.update_arena()
        self.draw_hud()

    def log_msg(self, text):
        t_str = datetime.now().strftime("%H:%M:%S.%f")[:-4]
        msg = f"[{t_str}] {text}\n"
        if hasattr(self, 'log_box'):
            self.log_box.insert("end", msg)
            self.log_box.see("end")
        print(msg.strip())

    def clear_trajectory_trail(self):
        self.trajectory_history.clear()
        self.vertical_history.clear()
        self.update_arena()
        self.draw_hud()
        self.log_msg("Flight trajectory trail cleared.")

    def reset_origin(self):
        self.origin_x = self.pos_x + self.origin_x
        self.origin_y = self.pos_y + self.origin_y
        self.has_origin = True
        self.trajectory_history.clear()
        self.vertical_history.clear()
        self.update_arena()
        self.draw_hud()
        self.log_msg("Zero Origin (0,0) set to current drone location.")

    def _on_device_selected(self, choice):
        self.device_name = choice
        self.log_msg(f"Selected Device: {choice}")

    def start_device_scan(self):
        self.btn_scan.configure(state="disabled", text="SCANNING...")

        async def _scan():
            self.log_msg("Starting BLE Scan (4.0s)...")
            devices = await BleakScanner.discover(timeout=4.0)
            names = [d.name for d in devices if d.name]
            xiao_names = [n for n in names if "Drone" in n or "XIAO" in n]
            found = xiao_names if xiao_names else names

            if found:
                self.combo_devices.configure(values=found)
                self.combo_devices.set(found[0])
                self.device_name = found[0]
                self.log_msg(f"Found {len(found)} device(s): {', '.join(found)}")
            else:
                self.log_msg("No BLE devices found. Ensure drone is powered.")
            self.btn_scan.configure(state="normal", text="SCAN")

        threading.Thread(target=lambda: asyncio.run(_scan()), daemon=True).start()

    def toggle_ble_connection(self):
        if not self.is_connected:
            self.connect_ble()
        else:
            self.disconnect_ble()

    def connect_ble(self):
        self.btn_connect.configure(state="disabled", text="CONNECTING...")
        self.lbl_status.configure(text="STATUS: CONNECTING...", text_color="#F39C12")
        asyncio.run_coroutine_threadsafe(self._ble_connect_worker(), self.ble_loop)

    async def _ble_connect_worker(self):
        try:
            self.log_msg(f"Connecting to {self.device_name}...")
            device = await BleakScanner.find_device_by_filter(
                lambda d, ad: d.name and (self.device_name in d.name),
                timeout=6.0
            )
            if not device:
                raise Exception(f"Device '{self.device_name}' not found.")

            self.ble_client = BleakClient(device, disconnected_callback=self._on_ble_disconnected)
            await self.ble_client.connect()
            self.is_connected = True

            await self.ble_client.start_notify(UART_TX_CHAR_UUID, self._ble_rx_handler)

            self.btn_connect.configure(state="normal", text="DISCONNECT", fg_color="#D63031")
            self.lbl_status.configure(text="STATUS: CONNECTED (ONLINE)", text_color="#2ECC71")
            self.log_msg(f"BLE Connected to {device.name} ({device.address})")

        except Exception as ex:
            self.is_connected = False
            self.btn_connect.configure(state="normal", text="CONNECT BLE", fg_color="#0984E3")
            self.lbl_status.configure(text="STATUS: FAILED", text_color="#FF4757")
            self.log_msg(f"Connection Failed: {ex}")

    def _on_ble_disconnected(self, client):
        self.is_connected = False
        self.btn_connect.configure(state="normal", text="CONNECT BLE", fg_color="#0984E3")
        self.lbl_status.configure(text="STATUS: DISCONNECTED", text_color="#FF4757")
        self.log_msg("BLE Disconnected from drone.")

    def disconnect_ble(self):
        async def _disc():
            if self.ble_client:
                await self.ble_client.disconnect()
        asyncio.run_coroutine_threadsafe(_disc(), self.ble_loop)

    def _ble_rx_handler(self, sender, data):
        """Processes incoming telemetry CSV lines from XIAO."""
        try:
            line = data.decode("utf-8").strip()
            self.packet_count += 1
            parts = line.split(",")
            if len(parts) >= 12:
                self.roll = float(parts[1])
                self.pitch = float(parts[2])
                self.yaw = float(parts[3])

                raw_x = float(parts[4])
                raw_y = float(parts[5])
                if not self.has_origin:
                    self.origin_x = raw_x
                    self.origin_y = raw_y
                    self.has_origin = True

                self.pos_x = raw_x - self.origin_x
                self.pos_y = raw_y - self.origin_y
                self.pos_z = float(parts[6])

                self.state_code = int(parts[7])
                self.armed = (int(parts[8]) == 1)
                self.flight_mode = parts[9]
                self.failsafe = (int(parts[10]) == 1)
                self.flow_quality = int(parts[11])
                self.override_str = parts[12] if len(parts) > 12 else "NORMAL"
                cmd_roll_pwm  = int(parts[13]) if len(parts) > 13 else 0
                cmd_pitch_pwm = int(parts[14]) if len(parts) > 14 else 0
                cmd_thr_pwm   = int(parts[15]) if len(parts) > 15 else 0
                cmd_yaw_pwm   = int(parts[16]) if len(parts) > 16 else 0

                if self.armed:
                    if (len(self.trajectory_history) == 0 or
                        math.hypot(self.pos_x - self.trajectory_history[-1][0], self.pos_y - self.trajectory_history[-1][1]) > 0.02):
                        self.trajectory_history.append((self.pos_x, self.pos_y))
                        if len(self.trajectory_history) > 600:
                            self.trajectory_history.pop(0)

                    self.vertical_history.append((self.pos_y, self.pos_z))
                    if len(self.vertical_history) > 400:
                        self.vertical_history.pop(0)

                self.csv_writer.writerow([
                    time.time(), int(self.armed), self.flight_mode,
                    f"{self.pos_x:.3f}", f"{self.pos_y:.3f}", f"{self.pos_z:.3f}",
                    f"{math.degrees(self.yaw):.2f}", f"{math.degrees(self.roll):.2f}", f"{math.degrees(self.pitch):.2f}",
                    self.flow_quality, int(self.failsafe), self.active_maneuver, self.override_str,
                    cmd_roll_pwm, cmd_pitch_pwm, cmd_thr_pwm, cmd_yaw_pwm
                ])
                self.csv_file.flush()

        except Exception:
            pass

    def send_manual_entry(self):
        cmd = self.entry_cmd.get().strip().upper()
        if cmd:
            first_token = cmd.split()[0]
            if first_token in ("SHOW", "FULL_SHOW", "CMD:SHOW", "START_SHOW"):
                self.execute_maneuver("FULL_SHOW", "CMD:SHOW")
                self.entry_cmd.delete(0, "end")
                return
            if first_token == "CIRCLE":
                # CIRCLEは成功実績抜群の姿勢制御円旋回 (ATT_CIRCLE) にルーティング
                self.execute_maneuver("ATT_CIRCLE", "ATT_CIRCLE")
            elif first_token in MANEUVER_INFO:
                self.execute_maneuver(first_token, cmd)
            elif first_token.startswith("ATT_CIRCLE"):
                self.execute_maneuver("ATT_CIRCLE", cmd)
            elif first_token.startswith("SPIRAL"):
                self.execute_maneuver("SPIRAL", cmd)
            elif first_token.startswith("SEMICIRCLE"):
                self.execute_maneuver("SEMICIRCLE_RT", cmd)
            else:
                self.send_command(cmd)
            self.entry_cmd.delete(0, "end")

    def send_command(self, cmd_str):
        self.log_msg(f"Sending Command: {cmd_str}")
        if self.demo_mode:
            self.log_msg(f"[DEMO SIM] Executed command: {cmd_str}")
            if cmd_str == "TAKEOFF":
                self.armed = True
                self.flight_mode = "LOI"
                self.pos_z = 0.60
            elif cmd_str in ("LAND", "EMERGENCY_DISARM"):
                self.armed = False
                self.flight_mode = "LND"
                self.pos_z = 0.0
                self.active_maneuver = "NONE"
            return

        if not self.is_connected or not self.ble_client:
            self.log_msg("ERROR: BLE未接続のためコマンドを送信できません。先にCONNECT BLEを押してください。")
            return

        async def _write():
            try:
                payload = (cmd_str + "\n").encode("utf-8")
                await self.ble_client.write_gatt_char(UART_RX_CHAR_UUID, payload, response=False)
                if cmd_str == "TAKEOFF":
                    self.log_msg(f"Sent to XIAO: {cmd_str} (安全ロック: プロポCH6スイッチONで離陸開始)")
                else:
                    self.log_msg(f"Sent to XIAO: {cmd_str}")
            except Exception as ex:
                self.log_msg(f"Command Error: {ex}")

        asyncio.run_coroutine_threadsafe(_write(), self.ble_loop)

    def toggle_demo_mode(self):
        self.demo_mode = self.switch_demo.get() == 1
        if self.demo_mode:
            self.log_msg("Simulator Demo Mode ENABLED. ①〜⑤のボタンを押すと軌道シミュレーションが動きます。")
            self.armed = True
            self.flight_mode = "LOI"
            self.flow_quality = 85
            self.pos_z = 0.60
            self.demo_maneuver_start = time.time()
        else:
            self.log_msg("Simulator Demo Mode DISABLED.")
            self.armed = False
            self.flight_mode = "STB"

    def _simulate_demo_motion(self, now):
        """Simulates all 5 maneuvers in 3D (X, Y, Z, Roll, Pitch) when SIMULATOR DEMO is active."""
        elapsed = now - self.demo_maneuver_start
        m = self.active_maneuver

        if m in ("CIRCLE", "ATT_CIRCLE"):
            omega = 2.0 * math.pi / 10.0
            theta = omega * elapsed
            self.pos_x = 0.70 * math.sin(theta)
            self.pos_y = 0.70 * (1.0 - math.cos(theta))
            self.pos_z = 0.60
            self.roll = 0.08 * math.sin(theta)
            self.pitch = -0.04
            self.yaw = theta
            self.flight_mode = "CIR"
        elif m == "SPIRAL":
            t_mod = min(elapsed, 10.0)
            omega = 2.0 * math.pi / 10.0
            theta = omega * t_mod
            self.pos_x = 0.70 * math.sin(theta)
            self.pos_y = 0.70 * (1.0 - math.cos(theta))
            self.pos_z = 0.60 + 0.45 * (t_mod / 10.0)
            self.roll = 0.08 * math.sin(theta)
            self.pitch = -0.04
            self.yaw = theta
            self.flight_mode = "SPI"
        elif m == "VERT_ELLIPSE":
            omega = 2.0 * math.pi / 8.0
            theta = omega * elapsed
            self.pos_x = 0.0
            self.pos_y = 0.6 * math.sin(theta)
            self.pos_z = 0.65 + 0.20 * math.cos(theta)
            self.roll = 0.09 * math.cos(theta)
            self.pitch = 0.0
            self.flight_mode = "VEL"
        elif m == "LEFT_RIGHT_1M":
            t_mod = elapsed % 7.0
            self.pos_x = 0.0
            self.pos_z = 0.60
            if t_mod < 3.0:
                self.pos_y = (t_mod / 3.0) * 1.0
                self.roll = 0.08
            elif t_mod < 4.0:
                self.pos_y = 1.0
                self.roll = 0.0
            else:
                self.pos_y = 1.0 - ((t_mod - 4.0) / 3.0) * 1.0
                self.roll = -0.08
            self.pitch = 0.0
            self.flight_mode = "LR1"
        elif m == "FULL_SHOW":
            t_show = elapsed % 46.0
            if t_show < 3.0:
                self.pos_x = 0.0
                self.pos_y = 0.0
                self.pos_z = (t_show / 3.0) * 0.60
                self.roll = 0.0
                self.pitch = 0.0
                self.yaw = 0.0
                self.flight_mode = "SHOW:TAKEOFF"
            elif t_show < 6.0:
                self.pos_x = 0.0
                self.pos_y = 0.0
                self.pos_z = 0.60
                self.roll = 0.0
                self.pitch = 0.0
                self.yaw = 0.0
                self.flight_mode = "SHOW:HOVER1"
            elif t_show < 16.0:
                t_circ = t_show - 6.0
                theta = (2.0 * math.pi / 10.0) * t_circ
                self.pos_x = 0.70 * math.sin(theta)
                self.pos_y = 0.70 * (1.0 - math.cos(theta))
                self.pos_z = 0.60
                self.roll = 0.08 * math.sin(theta)
                self.pitch = -0.04
                self.yaw = theta
                self.flight_mode = "SHOW:CIRCLE"
            elif t_show < 18.0:
                self.pos_x = 0.0
                self.pos_y = 0.0
                self.pos_z = 0.60
                self.roll = 0.0
                self.pitch = 0.0
                self.flight_mode = "SHOW:HOVER2"
            elif t_show < 28.0:
                t_spi = t_show - 18.0
                theta = (2.0 * math.pi / 10.0) * t_spi
                self.pos_x = 0.70 * math.sin(theta)
                self.pos_y = 0.70 * (1.0 - math.cos(theta))
                self.pos_z = 0.60 + 0.45 * (t_spi / 10.0)
                self.roll = 0.08 * math.sin(theta)
                self.pitch = -0.04
                self.yaw = theta
                self.flight_mode = "SHOW:SPIRAL"
            elif t_show < 30.0:
                self.pos_x = 0.0
                self.pos_y = 0.0
                self.pos_z = 1.05
                self.roll = 0.0
                self.pitch = 0.0
                self.flight_mode = "SHOW:HOVER3"
            elif t_show < 42.0:
                t_semi = t_show - 30.0
                self.pos_z = 1.05
                if t_semi < 5.0:
                    theta = math.pi * (t_semi / 5.0)
                elif t_semi < 6.5:
                    theta = math.pi
                else:
                    theta = math.pi * (1.0 - (t_semi - 6.5) / 5.5)
                self.pos_x = 0.70 * math.sin(theta)
                self.pos_y = 0.70 * (1.0 - math.cos(theta))
                self.roll = 0.06 * math.sin(theta)
                self.pitch = -0.06 * math.cos(theta)
                self.flight_mode = "SHOW:SEMICIRCLE"
            elif t_show < 44.0:
                self.pos_x = 0.0
                self.pos_y = 0.0
                self.pos_z = 0.60
                self.roll = 0.0
                self.pitch = 0.0
                self.flight_mode = "SHOW:LANDING"
            else:
                self.pos_x = 0.0
                self.pos_y = 0.0
                self.pos_z = max(0.0, 0.60 - (t_show - 44.0) * 0.3)
                self.flight_mode = "SHOW:COMPLETE"
        elif m == "SEMICIRCLE_RT":
            t_mod = elapsed % 11.0
            self.pos_z = 0.60
            if t_mod < 5.0:
                theta = math.pi * (t_mod / 5.0)
            elif t_mod < 6.0:
                theta = math.pi
            else:
                theta = math.pi * (1.0 - (t_mod - 6.0) / 5.0)
            self.pos_x = 0.7 * math.sin(theta)
            self.pos_y = 0.7 * (1.0 - math.cos(theta))
            self.roll = 0.06 * math.sin(theta)
            self.pitch = -0.06 * math.cos(theta)
            self.flight_mode = "SEM"
        else:
            self.pos_x = 0.02 * math.sin(now * 1.5)
            self.pos_y = 0.02 * math.cos(now * 1.3)
            self.pos_z = 0.60 + 0.01 * math.sin(now * 2.0)
            self.roll = 0.01 * math.sin(now * 1.5)
            self.pitch = 0.01 * math.cos(now * 1.3)
            self.flight_mode = "LOI"

        self.trajectory_history.append((self.pos_x, self.pos_y))
        if len(self.trajectory_history) > 400:
            self.trajectory_history.pop(0)
        self.vertical_history.append((self.pos_y, self.pos_z))
        if len(self.vertical_history) > 300:
            self.vertical_history.pop(0)

    def _periodic_ui_update(self):
        now = time.time()
        dt = now - self.last_rate_calc_time
        if dt >= 1.0:
            self.telemetry_rate_hz = self.packet_count / dt
            self.packet_count = 0
            self.last_rate_calc_time = now
            self.lbl_rate.configure(text=f"RATE: {self.telemetry_rate_hz:.1f} Hz")

        if self.demo_mode:
            self._simulate_demo_motion(now)

        # Update Telemetry Display
        self.lbl_altitude.configure(text=f"{self.pos_z:.2f} m")
        self.lbl_pos_coords.configure(
            text=f"X: {self.pos_x:+.2f} m  |  Y: {self.pos_y:+.2f} m  |  Yaw: {math.degrees(self.yaw):+.0f}°"
        )

        # Update Cards
        if self.armed:
            self.lbl_card_armed.configure(text="ARMED (ACTIVE)", text_color="#2ECC71")
        else:
            self.lbl_card_armed.configure(text="DISARMED", text_color="#FF4757")

        mode_names = {
            "STB": "STABILIZE",
            "ALT": "ALT_HOLD",
            "LOI": "LOITER (定点保持)",
            "LND": "LAND (着陸)",
            "CIR": "① CIRCLE (円軌道)",
            "SPI": "② SPIRAL (上昇旋回)",
            "VEL": "③ VERT_ELLIPSE (垂直楕円)",
            "LR1": "④ LEFT_RIGHT_1M (左右1m)",
            "SEM": "⑤ SEMICIRCLE (半円往復)",
        }
        m_txt = mode_names.get(self.flight_mode, self.flight_mode)
        self.lbl_card_mode.configure(text=m_txt)

        # Update active maneuver label with dynamic next-action information
        if self.active_maneuver == "FULL_SHOW":
            prev_key, m_info, act_title, prev_color = self.get_effective_preview_maneuver()
            disp_title = act_title[:70] + "..." if len(act_title) > 70 else act_title
            self.lbl_active_maneuver.configure(
                text=f"本番進行中: {disp_title}",
                text_color=prev_color
            )

        if self.flow_quality >= 50:
            self.card_flow.configure(fg_color="#222B38", border_width=0)
            self.lbl_card_flow.configure(text=f"QUAL: {self.flow_quality} (GOOD)", text_color="#2ECC71")
        elif self.flow_quality > 0:
            self.card_flow.configure(fg_color="#5C1822", border_width=2, border_color="#FF4757")
            self.lbl_card_flow.configure(text=f"QUAL: {self.flow_quality} (LOW)", text_color="#FF6B81")
        else:
            self.card_flow.configure(fg_color="#5C1822", border_width=2, border_color="#FF4757")
            self.lbl_card_flow.configure(text=f"QUAL: 0 (NO LOCK)", text_color="#FF6B81")

        if "OVERRIDE" in self.override_str or "ABORT" in self.override_str:
            self.lbl_card_override.configure(text="INTERVENED!", text_color="#FF4757")
        else:
            self.lbl_card_override.configure(text="NORMAL", text_color="#2ED573")

        # Redraw Arena & Left HUD
        self.update_arena()
        self.draw_hud()
        self.after(50, self._periodic_ui_update)


if __name__ == "__main__":
    app = DroneShowGCS()
    app.mainloop()
