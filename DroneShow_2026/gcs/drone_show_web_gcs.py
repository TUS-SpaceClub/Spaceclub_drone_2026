# ==============================================================================
# drone_show_web_gcs.py — Space Club Drone Show 2026
# 【Python BLE バックエンド ＋ HTML5/WebSocket 地上局サーバー】
# 特徴:
#   1. 実績ある bleak BLE 通信と CSV 自動ロギング (flight_logs/) を完全継承
#   2. aiohttp WebSocket によりブラウザの HTML GCS へゼロ遅延でテレメトリ配信
#   3. ホスト(PC)と観覧端末(iPad/スマホ)の自動権限分離 (誤操作完全防止)
#   4. スマホ・iPad向け 3Dポジションモニター自動レイアウト対応
#   5. Cloudflare Tunnel 自動統合: 4G/5G回線の観客スマホへ安全なHTTPS URLを発行
# ==============================================================================

import asyncio
import csv
import json
import logging
import math
import os
import re
import socket
import subprocess
import sys
import time
import webbrowser
from datetime import datetime

import serial
import serial.tools.list_ports
import aiohttp
from aiohttp import web, WSMsgType
from bleak import BleakClient, BleakScanner

# Suppress noisy TLS BadStatusLine traceback when mobile browsers attempt HTTPS locally
logging.getLogger("aiohttp.server").setLevel(logging.CRITICAL)


def _suppress_proactor_connection_lost_handler(loop, context):
    """
    Windows asyncio (ProactorEventLoop) でブラウザを閉じたりリロードした際に発生する
    無害な ConnectionResetError ([WinError 10054]) のコンソール警告を消音する。
    """
    exc = context.get("exception")
    if isinstance(exc, (ConnectionResetError, ConnectionAbortedError, BrokenPipeError)):
        return
    if getattr(exc, "winerror", None) == 10054:
        return
    msg = context.get("message", "")
    if "ConnectionResetError" in msg or "10054" in msg:
        return
    loop.default_exception_handler(context)

UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
UART_RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  # Write without response
UART_TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  # Notify

DEFAULT_DEVICE_NAME = "Drone_XIAO_1"
PORT = 8080


class DroneShowWebBackend:
    def __init__(self):
        self.ble_client = None
        self.serial_conn = None
        self.serial_task = None
        self.connection_type = "NONE"  # "SERIAL" or "BLE"
        self.is_connected = False
        self.device_name = DEFAULT_DEVICE_NAME
        self.ws_clients = {}  # ws -> is_host (bool)
        self.public_url = None

        # Telemetry state
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.has_origin = False

        self.state_code = 0
        self.armed = False
        self.flight_mode = "DISARMED"
        self.failsafe = False
        self.flow_quality = 0
        self.override_str = "NORMAL"
        self.active_maneuver = "NONE"

        self.packet_count = 0
        self.last_rate_time = time.time()
        self.rate_hz = 0.0

        # CSV Logging
        base_dir = os.path.dirname(os.path.abspath(__file__))
        log_dir = os.path.join(base_dir, "flight_logs")
        os.makedirs(log_dir, exist_ok=True)
        self.csv_path = os.path.join(
            log_dir, f"droneshow_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        )
        self.csv_file = open(self.csv_path, mode="w", newline="", encoding="utf-8-sig")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time", "Armed", "Mode", "Rel_X_m", "Rel_Y_m", "Alt_m",
            "Yaw_deg", "Roll_deg", "Pitch_deg", "FlowQual", "Failsafe",
            "Pattern", "Override",
            "Cmd_Roll_PWM", "Cmd_Pitch_PWM", "Cmd_Thr_PWM", "Cmd_Yaw_PWM"
        ])
        self.csv_file.flush()
        print(f"[LOG] CSV Flight Log initialized: {self.csv_path}")

    async def broadcast(self, payload: dict):
        if not self.ws_clients:
            return
        msg_str = json.dumps(payload, ensure_ascii=False)
        clients = list(self.ws_clients.keys())

        async def _send_one(ws):
            try:
                await asyncio.wait_for(ws.send_str(msg_str), timeout=0.25)
                return None
            except Exception:
                return ws

        results = await asyncio.gather(*(_send_one(ws) for ws in clients), return_exceptions=True)
        for res in results:
            if res is not None and not isinstance(res, Exception):
                self.ws_clients.pop(res, None)

    async def send_log(self, text: str, level: str = ""):
        print(f"[GCS] {text}")
        await self.broadcast({"type": "log", "text": text, "level": level})

    # ------------------------------------------------------------------
    # Wireless / Serial Operations (Dual: 2.4GHz ESB Dongle & BLE)
    # ------------------------------------------------------------------
    async def scan_devices(self):
        await self.send_log("Scanning for 2.4GHz ESB Dongle & BLE...")
        devices = []

        # 1. Check Serial COM Ports for USB ESB Dongle
        try:
            ports = list(serial.tools.list_ports.comports())
            for p in ports:
                desc = p.description or ""
                if p.vid == 0x2886 or "XIAO" in desc.upper() or "SERIAL" in desc.upper():
                    devices.append(f"{p.device} (2.4GHz ESB Dongle)")
                else:
                    devices.append(f"{p.device} ({desc})")
        except Exception as e:
            pass

        # 2. Check Bluetooth LE
        try:
            devs = await BleakScanner.discover(timeout=3.0)
            target_names = [d.name for d in devs if d.name and ("Drone" in d.name or "XIAO" in d.name)]
            if not target_names:
                target_names = [d.name for d in devs if d.name]
            devices.extend(target_names)
        except Exception:
            pass

        if not devices:
            devices = [DEFAULT_DEVICE_NAME]
        await self.broadcast({"type": "devices", "devices": devices})

    async def connect(self, target_name: str = DEFAULT_DEVICE_NAME):
        if self.is_connected:
            return

        port_match = re.match(r"^(COM\d+)", target_name.strip(), re.IGNORECASE)
        if port_match:
            port_name = port_match.group(1).upper()
            await self._connect_serial(port_name)
        else:
            await self._connect_ble(target_name)

    async def _connect_serial(self, port_name: str):
        self.device_name = port_name
        await self.send_log(f"Connecting to 2.4GHz ESB Dongle on {port_name}...")
        try:
            self.serial_conn = await asyncio.to_thread(
                serial.Serial, port=port_name, baudrate=115200, timeout=0.2
            )
            self.is_connected = True
            self.connection_type = "SERIAL"
            self.last_rate_time = time.time()
            self.packet_count = 0
            await self.send_log(f"Connected to 2.4GHz ESB Dongle: {port_name} (2477MHz Radio Ready)", "log-ok")
            await self.broadcast({"type": "ble_status", "connected": True})
            self.serial_task = asyncio.create_task(self._serial_rx_worker())
        except Exception as e:
            await self.send_log(f"Serial connection failed: {e}", "log-err")
            self.is_connected = False
            self.connection_type = "NONE"
            await self.broadcast({"type": "ble_status", "connected": False})

    def _read_serial_lines_sync(self):
        lines = []
        first = self.serial_conn.readline()
        if first:
            lines.append(first)
            while self.serial_conn.in_waiting > 0 and len(lines) < 32:
                nxt = self.serial_conn.readline()
                if not nxt:
                    break
                lines.append(nxt)
        return lines

    async def _serial_rx_worker(self):
        while self.is_connected and self.serial_conn and self.serial_conn.is_open:
            try:
                lines = await asyncio.to_thread(self._read_serial_lines_sync)
                if lines:
                    for line in lines:
                        self._on_telemetry_packet(None, bytearray(line))
                else:
                    now = time.time()
                    if now - self.last_rate_time >= 1.5 and self.rate_hz > 0.0:
                        self.rate_hz = 0.0
                        self.packet_count = 0
                        self.last_rate_time = now
                        await self.broadcast({
                            "type": "telemetry",
                            "data": {
                                "roll": self.roll, "pitch": self.pitch, "yaw": self.yaw,
                                "pos_x": self.pos_x, "pos_y": self.pos_y, "pos_z": self.pos_z,
                                "armed": self.armed, "flight_mode": self.flight_mode,
                                "failsafe": self.failsafe, "flow_quality": self.flow_quality,
                                "override_str": self.override_str, "rate_hz": 0.0,
                                "connected": self.is_connected,
                            },
                        })
            except Exception:
                await asyncio.sleep(0.05)
        if self.is_connected:
            await self.send_log(f"Serial Dongle {self.device_name} disconnected.", "log-err")
            self.is_connected = False
            self.connection_type = "NONE"
            await self.broadcast({"type": "ble_status", "connected": False})

    async def _connect_ble(self, target_name: str):
        self.device_name = target_name
        await self.send_log(f"Searching for target BLE: {self.device_name}...")
        try:
            dev = await BleakScanner.find_device_by_filter(
                lambda d, ad: d.name and self.device_name.lower() in d.name.lower(),
                timeout=6.0,
            )
            if not dev:
                await self.send_log(f"Device '{self.device_name}' not found.", "log-err")
                return

            self.ble_client = BleakClient(dev, disconnected_callback=self._on_ble_disconnect)
            await self.ble_client.connect()
            self.is_connected = True
            self.connection_type = "BLE"
            await self.send_log(f"Connected to BLE: {self.device_name}", "log-ok")
            await self.broadcast({"type": "ble_status", "connected": True})

            await self.ble_client.start_notify(UART_TX_CHAR_UUID, self._on_telemetry_packet)
        except Exception as e:
            await self.send_log(f"Connection failed: {e}", "log-err")
            self.is_connected = False
            self.connection_type = "NONE"
            await self.broadcast({"type": "ble_status", "connected": False})

    def _on_ble_disconnect(self, client):
        self.is_connected = False
        self.connection_type = "NONE"
        print(f"[GCS] BLE Disconnected: {self.device_name}")
        asyncio.create_task(self.broadcast({"type": "ble_status", "connected": False}))
        asyncio.create_task(self.send_log("BLE Disconnected.", "log-err"))

    async def disconnect(self):
        if self.serial_conn and self.serial_conn.is_open:
            try:
                await asyncio.to_thread(self.serial_conn.close)
            except Exception:
                pass
            self.serial_conn = None
        if self.ble_client and self.is_connected:
            try:
                await self.ble_client.disconnect()
            except Exception:
                pass
            self.ble_client = None
        self.is_connected = False
        self.connection_type = "NONE"
        await self.broadcast({"type": "ble_status", "connected": False})
        await self.send_log("Wireless connection closed.")

    async def send_command(self, cmd_str: str, maneuver_key: str = None):
        if not cmd_str:
            return
        if maneuver_key:
            self.active_maneuver = maneuver_key

        if not self.is_connected:
            await self.send_log(f"Not connected. Command buffered: {cmd_str}")
            return

        # 1. Send via USB Serial Dongle (ESB)
        if self.connection_type == "SERIAL" and self.serial_conn and self.serial_conn.is_open:
            try:
                payload = (cmd_str.strip() + "\n").encode("utf-8")
                await asyncio.to_thread(self.serial_conn.write, payload)
                await asyncio.to_thread(self.serial_conn.flush)
                if cmd_str == "TAKEOFF":
                    await self.send_log(f"Sent ESB -> {cmd_str} (安全ロック: プロポCH6スイッチONで離陸開始)", "log-ok")
                else:
                    await self.send_log(f"Sent ESB -> {cmd_str}", "log-ok")
            except Exception as e:
                await self.send_log(f"Send failed: {e}", "log-err")
            return

        # 2. Send via BLE Client
        if self.connection_type == "BLE" and self.ble_client and self.is_connected:
            try:
                line = (cmd_str.strip() + "\n").encode("utf-8")
                await self.ble_client.write_gatt_char(UART_RX_CHAR_UUID, line, response=False)
                if cmd_str == "TAKEOFF":
                    await self.send_log(f"Sent BLE -> {cmd_str} (安全ロック: プロポCH6スイッチONで離陸開始)", "log-ok")
                else:
                    await self.send_log(f"Sent BLE -> {cmd_str}", "log-ok")
            except Exception as e:
                await self.send_log(f"Send failed: {e}", "log-err")
            return

    # Backward compatibility aliases
    connect_ble = connect
    disconnect_ble = disconnect
    send_ble_command = send_command

    # ------------------------------------------------------------------
    # Telemetry Packet Parser (Dual Protocol: CSV String & Binary)
    # ------------------------------------------------------------------
    def _on_telemetry_packet(self, sender, data: bytearray):
        # 1. Primary: Real Drone Firmware UTF-8 CSV Telemetry
        # Format: millis,rollRad,pitchRad,yawRad,rawX,rawY,altM,stateCode,armed,modeStr,failsafe,flowQuality,stateTag,cmdRollPwm,cmdPitchPwm,cmdThrPwm,cmdYawPwm
        try:
            line = data.decode("utf-8", errors="ignore").strip()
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
                if self.active_maneuver != "FULL_SHOW" and self.override_str in ("NONE", "NORMAL", "OVERRIDE"):
                    self.active_maneuver = "NONE"
                cmd_roll_pwm  = int(parts[13]) if len(parts) > 13 else 0
                cmd_pitch_pwm = int(parts[14]) if len(parts) > 14 else 0
                cmd_thr_pwm   = int(parts[15]) if len(parts) > 15 else 0
                cmd_yaw_pwm   = int(parts[16]) if len(parts) > 16 else 0

                self.packet_count += 1
                now = time.time()
                if now - self.last_rate_time >= 1.0:
                    self.rate_hz = self.packet_count / (now - self.last_rate_time)
                    self.packet_count = 0
                    self.last_rate_time = now

                rel_x = self.pos_x
                rel_y = self.pos_y

                telemetry_payload = {
                    "type": "telemetry",
                    "data": {
                        "roll": self.roll,
                        "pitch": self.pitch,
                        "yaw": self.yaw,
                        "pos_x": rel_x,
                        "pos_y": rel_y,
                        "pos_z": self.pos_z,
                        "armed": self.armed,
                        "flight_mode": self.flight_mode,
                        "failsafe": self.failsafe,
                        "flow_quality": self.flow_quality,
                        "override_str": self.override_str,
                        "rate_hz": self.rate_hz,
                        "connected": self.is_connected,
                    },
                }
                asyncio.create_task(self.broadcast(telemetry_payload))

                # Numerical epoch time for full compatibility with existing analysis tools
                self.csv_writer.writerow([
                    time.time(), int(self.armed), self.flight_mode,
                    f"{rel_x:.3f}", f"{rel_y:.3f}", f"{self.pos_z:.3f}",
                    f"{math.degrees(self.yaw):.2f}", f"{math.degrees(self.roll):.2f}", f"{math.degrees(self.pitch):.2f}",
                    self.flow_quality, int(self.failsafe),
                    self.active_maneuver, self.override_str,
                    cmd_roll_pwm, cmd_pitch_pwm, cmd_thr_pwm, cmd_yaw_pwm
                ])
                if self.packet_count % 10 == 0:
                    self.csv_file.flush()
                return
        except Exception:
            pass

        # 2. Secondary Fallback: 32-byte Binary Protocol ('DR...')
        if len(data) >= 32 and data[0] == 0x44 and data[1] == 0x52:
            import struct
            try:
                fields = struct.unpack("<BBhhhhhhHHBB8s", data[:32])
                r_deg = fields[2] / 10.0
                p_deg = fields[3] / 10.0
                y_deg = fields[4] / 10.0
                vx_mm = fields[5]
                vy_mm = fields[6]
                alt_mm = fields[7]
                flow_qual = fields[8]
                state_code = fields[9]
                failsafe_val = fields[10]
                pat_state = fields[11]
                override_bytes = fields[12]

                try:
                    override_str = override_bytes.split(b"\x00")[0].decode("ascii", errors="ignore").strip()
                except Exception:
                    override_str = "NORMAL"
                if not override_str:
                    override_str = "NORMAL"

                self.roll = math.radians(r_deg)
                self.pitch = math.radians(p_deg)
                self.yaw = math.radians(y_deg)
                self.pos_z = alt_mm / 1000.0
                self.flow_quality = flow_qual
                self.failsafe = bool(failsafe_val & 0x01)
                self.override_str = override_str
                if self.active_maneuver != "FULL_SHOW" and self.override_str in ("NONE", "NORMAL", "OVERRIDE"):
                    self.active_maneuver = "NONE"

                dt = 0.05
                self.pos_x += (vx_mm / 1000.0) * dt
                self.pos_y += (vy_mm / 1000.0) * dt

                self.armed = bool(state_code & 0x01)
                mode_bits = (state_code >> 1) & 0x07
                mode_map = {0: "DISARMED", 1: "STABILIZE", 2: "ALT_HOLD", 3: "LOITER", 4: "LAND"}
                self.flight_mode = mode_map.get(mode_bits, "UNKNOWN")

                self.packet_count += 1
                now = time.time()
                if now - self.last_rate_time >= 1.0:
                    self.rate_hz = self.packet_count / (now - self.last_rate_time)
                    self.packet_count = 0
                    self.last_rate_time = now

                rel_x = self.pos_x - self.origin_x
                rel_y = self.pos_y - self.origin_y

                telemetry_payload = {
                    "type": "telemetry",
                    "data": {
                        "roll": self.roll,
                        "pitch": self.pitch,
                        "yaw": self.yaw,
                        "pos_x": rel_x,
                        "pos_y": rel_y,
                        "pos_z": self.pos_z,
                        "armed": self.armed,
                        "flight_mode": self.flight_mode,
                        "failsafe": self.failsafe,
                        "flow_quality": self.flow_quality,
                        "override_str": self.override_str,
                        "rate_hz": self.rate_hz,
                        "connected": self.is_connected,
                    },
                }
                asyncio.create_task(self.broadcast(telemetry_payload))

                self.csv_writer.writerow([
                    time.time(), int(self.armed), self.flight_mode,
                    f"{rel_x:.3f}", f"{rel_y:.3f}", f"{self.pos_z:.3f}",
                    f"{y_deg:.2f}", f"{r_deg:.2f}", f"{p_deg:.2f}",
                    self.flow_quality, int(self.failsafe),
                    self.active_maneuver, self.override_str,
                    0, 0, 0, 0
                ])
                if self.packet_count % 10 == 0:
                    self.csv_file.flush()

            except Exception:
                pass

    # ------------------------------------------------------------------
    # HTTP & WebSocket Handlers
    # ------------------------------------------------------------------
    async def handle_index(self, request):
        html_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "drone_show_gcs.html")
        return web.FileResponse(html_path, headers={"Cache-Control": "no-store, no-cache, must-revalidate"})

    async def handle_ws(self, request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)

        # Host verification: only 127.0.0.1 / localhost can issue commands
        client_ip = request.remote or ""
        is_host = client_ip in ("127.0.0.1", "::1", "localhost")
        self.ws_clients[ws] = is_host

        await ws.send_str(json.dumps({
            "type": "init_status",
            "connected": self.is_connected,
            "is_host": is_host,
            "client_ip": client_ip,
            "public_url": self.public_url,
        }))

        if is_host:
            try:
                ports = list(serial.tools.list_ports.comports())
                init_devs = []
                for p in ports:
                    desc = p.description or ""
                    if p.vid == 0x2886 or "XIAO" in desc.upper() or "SERIAL" in desc.upper():
                        init_devs.append(f"{p.device} (2.4GHz ESB Dongle)")
                    else:
                        init_devs.append(f"{p.device} ({desc})")
                if init_devs:
                    init_devs.append(DEFAULT_DEVICE_NAME)
                    await ws.send_str(json.dumps({"type": "devices", "devices": init_devs}))
            except Exception:
                pass

        async for msg in ws:
            if msg.type == WSMsgType.TEXT:
                try:
                    req = json.loads(msg.data)
                    act = req.get("action")

                    # Security: Viewers cannot trigger flight commands
                    if not self.ws_clients.get(ws, False):
                        continue

                    if act == "scan":
                        asyncio.create_task(self.scan_devices())
                    elif act == "connect":
                        asyncio.create_task(self.connect_ble(req.get("device", DEFAULT_DEVICE_NAME)))
                    elif act == "disconnect":
                        asyncio.create_task(self.disconnect_ble())
                    elif act == "command":
                        asyncio.create_task(self.send_ble_command(req.get("cmd", ""), req.get("maneuver")))
                    elif act == "reset_origin":
                        self.origin_x = self.pos_x + self.origin_x
                        self.origin_y = self.pos_y + self.origin_y
                        self.has_origin = True
                except Exception:
                    pass
            elif msg.type == WSMsgType.ERROR:
                break

        self.ws_clients.pop(ws, None)
        return ws


def get_local_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


def _load_local_env():
    """Load KEY=VALUE pairs from gcs/.env without overriding existing environment variables."""
    env_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".env")
    if not os.path.exists(env_path):
        return
    try:
        with open(env_path, "r", encoding="utf-8") as f:
            for raw in f:
                line = raw.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                k, v = line.split("=", 1)
                k = k.strip()
                v = v.strip().strip('"').strip("'")
                if k and not os.environ.get(k):
                    os.environ[k] = v
    except Exception as e:
        print(f"[WARN] Could not read .env: {e}")


async def update_cloudflare_worker_redirect(target_url: str, backend: DroneShowWebBackend = None):
    """
    Update Cloudflare Worker (e.g. https://your-worker.example.workers.dev)
    so the fixed QR code always 302-redirects to the latest trycloudflare.com URL.
    """
    _load_local_env()
    account_id = os.environ.get("CF_ACCOUNT_ID", "").strip()
    api_token = os.environ.get("CF_API_TOKEN", "").strip()
    cf_email = os.environ.get("CF_EMAIL", "").strip()
    worker_name = os.environ.get("CF_WORKER_NAME", "droneshow").strip() or "droneshow"
    fixed_url = os.environ.get("CF_FIXED_URL", "").strip()

    if not account_id or not api_token or not fixed_url:
        print("[INFO] Cloudflare Worker 自動更新スキップ: gcs/.env に CF_ACCOUNT_ID, CF_API_TOKEN, CF_FIXED_URL を設定してください。")
        return None

    worker_js = (
        "export default {\n"
        "  async fetch(request) {\n"
        f"    const target = new URL({json.dumps(target_url)});\n"
        "    const incoming = new URL(request.url);\n"
        "    target.pathname = incoming.pathname;\n"
        "    target.search = incoming.search;\n"
        "    return new Response(null, {\n"
        "      status: 302,\n"
        "      headers: {\n"
        '        "Location": target.toString(),\n'
        '        "Cache-Control": "no-store, no-cache, must-revalidate"\n'
        "      }\n"
        "    });\n"
        "  }\n"
        "};\n"
    )
    metadata = json.dumps({
        "main_module": "worker.js",
        "compatibility_date": "2024-01-01",
    })

    api_url = f"https://api.cloudflare.com/client/v4/accounts/{account_id}/workers/scripts/{worker_name}"
    # Global API Key (37文字の16進数) と API Token (Bearer) の両方に自動対応
    is_global_key = bool(re.fullmatch(r"[0-9a-fA-F]{37}", api_token))
    if is_global_key:
        headers_list = [
            {"X-Auth-Email": cf_email, "X-Auth-Key": api_token},
            {"Authorization": f"Bearer {api_token}"},
        ]
    else:
        headers_list = [
            {"Authorization": f"Bearer {api_token}"},
            {"X-Auth-Email": cf_email, "X-Auth-Key": api_token},
        ]

    try:
        async with aiohttp.ClientSession() as session:
            last_status = 0
            last_data = None
            for headers in headers_list:
                form = aiohttp.FormData()
                form.add_field("metadata", metadata, content_type="application/json")
                form.add_field("worker.js", worker_js, filename="worker.js", content_type="application/javascript+module")
                async with session.put(api_url, headers=headers, data=form, timeout=aiohttp.ClientTimeout(total=15)) as resp:
                    body_text = await resp.text()
                    last_status = resp.status
                    ok = resp.status == 200
                    try:
                        data = json.loads(body_text)
                        ok = ok and bool(data.get("success"))
                    except Exception:
                        data = body_text
                    last_data = data
                    if ok:
                        print("\n" + "=" * 72)
                        print(f"  ★ 固定QRコードURL 自動更新完了!")
                        print(f"  固定URL : {fixed_url}")
                        print(f"  転送先  : {target_url}")
                        print("=" * 72 + "\n")
                        if backend:
                            await backend.send_log(f"固定QRコード更新完了: {fixed_url} -> {target_url}", "log-ok")
                        return fixed_url
            print(f"[WARN] Cloudflare Worker 自動更新失敗 (HTTP {last_status}): {last_data}")
            if backend:
                await backend.send_log(f"Cloudflare Worker更新失敗 (HTTP {last_status})", "log-err")
            return None
    except Exception as e:
        print(f"[WARN] Cloudflare Worker 自動更新エラー: {e}")
        if backend:
            await backend.send_log(f"Cloudflare Worker更新エラー: {e}", "log-err")
        return None


async def start_cloudflare_tunnel(backend: DroneShowWebBackend):
    """Starts cloudflared tunnel to expose local GCS to public HTTPS (4G/5G mobile viewers)."""
    import shutil
    base_dir = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.join(base_dir, "cloudflared.exe"),
        os.path.abspath(os.path.join(base_dir, "..", "..", "..", "cloudflared.exe")),
        shutil.which("cloudflared") or "",
    ]
    cf_exe = next((p for p in candidates if p and os.path.exists(p)), None)
    if not cf_exe:
        return None

    try:
        proc = await asyncio.create_subprocess_exec(
            cf_exe, "tunnel", "--protocol", "http2", "--url", f"http://127.0.0.1:{PORT}",
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.PIPE,
        )

        recent_lines = []

        async def read_stream(stream):
            url_pattern = re.compile(r"https://[a-zA-Z0-9-]+\.trycloudflare\.com")
            while True:
                line = await stream.readline()
                if not line:
                    break
                line_str = line.decode("utf-8", errors="ignore").strip()
                if line_str:
                    recent_lines.append(line_str)
                    if len(recent_lines) > 10:
                        recent_lines.pop(0)
                match = url_pattern.search(line_str)
                if match and not backend.public_url:
                    tunnel_url = match.group(0)
                    backend.public_url = tunnel_url
                    print("\n" + "=" * 72)
                    print("  ★ 4G/5G 観客用 スマホ公開URL (Cloudflare 安全HTTPSトンネル):")
                    print(f"  URL: {tunnel_url}")
                    print("  ※ お客さんはWi-Fi不要！ 4G/5Gのままカメラで上記URLを開くだけでOK！")
                    print("=" * 72 + "\n")
                    fixed_url = await update_cloudflare_worker_redirect(tunnel_url, backend)
                    if fixed_url:
                        backend.public_url = fixed_url
                    await backend.broadcast({"type": "public_url", "url": backend.public_url})

        async def watch_tunnel_exit():
            rc = await proc.wait()
            if not backend.public_url:
                print(f"\n[WARN] Cloudflare Tunnel exited before issuing URL (code={rc}).")
                for err_line in recent_lines[-5:]:
                    print(f"  [cloudflared] {err_line}")
                print()

        asyncio.create_task(read_stream(proc.stderr))
        asyncio.create_task(read_stream(proc.stdout))
        asyncio.create_task(watch_tunnel_exit())
        return proc
    except Exception as e:
        print(f"[WARN] Could not start Cloudflare tunnel: {e}")
        return None


async def main():
    loop = asyncio.get_running_loop()
    loop.set_exception_handler(_suppress_proactor_connection_lost_handler)

    backend = DroneShowWebBackend()
    app = web.Application()
    app.router.add_get("/", backend.handle_index)
    app.router.add_get("/ws", backend.handle_ws)

    runner = web.AppRunner(app)
    await runner.setup()
    site = web.TCPSite(runner, "0.0.0.0", PORT)
    await site.start()

    local_ip = get_local_ip()
    url = f"http://localhost:{PORT}"
    print("=" * 72)
    print("  SPACE CLUB DRONE SHOW 2026 - HTML5 WEB GCS SERVER STARTED!")
    print(f"  [PC Controller URL]  : {url} (Full Control)")
    print(f"  [Local Wi-Fi Monitor]: http://{local_ip}:{PORT} (View Only / 3D Monitor)")
    print("=" * 72)

    # Launch Cloudflare tunnel for 4G/5G public access
    cf_proc = await start_cloudflare_tunnel(backend)

    webbrowser.open(url)

    try:
        while True:
            await asyncio.sleep(3600)
    finally:
        if cf_proc and cf_proc.returncode is None:
            try:
                cf_proc.terminate()
            except ProcessLookupError:
                pass


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nShutting down Web GCS Server.")
