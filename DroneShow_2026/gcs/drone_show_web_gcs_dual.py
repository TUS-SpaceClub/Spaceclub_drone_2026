#!/usr/bin/env python3
"""
Space Club Drone Show 2026 - Dual-Drone HTML5 Web GCS Server
Supports simultaneous 2-drone control & 3D telemetry visualization (Drone 1 & Drone 2)
via a single 2.4GHz ESB USB Dongle (TDMA/ID-prefixed packets D1,... / D2,...).
"""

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
from aiohttp import web, WSMsgType

logging.getLogger("aiohttp").setLevel(logging.WARNING)
logging.getLogger("asyncio").setLevel(logging.CRITICAL)


def _suppress_proactor_connection_lost_handler(loop, context):
    exc = context.get("exception")
    if isinstance(exc, ConnectionResetError):
        return
    loop.default_exception_handler(context)


PORT = 8081


class SingleDroneState:
    def __init__(self, drone_id: int, default_stage_y: float):
        self.drone_id = drone_id
        self.stage_offset_x = 0.0
        self.stage_offset_y = default_stage_y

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
        self.last_rx_time = 0.0
        self.rate_hz = 0.0

    def to_dict(self, dongle_connected: bool):
        now = time.time()
        if now - self.last_rate_time >= 1.5 and self.rate_hz > 0.0 and (now - self.last_rx_time >= 1.5):
            self.rate_hz = 0.0
            self.packet_count = 0
            self.last_rate_time = now
        active_link = dongle_connected and ((now - self.last_rx_time) < 2.5)
        return {
            "drone_id": self.drone_id,
            "roll": self.roll,
            "pitch": self.pitch,
            "yaw": self.yaw,
            "pos_x": self.pos_x + self.stage_offset_x,
            "pos_y": self.pos_y + self.stage_offset_y,
            "raw_rel_x": self.pos_x,
            "raw_rel_y": self.pos_y,
            "pos_z": self.pos_z,
            "stage_offset_x": self.stage_offset_x,
            "stage_offset_y": self.stage_offset_y,
            "armed": self.armed,
            "flight_mode": self.flight_mode,
            "failsafe": self.failsafe,
            "flow_quality": self.flow_quality,
            "override_str": self.override_str,
            "active_maneuver": self.active_maneuver,
            "rate_hz": self.rate_hz,
            "connected": active_link,
        }


class DualDroneShowWebBackend:
    def __init__(self):
        self.serial_conn = None
        self.serial_task = None
        self.is_connected = False
        self.device_name = "COM_ESB"
        self.ws_clients = {}
        self.public_url = None

        # Drone 1 (Left: Y = -1.0m) & Drone 2 (Right: Y = +1.0m)
        self.drones = {
            1: SingleDroneState(1, -1.0),
            2: SingleDroneState(2, +1.0),
        }

        log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "flight_logs")
        os.makedirs(log_dir, exist_ok=True)
        self.csv_path = os.path.join(
            log_dir, f"droneshow_dual_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        )
        self.csv_file = open(self.csv_path, mode="w", newline="", encoding="utf-8-sig")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time", "Drone_ID", "Armed", "Mode", "Rel_X_m", "Rel_Y_m", "Alt_m",
            "Yaw_deg", "Roll_deg", "Pitch_deg", "FlowQual", "Failsafe",
            "Pattern", "Override",
            "Cmd_Roll_PWM", "Cmd_Pitch_PWM", "Cmd_Thr_PWM", "Cmd_Yaw_PWM"
        ])
        self.csv_file.flush()
        print(f"[DUAL LOG] CSV Flight Log initialized: {self.csv_path}")

    async def broadcast(self, payload: dict):
        if not self.ws_clients:
            return
        msg_str = json.dumps(payload)
        dead = []
        for ws in list(self.ws_clients.keys()):
            try:
                await ws.send_str(msg_str)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.ws_clients.pop(ws, None)

    async def send_log(self, text: str, level: str = ""):
        print(f"[DUAL GCS] {text}")
        await self.broadcast({"type": "log", "text": text, "level": level})

    async def scan_devices(self):
        await self.send_log("Scanning for 2.4GHz ESB Dongle...")
        devices = []
        try:
            ports = list(serial.tools.list_ports.comports())
            for p in ports:
                desc = p.description or ""
                if p.vid == 0x2886 or "XIAO" in desc.upper() or "SERIAL" in desc.upper():
                    devices.append(f"{p.device} (2.4GHz ESB Dongle)")
                else:
                    devices.append(f"{p.device} ({desc})")
        except Exception as e:
            await self.send_log(f"Serial scan error: {e}", "log-err")
        await self.broadcast({"type": "devices", "devices": devices})

    async def connect(self, target_name: str):
        if self.is_connected:
            await self.disconnect()
        port_match = re.match(r"^(COM\d+)", target_name.strip(), re.IGNORECASE)
        port_name = port_match.group(1).upper() if port_match else target_name.strip()
        self.device_name = port_name
        await self.send_log(f"Connecting to 2.4GHz ESB Dongle on {port_name}...")
        try:
            self.serial_conn = await asyncio.to_thread(
                serial.Serial, port=port_name, baudrate=115200, timeout=0.2
            )
            self.is_connected = True
            await self.send_log(f"Connected to 2.4GHz ESB Dongle: {port_name} (Dual-Drone Ready)", "log-ok")
            await self.broadcast({"type": "ble_status", "connected": True})
            self.serial_task = asyncio.create_task(self._serial_rx_worker())
        except Exception as e:
            await self.send_log(f"Serial connection failed: {e}", "log-err")
            self.is_connected = False
            await self.broadcast({"type": "ble_status", "connected": False})

    async def _serial_rx_worker(self):
        while self.is_connected and self.serial_conn and self.serial_conn.is_open:
            try:
                line = await asyncio.to_thread(self.serial_conn.readline)
                if line:
                    self._on_telemetry_line(line.decode("utf-8", errors="ignore").strip())
            except Exception:
                await asyncio.sleep(0.05)
        if self.is_connected:
            await self.send_log(f"Serial Dongle {self.device_name} disconnected.", "log-err")
            self.is_connected = False
            await self.broadcast({"type": "ble_status", "connected": False})

    async def disconnect(self):
        if self.serial_conn and self.serial_conn.is_open:
            try:
                await asyncio.to_thread(self.serial_conn.close)
            except Exception:
                pass
            self.serial_conn = None
        self.is_connected = False
        await self.broadcast({"type": "ble_status", "connected": False})
        await self.send_log("Wireless connection closed.")

    async def send_command(self, cmd_str: str, target: str = "ALL", maneuver_key: str = None):
        if not cmd_str:
            return
        cmd_clean = cmd_str.strip().upper()
        target_clean = (target or "ALL").strip().upper()

        # Prefix with D1:, D2:, MIRROR:, or ALL: unless already prefixed
        if not any(cmd_clean.startswith(p) for p in ("D1:", "D2:", "ALL:", "MIRROR:")):
            wire_cmd = f"{target_clean}:{cmd_clean}"
        else:
            wire_cmd = cmd_clean

        if maneuver_key:
            if wire_cmd.startswith("D1:"):
                self.drones[1].active_maneuver = maneuver_key
            elif wire_cmd.startswith("D2:"):
                self.drones[2].active_maneuver = maneuver_key
            else:
                self.drones[1].active_maneuver = maneuver_key
                self.drones[2].active_maneuver = maneuver_key

        if not self.is_connected or not self.serial_conn or not self.serial_conn.is_open:
            await self.send_log(f"Not connected. Command buffered: {wire_cmd}")
            return

        try:
            payload = (wire_cmd + "\n").encode("utf-8")
            await asyncio.to_thread(self.serial_conn.write, payload)
            await asyncio.to_thread(self.serial_conn.flush)
            await self.send_log(f"Sent ESB -> {wire_cmd}", "log-ok")
        except Exception as e:
            await self.send_log(f"Send failed: {e}", "log-err")

    def _on_telemetry_line(self, line: str):
        if not line:
            return
        try:
            parts = line.split(",")
            drone_id = 1
            if parts[0].startswith("D") and len(parts[0]) == 2 and parts[0][1].isdigit():
                drone_id = int(parts[0][1])
                parts = parts[1:]

            if drone_id not in self.drones or len(parts) < 12:
                return

            d = self.drones[drone_id]
            d.roll = float(parts[1])
            d.pitch = float(parts[2])
            d.yaw = float(parts[3])

            raw_x = float(parts[4])
            raw_y = float(parts[5])
            if not d.has_origin:
                d.origin_x = raw_x
                d.origin_y = raw_y
                d.has_origin = True

            d.pos_x = raw_x - d.origin_x
            d.pos_y = raw_y - d.origin_y
            d.pos_z = float(parts[6])

            d.state_code = int(parts[7])
            d.armed = (int(parts[8]) == 1)
            d.flight_mode = parts[9]
            d.failsafe = (int(parts[10]) == 1)
            d.flow_quality = int(parts[11])
            d.override_str = parts[12] if len(parts) > 12 else "NORMAL"
            if d.active_maneuver != "FULL_SHOW" and d.override_str in ("NONE", "NORMAL", "OVERRIDE"):
                d.active_maneuver = "NONE"

            cmd_roll_pwm  = int(parts[13]) if len(parts) > 13 else 0
            cmd_pitch_pwm = int(parts[14]) if len(parts) > 14 else 0
            cmd_thr_pwm   = int(parts[15]) if len(parts) > 15 else 0
            cmd_yaw_pwm   = int(parts[16]) if len(parts) > 16 else 0

            now = time.time()
            d.last_rx_time = now
            d.packet_count += 1
            if now - d.last_rate_time >= 1.0:
                d.rate_hz = d.packet_count / (now - d.last_rate_time)
                d.packet_count = 0
                d.last_rate_time = now

            payload = {
                "type": "dual_telemetry",
                "drones": {
                    "1": self.drones[1].to_dict(self.is_connected),
                    "2": self.drones[2].to_dict(self.is_connected),
                },
            }
            asyncio.create_task(self.broadcast(payload))

            self.csv_writer.writerow([
                now, drone_id, int(d.armed), d.flight_mode,
                f"{d.pos_x:.3f}", f"{d.pos_y:.3f}", f"{d.pos_z:.3f}",
                f"{math.degrees(d.yaw):.2f}", f"{math.degrees(d.roll):.2f}", f"{math.degrees(d.pitch):.2f}",
                d.flow_quality, int(d.failsafe),
                d.active_maneuver, d.override_str,
                cmd_roll_pwm, cmd_pitch_pwm, cmd_thr_pwm, cmd_yaw_pwm
            ])
            if (self.drones[1].packet_count + self.drones[2].packet_count) % 10 == 0:
                self.csv_file.flush()
        except Exception:
            pass

    async def handle_index(self, request):
        html_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "drone_show_gcs_dual.html")
        return web.FileResponse(html_path)

    async def handle_ws(self, request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)

        client_ip = request.remote or ""
        is_host = client_ip in ("127.0.0.1", "::1", "localhost")
        self.ws_clients[ws] = is_host

        await ws.send_str(json.dumps({
            "type": "init_status",
            "connected": self.is_connected,
            "is_host": is_host,
            "client_ip": client_ip,
            "public_url": self.public_url,
            "drones": {
                "1": self.drones[1].to_dict(self.is_connected),
                "2": self.drones[2].to_dict(self.is_connected),
            },
        }))

        if is_host:
            await self.scan_devices()

        async for msg in ws:
            if msg.type == WSMsgType.TEXT:
                try:
                    req = json.loads(msg.data)
                    act = req.get("action")
                    if not self.ws_clients.get(ws, False):
                        continue

                    if act == "scan":
                        asyncio.create_task(self.scan_devices())
                    elif act == "connect":
                        asyncio.create_task(self.connect(req.get("device", "COM3")))
                    elif act == "disconnect":
                        asyncio.create_task(self.disconnect())
                    elif act == "command":
                        asyncio.create_task(self.send_command(
                            req.get("cmd", ""),
                            req.get("target", "ALL"),
                            req.get("maneuver")
                        ))
                    elif act == "reset_origin":
                        for d in self.drones.values():
                            d.origin_x = d.pos_x + d.origin_x
                            d.origin_y = d.pos_y + d.origin_y
                            d.has_origin = True
                    elif act == "set_stage_offset":
                        spacing = float(req.get("spacing_m", 2.0))
                        self.drones[1].stage_offset_y = -spacing / 2.0
                        self.drones[2].stage_offset_y = +spacing / 2.0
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


async def main():
    loop = asyncio.get_running_loop()
    loop.set_exception_handler(_suppress_proactor_connection_lost_handler)

    backend = DualDroneShowWebBackend()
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
    print("  SPACE CLUB DRONE SHOW 2026 - DUAL-DRONE WEB GCS SERVER STARTED!")
    print(f"  [PC Controller URL]  : {url} (Dual Control: ALL / MIRROR / D1 / D2)")
    print(f"  [Local Wi-Fi Monitor]: http://{local_ip}:{PORT} (View Only / 3D Dual Monitor)")
    print("=" * 72)

    webbrowser.open(url)
    while True:
        await asyncio.sleep(3600)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nShutting down Dual-Drone Web GCS Server.")
