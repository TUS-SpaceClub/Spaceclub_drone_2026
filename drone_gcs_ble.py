import customtkinter as ctk
import tkinter as tk
import math
import threading
import asyncio
from bleak import BleakClient, BleakScanner

# -----------------------------------------------------
# BLE Settings
# -----------------------------------------------------
DEVICE_NAME = "Drone_XIAO_1"
UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
UART_RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  # PC -> XIAO
UART_TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  # XIAO -> PC

# -----------------------------------------------------
# UI Settings
# -----------------------------------------------------
ctk.set_appearance_mode("Dark")
ctk.set_default_color_theme("blue")

class ModernDroneGCS(ctk.CTk):
    def __init__(self):
        super().__init__()
        
        self.title("NTM Drone Control Station (BLE)")
        self.geometry("900x650")
        
        # --- State Variables ---
        self.pitch = 0.0
        self.roll = 0.0
        self.yaw = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.battery_v = 0.0
        self.drone_state = 0
        
        # --- BLE Variables ---
        self.ble_client = None
        self.ble_loop = asyncio.new_event_loop()
        self.ble_thread = None
        self.is_connected = False
        
        self.setup_ui()
        
    def setup_ui(self):
        self.grid_columnconfigure(0, weight=1)
        self.grid_columnconfigure(1, weight=1)
        self.grid_rowconfigure(1, weight=1)
        
        # ========================================
        # HEADER (TOP)
        # ========================================
        self.header_frame = ctk.CTkFrame(self, height=60, corner_radius=0)
        self.header_frame.grid(row=0, column=0, columnspan=2, sticky="ew")
        
        self.lbl_title = ctk.CTkLabel(self.header_frame, text="NTM BLE CONTROL STATION", font=ctk.CTkFont(size=20, weight="bold"))
        self.lbl_title.pack(side="left", padx=20, pady=15)
        
        self.btn_connect = ctk.CTkButton(self.header_frame, text="CONNECT BLE", fg_color="#2980B9", command=self.toggle_ble_connection)
        self.btn_connect.pack(side="left", padx=20, pady=15)

        self.lbl_status = ctk.CTkLabel(self.header_frame, text="DISCONNECTED", text_color="#FF0000", font=ctk.CTkFont(size=16, weight="bold"))
        self.lbl_status.pack(side="right", padx=20, pady=15)
        
        self.lbl_battery = ctk.CTkLabel(self.header_frame, text="BATTERY: -- V (--%)", font=ctk.CTkFont(size=16, weight="bold"))
        self.lbl_battery.pack(side="right", padx=20, pady=15)

        # ========================================
        # LEFT PANEL (HUD & RADAR)
        # ========================================
        self.left_panel = ctk.CTkFrame(self)
        self.left_panel.grid(row=1, column=0, padx=20, pady=20, sticky="nsew")
        
        self.lbl_hud = ctk.CTkLabel(self.left_panel, text="ATTITUDE (HUD)", font=ctk.CTkFont(size=14, weight="bold"))
        self.lbl_hud.pack(pady=(10,0))
        
        self.hud_canvas = tk.Canvas(self.left_panel, width=300, height=200, bg="#2C3E50", highlightthickness=0)
        self.hud_canvas.pack(pady=10)
        
        self.lbl_radar = ctk.CTkLabel(self.left_panel, text="RELATIVE POSITION (X, Y)", font=ctk.CTkFont(size=14, weight="bold"))
        self.lbl_radar.pack(pady=(20,0))
        
        self.radar_canvas = tk.Canvas(self.left_panel, width=300, height=200, bg="#1a1a1a", highlightthickness=0)
        self.radar_canvas.pack(pady=10)
        self.drone_dot = self.radar_canvas.create_oval(145, 95, 155, 105, fill="#00FF00")

        # ========================================
        # RIGHT PANEL (CONTROLS)
        # ========================================
        self.right_panel = ctk.CTkFrame(self)
        self.right_panel.grid(row=1, column=1, padx=20, pady=20, sticky="nsew")
        
        self.lbl_cmd = ctk.CTkLabel(self.right_panel, text="AUTONOMOUS COMMANDS", font=ctk.CTkFont(size=14, weight="bold"))
        self.lbl_cmd.pack(pady=(10,10))
        
        self.btn_circle = ctk.CTkButton(self.right_panel, text="START CIRCLE (円)", fg_color="#E67E22", hover_color="#D35400", command=lambda: self.send_ble_command("circle"))
        self.btn_circle.pack(pady=5, padx=20, fill="x")
        
        self.btn_fig8 = ctk.CTkButton(self.right_panel, text="START FIGURE-8 (8の字)", fg_color="#8E44AD", hover_color="#732D91", command=lambda: self.send_ble_command("figure8"))
        self.btn_fig8.pack(pady=5, padx=20, fill="x")

        self.btn_abort = ctk.CTkButton(self.right_panel, text="ABORT (AltHold)", fg_color="#C0392B", hover_color="#922B21", command=lambda: self.send_ble_command("abort"))
        self.btn_abort.pack(pady=15, padx=20, fill="x")
        
        self.lbl_term = ctk.CTkLabel(self.right_panel, text="MANUAL COMMAND", font=ctk.CTkFont(size=14, weight="bold"))
        self.lbl_term.pack(pady=(20,5))
        
        self.cmd_entry = ctk.CTkEntry(self.right_panel, placeholder_text="Command string...")
        self.cmd_entry.pack(pady=5, padx=20, fill="x")
        
        self.btn_send = ctk.CTkButton(self.right_panel, text="SEND", command=self.send_manual_command)
        self.btn_send.pack(pady=5, padx=20, fill="x")
        
        self.log_box = ctk.CTkTextbox(self.right_panel, height=80)
        self.log_box.pack(pady=10, padx=20, fill="both", expand=True)
        self.log_msg("GCS Initialized. Press Connect BLE.")
        
        # Initial draw
        self.draw_hud()
        self.update_radar()

    def log_msg(self, msg):
        self.log_box.insert("end", f"> {msg}\n")
        self.log_box.see("end")

    # --- Drawing ---
    def draw_hud(self):
        self.hud_canvas.delete("all")
        cx, cy = 150, 100
        r = 200
        angle_rad = self.roll
        pitch_offset = self.pitch * 57.2958 * 2.0 
        
        dx = r * math.cos(angle_rad)
        dy = r * math.sin(angle_rad)
        
        x1, y1 = cx - dx, cy + dy + pitch_offset
        x2, y2 = cx + dx, cy - dy + pitch_offset
        
        self.hud_canvas.create_polygon(x1, y1, x2, y2, cx+r, cy+r, cx-r, cy+r, fill="#8B4513") 
        self.hud_canvas.create_line(x1, y1, x2, y2, fill="#FFFFFF", width=2)
        self.hud_canvas.create_line(cx-40, cy, cx+40, cy, fill="#F1C40F", width=3)
        self.hud_canvas.create_line(cx, cy, cx, cy-10, fill="#F1C40F", width=3)

    def update_radar(self):
        self.radar_canvas.delete("grid")
        self.radar_canvas.create_line(150, 0, 150, 200, fill="#333333", tags="grid")
        self.radar_canvas.create_line(0, 100, 300, 100, fill="#333333", tags="grid")
        
        cx, cy = 150, 100
        scale = 30 # 1m = 30px
        
        plot_x = cx + (self.pos_y * scale)
        plot_y = cy - (self.pos_x * scale)
        
        self.radar_canvas.coords(self.drone_dot, plot_x-5, plot_y-5, plot_x+5, plot_y+5)
        self.radar_canvas.tag_raise(self.drone_dot)

    def get_battery_percentage(self, voltage):
        v_max = 8.4
        v_min = 7.4
        if voltage >= v_max: return 100
        elif voltage <= v_min: return 0
        else: return int(((voltage - v_min) / (v_max - v_min)) * 100)

    def update_ui_elements(self):
        percent = self.get_battery_percentage(self.battery_v)
        color = "#00FF00"
        if percent <= 30: color = "#FF0000"
        elif percent <= 60: color = "#FFFF00"
            
        self.lbl_battery.configure(text=f"BATTERY: {self.battery_v:.2f} V ({percent}%)", text_color=color)
        self.draw_hud()
        self.update_radar()

    # --- BLE Logic ---
    def toggle_ble_connection(self):
        if self.is_connected:
            self.log_msg("Disconnecting...")
            asyncio.run_coroutine_threadsafe(self.ble_disconnect_async(), self.ble_loop)
        else:
            self.log_msg(f"Scanning for {DEVICE_NAME}...")
            self.btn_connect.configure(text="SCANNING...", state="disabled")
            self.ble_thread = threading.Thread(target=self.start_ble_loop, daemon=True)
            self.ble_thread.start()

    def start_ble_loop(self):
        asyncio.set_event_loop(self.ble_loop)
        self.ble_loop.run_until_complete(self.ble_connect_async())

    async def ble_connect_async(self):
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
        self.lbl_status.configure(text="● BLE CONNECTED", text_color="#00FF00")
        self.log_msg("Connected to XIAO!")

    def on_disconnected_ui(self):
        self.btn_connect.configure(text="CONNECT BLE", state="normal", fg_color="#2980B9")
        self.lbl_status.configure(text="DISCONNECTED", text_color="#FF0000")

    def ble_rx_handler(self, sender, data):
        try:
            msg = data.decode('utf-8').strip()
            parts = msg.split(',')
            if len(parts) >= 8:
                self.roll = float(parts[1])
                self.pitch = float(parts[2])
                self.yaw = float(parts[3])
                self.pos_x = float(parts[4])
                self.pos_y = float(parts[5])
                self.battery_v = float(parts[6])
                self.drone_state = int(parts[7])
                self.after(0, self.update_ui_elements)
        except Exception as e:
            pass

    def send_ble_command(self, cmd_str):
        if not self.is_connected or not self.ble_client:
            self.log_msg("Cannot send, BLE not connected.")
            return
        self.log_msg(f"Sent: {cmd_str}")
        asyncio.run_coroutine_threadsafe(
            self.ble_client.write_gatt_char(UART_RX_CHAR_UUID, cmd_str.encode('utf-8')),
            self.ble_loop
        )

    def send_manual_command(self):
        cmd = self.cmd_entry.get()
        if cmd:
            self.send_ble_command(cmd)
            self.cmd_entry.delete(0, tk.END)


if __name__ == "__main__":
    app = ModernDroneGCS()
    app.mainloop()
