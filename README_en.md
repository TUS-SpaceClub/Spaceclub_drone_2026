# Spaceclub Drone 2026

🌐 [日本語](README.md) | **English**

Onboard flight control firmware, ground control station (GCS), and flight log analysis developed by the **Tokyo University of Science (TUS) Space Club — Drone Team (2026)**.

## Repository Structure

| Path | Description |
| :--- | :--- |
| [`DroneShow_2026/`](DroneShow_2026/README_en.md) | **2026 Rikodai Festival Autonomous Indoor Drone Show** |
| [`HikoRobo_2026_Archive/`](HikoRobo_2026_Archive/README_en.md) | **HikoRobo Archive** (mission/spotter HTML page, early BLE/MAVLink code, parameters) |
| `prototypes/` | Early prototypes & report (`Spaceclub_drone_show.ino`, `XIAO_MAVLink_Bluetooth.ino`, `drone_gcs_ble.py`, `plot_trajectory.py`, `NTM_System_Description_report.html`, `src/`) |

> For full architecture details, setup instructions, and festival flight results, see [**`DroneShow_2026/README_en.md`**](DroneShow_2026/README_en.md) ([日本語版はこちら](DroneShow_2026/README.md)).  
> 🎥 **Live Demo Video (YouTube)**: [Indoor Custom Autonomous Drone Show | Rikodai Festival 2026 — TUS Space Club](https://youtu.be/7yyFw58-vdY)

---

## Common Setup (`Seeed XIAO nRF52840` / Arduino IDE)

### 1. Arduino IDE Setup
1. **Add Board Manager URL**: In *File > Preferences > Additional Boards Manager URLs*, add:
   ```text
   https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
   ```
2. **Install Board Package**: Open *Boards Manager* and install **Seeed nRF52**.
3. **Install Libraries**: **If you use BLE, install `ArduinoBLE` from Library Manager.** (Also install `Adafruit NeoPixel` if using LED show effects.)

### 2. Hardware Wiring (UART Connection to Flight Controller)
- **XIAO D7 (RX)** ⇔ Flight Controller UART **TX**
- **XIAO D6 (TX)** ⇔ Flight Controller UART **RX**
- **GND** ⇔ **GND**

In Mission Planner (or similar GCS), set the connected Flight Controller serial port parameters as follows (example from `1014_2_success.param`):
- `SERIAL2_PROTOCOL = 2` (MAVLink2)
- `SERIAL2_BAUD = 115` (115200 bps)

> **Arduino IDE Note**:  
> If multiple `.ino` files are in the same folder, Arduino IDE fails to compile. Put only the single `.ino` sketch you want to build inside its own folder.
