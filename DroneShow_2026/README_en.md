# Spaceclub Drone Show 2026

🌐 [日本語](README.md) | **English**

**Self-Contained Indoor Autonomous Drone Show System (No GPS Required)**

Onboard flight control firmware, Python ground control station (GCS), and flight log analysis developed by the **Tokyo University of Science (TUS) Space Club** for the 2026 Rikodai Festival.

🎥 **Demo Video**: [**Indoor Custom Autonomous Drone Show | Rikodai Festival 2026 — TUS Space Club**](https://youtu.be/7yyFw58-vdY)

![System Architecture](docs/system_connection_simple_en.png)

---

## 1. Background

Outdoor drone shows rely on GPS, but indoor university classrooms have no GPS reception.  
In this project, we developed the following:

1. **Indoor Autonomous Flight**: Uses a `MATEKSYS 3901-L0X` sensor module (optical flow `PMW3901` + ToF LiDAR `VL53L0X`) with `ArduPilot` and a `Seeed XIAO nRF52840 Sense` to fly autonomously indoors.
2. **Music-Matched LED Effects**: Drives 16 onboard `WS2812B` RGB LEDs in time with music.
3. **Live 3D Stream for Audience**: Lets visitors watch the drone's live 3D trajectory on their own smartphones.

---

## 2. System Configuration

| Category | Components | Role |
| :--- | :--- | :--- |
| **Onboard** | `Seeed XIAO nRF52840 Sense`, `ArduPilot (MicoAir405v2)`, `MATEKSYS 3901-L0X` (`PMW3901` + `VL53L0X`), `WS2812B` (16 LEDs) | Autonomous flight control (C++/Arduino), `LOITER / ALT_HOLD / LAND` modes, LED effects |
| **Radio & GCS** | `2.4 GHz ESB Radio`, `Python` (`aiohttp` + `WebSocket`), `HTML5` 3D monitor, CSV log | Command link & `10 Hz` telemetry, 3D trajectory display, flight log recording |
| **Audience Stream** | `Cloudflare Tunnel`, `Cloudflare Workers`, View-Only 3D page | Exposes the GCS over HTTPS and redirects a fixed QR code to the current URL |
| **Safety** | `CH6 Manual Override`, `FlowQual Monitoring`, `XIAO 1.45–1.75 m Boundary Pull-Back` | Manual RC takeover, low-light handling, Day-2 field-added boundary pull-back (final 3 flights) |

---

## 3. Directory Structure

```text
DroneShow_2026/
├── arduino/      # Onboard firmware (XIAO nRF52840)
├── gcs/          # Python GCS (drone_show_web_gcs.py), 3D UI, flight logs
├── parameter/    # ArduPilot parameter settings
└── docs/         # Diagrams and documentation
```

---

## 4. Setup & Run

### Requirements
- Python 3.10+
- Dependencies listed in `gcs/requirements.txt`

### Install
```bash
cd DroneShow_2026/gcs
pip install -r requirements.txt
```

### Run
```bash
python drone_show_web_gcs.py
```

- Open `http://localhost:8080` in your browser to view the GCS UI.
- To build the onboard firmware (`arduino/`), see the Arduino IDE instructions in the root [`README_en.md`](../README_en.md).

---

## 5. Results (Rikodai Festival 2026)

During the Rikodai Festival (Nov 20–21, 2026, Noda Campus), we ran **13 `FULL_SHOW` flights** (reaching `>= 1.0 m` altitude) with 0 in-flight (`Armed = 1`) FC failsafe events.

- **Demo Video (YouTube)**: [https://youtu.be/7yyFw58-vdY](https://youtu.be/7yyFw58-vdY)
