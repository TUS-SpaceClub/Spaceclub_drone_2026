# Spaceclub_drone_2026

Autonomous indoor UAV flight-control software, Python/Web Ground Control Station (GCS), and Gazebo SITL verification scripts developed for the Tokyo University of Science Space Club indoor drone show (Ridaisai 2026).

Project overview page: https://tus-spaceclub.github.io/spaceclub_homepage/ridaisai.html

## Overview

The system executes pre-programmed indoor trajectories on custom 277 g quadrotors without GPS or external motion capture, combining:

- **Flight controller:** ArduCopter (MicoAir405v2) with downward optical flow and LiDAR (MATEKSYS 3901-L0X)
- **Companion MCU:** Seeed XIAO nRF52840 running a supervisory state machine over MAVLink2 (UART, 115200 bps) and BLE / ESB wireless telemetry
- **Ground Control Station:** Python desktop GCS and web-based telemetry viewer with CSV flight logging
- **Simulation:** ArduPilot SITL + Gazebo Harmonic indoor test world and automated regression checks

## My Contributions

This is a student team repository (7-member project). My main contributions are:

- Supervisory flight-control firmware on Seeed XIAO nRF52840 (MAVLink2 interface, switch-triggered takeoff/landing, failsafe handling, and maneuver sequencing)
- Wireless telemetry design (BLE / ESB) and Python GCS / Web GCS for real-time monitoring and CSV logging
- Flight-log analysis and iterative control tuning (switching circular trajectories from pure position tracking to forward-speed / yaw-rate feedforward with tilt-thrust compensation)
- Gazebo SITL test setup for pre-flight validation

## Example Physical Flight Log

Logged on hardware (`DroneShow_2026/gcs/flight_logs/droneshow_log_20261111_135903.csv`) during an `ATT_CIRCLE` maneuver (9.8 s duration, 361.7 deg integrated yaw, 16.1 cm optical-flow closure drift, 0.65 ± 0.02 m LiDAR altitude):

![Circular Flight Log](DroneShow_2026/docs/circular_flight_log_20261111.png)

## Notes and Limitations

- **Optical-flow drift:** Position estimates drift noticeably over low-texture indoor floors. Because closed-loop position tracking accumulated error during curved maneuvers, we adopted attitude-pitch feedforward with yaw-rate integration for circular trajectories.
- **Safety overrides:** All autonomous sequences monitor RC pilot stick input and drop immediately to manual control if stick deviation exceeds the override threshold.
- **Repository layout:** Active Ridaisai 2026 code lives under `DroneShow_2026/`. The `.ino` and `.py` files at the repository root and in `HikoRobo_2026_Archive/` are earlier prototypes kept for reference.

## Directory Structure

- `DroneShow_2026/arduino/` — Seeed XIAO nRF52840 sketches (`XIAO_DroneShow_ESB`, `XIAO_DroneShow_ESB_Dual`, `XIAO_Step1_Move_Test`, `XIAO_Takeoff_Landing_Test`)
- `DroneShow_2026/gcs/` — Python GCS (`drone_show_gcs.py`, `drone_gcs_ble.py`), Web GCS (`drone_show_web_gcs.py`), telemetry protocol, and recorded CSV flight logs
- `DroneShow_2026/simulation/` — Gazebo Harmonic world, SDF drone models, ArduPilot SITL parameters, and test scripts
- `DroneShow_2026/parameter/` — ArduCopter parameter files validated on hardware

## Running the GCS

```bash
cd DroneShow_2026/gcs
pip install -r requirements.txt
python drone_show_gcs.py
```

For firmware builds in Arduino IDE: install the `Seeed nRF52` board package and `ArduinoBLE`, select `Seeed XIAO nRF52840`, and compile the target sketch under `DroneShow_2026/arduino/`.
