# Autonomous Indoor Drone Show System (Non-GPS)

> **Tokyo University of Science Space Club — Ridaisai 2026 Indoor Drone Show**  
> Project Showcase: [tus-spaceclub.github.io/spaceclub_homepage/ridaisai.html](https://tus-spaceclub.github.io/spaceclub_homepage/ridaisai.html)

An end-to-end autonomous indoor UAV system designed to operate reliably **without GPS** using optical-flow and LiDAR sensing, supervisory onboard control, a custom Python/Web Ground Control Station (GCS), and Gazebo SITL validation.

---

## Key Flight Results (Physical Hardware)

### 1. Fully Autonomous Takeoff, Loiter Hover & Landing
![Autonomous Flight Verification](DroneShow_2026/complete_autonomous_flight_success.png)

### 2. Forward-Speed & Yaw-Rate Circular Trajectory Control
To overcome optical-flow localization drift during curved trajectories, we adopted **forward-speed and yaw-rate feedforward control** with tilt-thrust compensation instead of relying solely on position tracking:
* **Closure drift:** 16.3 cm over a full 360° circle
* **Yaw accuracy:** 361.7° (error +1.7°)
* **Altitude stability:** 0.65 m ± 5.0 cm (LiDAR-regulated)

![Circular Trajectory Experiment](DroneShow_2026/gcs/flight_logs/latest_experiment_analysis_135903.png)

---

## System Architecture

```text
[ Python / Web GCS ]  <-- BLE / ESB Telemetry & Commands -->  [ Seeed XIAO nRF52840 ]
   - Real-time trajectory & radar UI                            - Supervisory state machine
   - CSV flight logging & analysis                              - 121s synchronized show logic
   - Mobile spectator viewer (Web)                              - MAVLink2 over UART (115200 bps)
                                                                         |
                                                                         v
                                                              [ ArduPilot FC (MicoAir405v2) ]
                                                                - Optical Flow + LiDAR (3901-L0X)
                                                                - EKF2/3 indoor state estimation
```

---

## Repository Structure

* **`DroneShow_2026/arduino/`** — Embedded C/C++ firmware for **Seeed XIAO nRF52840** (`XIAO_DroneShow_ESB`, `XIAO_DroneShow_ESB_Dual`, `XIAO_Step1_Move_Test`, `XIAO_Takeoff_Landing_Test`) communicating with ArduPilot via MAVLink2.
* **`DroneShow_2026/gcs/`** — Custom **Python Ground Control Station** (`drone_show_gcs.py`, `drone_gcs_ble.py`), Web GCS (`drone_show_web_gcs.py`), telemetry protocol, and physical flight logs.
* **`DroneShow_2026/simulation/`** — **Gazebo SITL** indoor world, custom drone SDF/URDF models, ArduPilot parameter files, and automated trajectory/fault-injection verification scripts.
* **`DroneShow_2026/parameter/`** — Validated ArduPilot parameter sets (`1014_2_success.param`).

---

## Quick Start (GCS)

```bash
cd DroneShow_2026/gcs
pip install -r requirements.txt
python drone_show_gcs.py
```

For firmware compilation (Arduino IDE): install the **Seeed nRF52** board package and **ArduinoBLE** library, select **Seeed XIAO nRF52840**, and flash the target `.ino` sketch inside `DroneShow_2026/arduino/`.
