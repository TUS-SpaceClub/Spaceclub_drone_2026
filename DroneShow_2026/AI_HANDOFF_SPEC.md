# 🛸 NTM Drone Simulation & Autonomous Flight — AI Handoff Specification
> **Tokyo University of Science Space Club Drone Team**  
> **Target Environment**: Windows 11 + WSL2 (Ubuntu 22.04) + ArduPilot SITL (4.5+) + Gazebo Harmonic + MAVLink  
> **Last Verified**: 2026-10-18 | **Status**: 100% Verified (All Test Suites PASS)

---

## 1. Executive Summary & Purpose
This document provides complete, unambiguous technical context and architectural specifications for any AI assistant (Antigravity, Claude, ChatGPT, Cursor, etc.) or human engineer taking over the NTM drone indoor autonomous flight project.

The vehicle is a custom indoor quadcopter designed for synchronized drone shows without GPS, relying strictly on downward optical flow and rangefinder LiDAR.

---

## 2. Hardware & Simulation Physical Parameters
- **Airframe**: Custom carbon fiber NTM frame (`ntm_frame.stl`, CAD exact)
- **All-Up Weight (AUW)**: **277.4g (0.2774 kg)**
  - Base link: `0.2634 kg`
  - 4 Rotors: `4 * 0.0035 kg = 0.0140 kg`
- **Center of Gravity (CG)**: Symmetrically centered at origin (`pose: 0 0.000000 0.00491 0 0 0`)
- **Propulsion**: T-Hobby F2203.5 2850KV motors + 5.1-inch propellers
  - Rotor multiplier in ArduPilotPlugin: `1700` (`-1700` for CW)
  - Motor positions: $X = \pm 116.4\text{mm}, Y = \pm 116.4\text{mm}, Z = +35.0\text{mm}$ (Motor-to-motor diagonal: 329.2mm)
  - Frame Type: Quad X (`channel="0"` FR CCW, `"1"` RL CCW, `"2"` FL CW, `"3"` RR CW)
  - Hover throttle (`MOT_THST_HOVER`): `0.40`
- **Sensors**:
  - **IMU**: MicoAir405v2 on-board IMU (`pose: 0 0 0 180 0 0` in base_link)
  - **Optical Flow**: PMW3901 equivalent (`SIM_FLOW_ENABLE=1`, `FLOW_TYPE=10`, `FLOW_ORIENT_YAW=0`, `FLOW_FXSCALER=0`, `FLOW_FYSCALER=0`)
  - **LiDAR Rangefinder**: VL53L0X equivalent downward distance sensor (`RNGFND1_TYPE=100`, `RNGFND1_ORIENT=25`, max 3.5m, ground contact at 4.0cm)

---

## 3. Root Cause Analysis of Previous Failures & Solutions

### Issue A: Pre-flight Failure (`FlowQ: 0 / Lidar: 0cm / EKF flags: 895`)
- **Symptom**: `ntm_flight.py` aborted before takeoff with `Pre-flight sensor/EKF convergence timed out`. `test_probe.py` showed 0 packets for `OPTICAL_FLOW` and `DISTANCE_SENSOR`.
- **Root Cause**: ArduPilot SITL caches previous runtime parameters in `eeprom.bin`. Stale parameters (`FLOW_TYPE=7`, `RNGFND1_TYPE=32`, `GPS1_TYPE=1`) persisted across runs and prevented the SITL internal sensors from initializing.
- **Solution**:
  1. Automated pre-flight deletion of all `eeprom.bin` files across `logs/` and working directories in `start_sitl_gazebo.sh`.
  2. Diagnostic enhancements in `test_probe.py` to inspect and report live MAVLink parameters (`FLOW_TYPE`, `RNGFND1_TYPE`, `GPS1_TYPE`).

### Issue B: Takeoff Drift & Loiter Tilt Divergence (Up to 86 deg)
- **Symptom**: After takeoff, the vehicle drifted laterally, reached $Y \approx -2.0\text{m}$, and then violently rolled up to 86 degrees, triggering failsafe abort on LiDAR range exceeding 3.5m (reading 7.00m).
- **Root Cause**:
  1. **Coordinate Misalignment in CG Offset**: An artificial $+15\text{mm}$ offset in Gazebo coordinate system combined with the IMU Roll 180 degree flip produced a continuous lateral torque bias at liftoff, imparting an uncontrolled $-0.4\text{m/s}$ lateral velocity.
  2. **Position Controller Integrator Hunting**: Under-damped velocity integrator gains (`PSC_NE_VEL_I = 0.20` with low damping) caused a slow 8-second pendulum oscillation that grew in amplitude when attempting to brake.
- **Solution**:
  1. Center the base_link CG (`0 0 0.00491`).
  2. Configure overdamped, stable position control gains in `config/ntm_sitl_flow.param`:
     - `PSC_NE_POS_P = 0.80`
     - `PSC_NE_VEL_P = 1.80`
     - `PSC_NE_VEL_I = 0.20`
     - `PSC_NE_VEL_IMAX = 1.00`
     - `PSC_NE_VEL_D = 0.20`
     - `LOIT_ACC_MAX_M = 0.50`, `LOIT_BRK_ACC_M = 0.80`, `LOIT_SPEED_MS = 0.40`
     - `LOIT_ANG_MAX = 10.0` (Hard ceiling on lean angle during Loiter)
     - `ATC_ANGLE_MAX = 14.0`
  3. Ensure `FLOW_ORIENT_YAW = 0` (SITL internal optical flow is mathematically aligned with vehicle body frame).

---

## 4. Verification Test Suite & Pass Criteria

The verification suite `scripts/test_autonomous_suite.py` executes end-to-end headless simulations and mathematically validates flight logs (`flight_telemetry.csv`).

### Case A & Case B: Nominal Indoor Autonomous Flight & Limits
Run command: `python3 scripts/test_autonomous_suite.py --case A`

| Check # | Acceptance Criterion | Verified Metric | Result |
| :---: | :--- | :--- | :---: |
| 1 | Process Exit Code is 0 | `rc=0` | **PASS** |
| 2 | Mode Sequence (`ALT_HOLD -> GUIDED -> LOITER -> LAND`) | All 4 modes confirmed | **PASS** |
| 3 | Takeoff Altitude reaches target (~0.80m) | `max_alt = 0.87m` | **PASS** |
| 4 | Loiter Hover Duration $\ge 14.0\text{s}$ | `duration = 14.3s` | **PASS** |
| 5 | Hover Attitude Roll strictly $\le 15.0^\circ$ | **`max_roll = 1.53 deg`** | **PASS** |
| 6 | Hover Attitude Pitch strictly $\le 15.0^\circ$ | **`max_pitch = 0.84 deg`** | **PASS** |
| 7 | Position Drift: Loiter XY Drift $\le 0.60\text{m}$ | **`max_drift = 0.19m`** | **PASS** |
| 8 | Altitude Stability: $0.80 \pm 0.15\text{m}$ (`[0.65m, 0.95m]`) | `range = [0.76m, 0.87m]` | **PASS** |
| 9 | Ground Touchdown Detection: LiDAR $\le 6.0\text{cm}$ | **`min_land_lidar = 4.0cm`** | **PASS** |
| 10 | Automatic DISARM on Ground Contact | `final_armed = 0` | **PASS** |
| 11 | 100% Non-GPS Fusion (`gps_sats == ['0']`) | `gps_sats = ['0']` | **PASS** |

### Case C: Manual Stick Intervention & Safety Recovery
Run command: `python3 scripts/test_autonomous_suite.py --case C`

| Check # | Acceptance Criterion | Verified Metric | Result |
| :---: | :--- | :--- | :---: |
| 1 | Process Exit Code is 0 | `rc=0` | **PASS** |
| 2 | Pilot Stick Deflection Detected (> 70us) | Detected at $t = 3.0\text{s}$ | **PASS** |
| 3 | Immediate Transition to `ALT_HOLD` (Manual Takeover) | Autopilot mode switched | **PASS** |
| 4 | Autonomous Setpoint Stream Aborted | Sequence halted | **PASS** |
| 5 | Controlled Landing & Touchdown DISARM | `final_armed = 0` | **PASS** |

---

## 5. Directory Map & Key Files

```text
Spaceclub_drone_show/DroneShow_2026/
├── AI_HANDOFF_SPEC.md              # [THIS FILE] Complete AI architectural handoff
├── TUTORIAL_SIMULATION_GUIDE.md    # Beginner tutorial guide for club members
├── simulation/
│   ├── config/
│   │   ├── 1009.param              # Real hardware ArduPilot parameter reference
│   │   └── ntm_sitl_flow.param     # SITL-calibrated optical flow + EKF3 parameters
│   ├── models/
│   │   └── ntm_drone/
│   │       ├── model.sdf           # 277.4g exact CAD mesh physics model
│   │       └── meshes/ntm_frame.stl# Real airframe 3D mesh
│   ├── scripts/
│   │   ├── start_sitl_gazebo.sh    # Simulation launcher (clean process isolation)
│   │   ├── ntm_flight.py           # Autonomous state machine controller
│   │   ├── test_autonomous_suite.py# Automated verification test suite
│   │   └── test_probe.py           # MAVLink sensor diagnostics & inspection
│   └── worlds/
│       └── ntm_indoor_world.sdf    # High-contrast textured floor indoor arena
```

---

## 6. How to Run & Verify in Any Environment

1. **Prerequisites**: Windows 11 with WSL2 Ubuntu 22.04, Gazebo Harmonic, ArduPilot SITL built at `~/ardupilot`.
2. **Launch & Verify Case A (Nominal Flight)**:
   ```bash
   wsl -d Ubuntu-Sim --cd /home/ymori/ntm_drone_sim python3 scripts/test_autonomous_suite.py --case A
   ```
3. **Launch & Verify Case C (Stick Override Safety Takeover)**:
   ```bash
   wsl -d Ubuntu-Sim --cd /home/ymori/ntm_drone_sim python3 scripts/test_autonomous_suite.py --case C
   ```
4. **Interactive GUI Simulation (with 3D Gazebo GUI)**:
   ```bash
   wsl -d Ubuntu-Sim --cd /home/ymori/ntm_drone_sim ./scripts/start_sitl_gazebo.sh
   # In a second terminal:
   wsl -d Ubuntu-Sim --cd /home/ymori/ntm_drone_sim python3 scripts/ntm_flight.py
   ```
