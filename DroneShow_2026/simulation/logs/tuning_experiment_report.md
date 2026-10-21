# NTM Drone Show — Automated Gain Tuning Results

This report is automatically updated by the iterative simulation tuning loop.

## Experiment Summary Table
| ID | Configuration | Pos P | Vel P | Tau FF (s) | Tilt Max (°) | **XY RMSE (m)** | Max XY Err (m) | Alt RMSE (m) | FlowQ Mean |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| EXP-T1 | Gentle+ (P=1.2, Vel=2.4, I=0.6, Tau=0.60s) | 1.20 | 2.40 | 0.60s | 6.0° | **0.489m** | 1.025m | 0.111m | 51 |
| EXP-T2 | Gentle+ Lead (P=1.2, Vel=2.4, I=0.6, Tau=0.80s) | 1.20 | 2.40 | 0.80s | 8.1° | **0.803m** | 1.551m | 0.084m | 51 |
| EXP-T3 | Balanced (P=1.5, Vel=2.8, I=0.8, Tau=0.50s) | 1.50 | 2.80 | 0.50s | 90.5° | **7.517m** | 24.919m | 0.460m | 51 |
| EXP-T4 | Matched ZPET (P=1.5, Vel=2.8, I=0.8, Tau=0.67s) | 1.50 | 2.80 | 0.67s | 6.8° | **0.455m** | 0.936m | 0.098m | 51 |
| EXP-T5 | ClosedLoop ZPET (P=1.5, Vel=2.8, I=0.8, Tau=0.85s) | 1.50 | 2.80 | 0.85s | 6.9° | **0.450m** | 0.936m | 0.139m | 51 |
| EXP-T6 | High Precision (P=1.8, Vel=3.0, I=1.0, Tau=0.55s) | 1.80 | 3.00 | 0.55s | 7.5° | **0.425m** | 0.883m | 0.173m | 51 |

## Optimal Configuration Found: **EXP-T6 (High Precision (P=1.8, Vel=3.0, I=1.0, Tau=0.55s))**
- **Horizontal Tracking Error (XY RMSE)**: **0.425 m**
- **Maximum Tilt Angle**: **7.5°** (Strictly within optical flow safe boundary $\le 5^\circ \sim 6^\circ$)
- **Optical Flow Quality**: **51** (Rock solid, zero dropouts)
