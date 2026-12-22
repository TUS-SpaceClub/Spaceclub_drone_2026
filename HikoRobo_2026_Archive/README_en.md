# HikoRobo 2026 Archive

🌐 [日本語](README.md) | **English**

Code and tools from the **Tokyo University of Science (TUS) Space Club (2026)** for the Indoor Aerial Robot Contest (*HikoRobo*) and BLE communication.

> For the 2026 Rikodai Festival indoor autonomous drone show, see [`../DroneShow_2026/README_en.md`](../DroneShow_2026/README_en.md).

---

## Files & Directories

| File / Directory | Description |
| :--- | :--- |
| `hikoro-mission-editor.html` | HikoRobo mission and spotter check HTML page (opens directly in a browser) |
| `old_gcs.py` | BLE desktop ground station (`customtkinter` + `bleak`, saves CSV logs) |
| `XIAO_MAVLink_Bluetooth.ino` | MAVLink–BLE communication and autonomous control code for `XIAO nRF52840` |
| `Spaceclub_drone_show.ino` | Early autonomous circle test code |
| `ESP32_MAVLink_Bluetooth.ino` | BLE communication test code (`Drone_XIAO_1`) |
| `sketch_sep10a.ino` | Basic hardware test code |
| `ble_bidirectional_test.py` | Bidirectional BLE test script |
| `plot_trajectory.py` | Plots 2D XY flight trajectories from CSV logs |
| `prepare_sketch.py` | Copies `XIAO_MAVLink_Bluetooth.ino` into its own `build/` folder for Arduino IDE |
| `1009.param` | ArduPilot parameter file |
| `src/` | MAVLink v2 library for Arduino |

---

## Notes

- **Building in Arduino IDE**:  
  Multiple `.ino` files share this folder, so opening them directly causes a build error. For `XIAO_MAVLink_Bluetooth.ino`, run `python prepare_sketch.py` and open `build/XIAO_MAVLink_Bluetooth/XIAO_MAVLink_Bluetooth.ino`.
- **Python Libraries**:  
  `old_gcs.py` / `ble_bidirectional_test.py` use `bleak` and `customtkinter`; `plot_trajectory.py` uses `pandas` and `matplotlib`.
