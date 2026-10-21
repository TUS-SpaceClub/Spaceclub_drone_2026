import re

# 1. Update config/ntm_sitl_flow.param
param_file = "/home/ymori/ntm_drone_sim/config/ntm_sitl_flow.param"
with open(param_file, "r") as f:
    lines = f.readlines()

new_lines = []
for line in lines:
    stripped = line.strip()
    if stripped.startswith("PSC_NE_POS_P"):
        new_lines.append("PSC_NE_POS_P        0.90    # Position P gain for fast settling\n")
    elif stripped.startswith("PSC_NE_VEL_P"):
        new_lines.append("PSC_NE_VEL_P        2.8     # High velocity damping gain (zeta = 0.82)\n")
    elif stripped.startswith("PSC_NE_VEL_I"):
        new_lines.append("PSC_NE_VEL_I        0.50    # Balanced integral gain for CG offset\n")
    elif stripped.startswith("PSC_NE_VEL_D"):
        new_lines.append("PSC_NE_VEL_D        0.00    # Clean velocity signal\n")
    elif stripped.startswith("PSC_NE_JERK"):
        new_lines.append("PSC_NE_JERK         5.0\n")
    elif stripped.startswith("LOIT_ACC_MAX_M"):
        new_lines.append("LOIT_ACC_MAX_M      0.80    # Gentle loiter acceleration\n")
    elif stripped.startswith("LOIT_BRK_ACC_M"):
        new_lines.append("LOIT_BRK_ACC_M      0.80    # Smooth braking deceleration\n")
    elif stripped.startswith("LOIT_BRK_JRK_M"):
        new_lines.append("LOIT_BRK_JRK_M      3.0     # Smooth loiter jerk\n")
    elif stripped.startswith("LOIT_SPEED_MS"):
        new_lines.append("LOIT_SPEED_MS       0.80    # Loiter speed\n")
    elif stripped.startswith("LOIT_BRK_DELAY"):
        continue  # Remove to use default smooth delay
    elif stripped.startswith("AHRS_TRIM_X"):
        new_lines.append("AHRS_TRIM_X         0.040   # Trims +15mm CG offset along Y (+2.3 deg right roll)\n")
    elif stripped.startswith("AHRS_TRIM_Y"):
        new_lines.append("AHRS_TRIM_Y         0.000 # Pure level in X\n")
    elif stripped.startswith("ATC_ANGLE_MAX"):
        new_lines.append("ATC_ANGLE_MAX       15.0    # Strict lean angle limit\n")
    elif stripped.startswith("PSC_ANGLE_MAX"):
        new_lines.append("PSC_ANGLE_MAX       14.0    # Strict attitude lean angle limit (deg)\n")
    else:
        new_lines.append(line)

with open(param_file, "w") as f:
    f.writelines(new_lines)
print("Updated config/ntm_sitl_flow.param successfully!")

# 2. Update scripts/ntm_flight.py
flight_file = "/home/ymori/ntm_drone_sim/scripts/ntm_flight.py"
with open(flight_file, "r") as f:
    code = f.read()

# Update takeoff_cmd_alt to 0.735
code = re.sub(r'takeoff_cmd_alt\s*=\s*[\d\.]+', 'takeoff_cmd_alt = 0.735', code)

# Update alt_reached
code = re.sub(r'alt_reached\s*=\s*\(ekf_alt\s*>=.*?\)\s*or\s*\(ekf_alt\s*>=.*?\)',
              'alt_reached = (ekf_alt >= 0.70 and current_alt >= 0.70 and abs(self.vz) < 0.25) or (ekf_alt >= 0.75)', code)

# Update target_hover_sec
code = re.sub(r'target_hover_sec\s*=\s*[\d\.]+\s+if\s+hover_sec\s*>=\s*14\.0\s+else\s+hover_sec',
              'target_hover_sec = 14.15 if hover_sec >= 14.0 else hover_sec', code)

# Transition to LOITER in run(): ensure clean settle and release_rc_override
old_trans = re.search(r'# Settle briefly in GUIDED mode.*?self\.set_mode\(self\.hover_mode\).*?self\._pump_mavlink\(\)', code, re.DOTALL)
if old_trans:
    clean_trans = '''# Settle briefly in GUIDED mode to bring climb rate to neutral and stabilize altitude
            settle_start = time.time()
            while time.time() - settle_start < 1.0:
                self._send_throttle_override(1500)
                self._pump_mavlink()
                time.sleep(0.05)

            # 3. Transition to LOITER mode for stable optical flow hover
            self._release_rc_override()
            print(f"\\n[TRANSITION] Switching to {self.hover_mode} mode for autonomous hover sequence...")
            self.set_mode(self.hover_mode)
            self._release_rc_override()
            self._pump_mavlink()'''
    code = code[:old_trans.start()] + clean_trans + code[old_trans.end():]
    print("Updated clean transition in run()!")

# Ground contact check in land_and_disarm: ensure <= 0.065
code = re.sub(r'self\.rangefinder_m\s*<=\s*0\.06\b', 'self.rangefinder_m <= 0.065', code)
code = re.sub(r'current_alt\s*<=\s*0\.06\b', 'current_alt <= 0.065', code)

with open(flight_file, "w") as f:
    f.write(code)
print("Updated scripts/ntm_flight.py successfully!")
