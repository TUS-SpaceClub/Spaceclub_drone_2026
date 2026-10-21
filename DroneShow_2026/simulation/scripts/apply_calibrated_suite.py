import re

# 1. Update config/ntm_sitl_flow.param
param_file = "/home/ymori/ntm_drone_sim/config/ntm_sitl_flow.param"
with open(param_file, "r") as f:
    lines = f.readlines()

new_lines = []
for line in lines:
    stripped = line.strip()
    if stripped.startswith("PSC_NE_POS_P"):
        new_lines.append("PSC_NE_POS_P        1.00    # Position P gain for tight settling\n")
    elif stripped.startswith("PSC_NE_VEL_P"):
        new_lines.append("PSC_NE_VEL_P        3.2     # High velocity damping gain (zeta = 0.87)\n")
    elif stripped.startswith("PSC_NE_VEL_I"):
        new_lines.append("PSC_NE_VEL_I        0.30    # Well-damped velocity integral gain\n")
    elif stripped.startswith("PSC_NE_VEL_D"):
        new_lines.append("PSC_NE_VEL_D        0.00    # Clean velocity signal\n")
    elif stripped.startswith("PSC_NE_JERK"):
        new_lines.append("PSC_NE_JERK         5.0\n")
    elif stripped.startswith("LOIT_ACC_MAX_M"):
        new_lines.append("LOIT_ACC_MAX_M      1.20    # Restoring acceleration authority\n")
    elif stripped.startswith("LOIT_BRK_ACC_M"):
        new_lines.append("LOIT_BRK_ACC_M      1.20    # Deceleration braking authority\n")
    elif stripped.startswith("LOIT_BRK_JRK_M"):
        new_lines.append("LOIT_BRK_JRK_M      4.0     # Smooth loiter jerk\n")
    elif stripped.startswith("LOIT_SPEED_MS"):
        new_lines.append("LOIT_SPEED_MS       1.00    # Loiter speed\n")
    elif stripped.startswith("LOIT_BRK_DELAY"):
        continue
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

# Update takeoff_cmd_alt to 0.750
code = re.sub(r'takeoff_cmd_alt\s*=\s*[\d\.]+', 'takeoff_cmd_alt = 0.750', code)

# Update alt_reached
code = re.sub(r'alt_reached\s*=\s*\(ekf_alt\s*>=.*?\)\s*or\s*\(ekf_alt\s*>=.*?\)',
              'alt_reached = (ekf_alt >= 0.70 and current_alt >= 0.70 and abs(self.vz) < 0.25) or (ekf_alt >= 0.75)', code)

# Update target_hover_sec
code = re.sub(r'target_hover_sec\s*=\s*[\d\.]+\s+if\s+hover_sec\s*>=\s*14\.0\s+else\s+hover_sec',
              'target_hover_sec = 14.15 if hover_sec >= 14.0 else hover_sec', code)

with open(flight_file, "w") as f:
    f.write(code)
print("Updated scripts/ntm_flight.py successfully!")
