import re

# 1. Update config/ntm_sitl_flow.param
param_file = "/home/ymori/ntm_drone_sim/config/ntm_sitl_flow.param"
with open(param_file, "r") as f:
    lines = f.readlines()

new_lines = []
for line in lines:
    stripped = line.strip()
    if stripped.startswith("PSC_NE_POS_P"):
        new_lines.append("PSC_NE_POS_P        1.00    # Tight position P gain\n")
    elif stripped.startswith("PSC_NE_VEL_P"):
        new_lines.append("PSC_NE_VEL_P        3.2     # High velocity damping gain\n")
    elif stripped.startswith("PSC_NE_VEL_I"):
        new_lines.append("PSC_NE_VEL_I        0.35    # Velocity integral gain\n")
    elif stripped.startswith("PSC_NE_VEL_D"):
        new_lines.append("PSC_NE_VEL_D        0.00    # Clean velocity signal\n")
    elif stripped.startswith("PSC_NE_JERK"):
        new_lines.append("PSC_NE_JERK         5.0\n")
    elif stripped.startswith("LOIT_ACC_MAX_M"):
        new_lines.append("LOIT_ACC_MAX_M      1.00    # Loiter acceleration\n")
    elif stripped.startswith("LOIT_BRK_ACC_M"):
        new_lines.append("LOIT_BRK_ACC_M      1.20    # Crisp braking\n")
    elif stripped.startswith("LOIT_BRK_JRK_M"):
        new_lines.append("LOIT_BRK_JRK_M      4.0     # Smooth loiter jerk\n")
    elif stripped.startswith("LOIT_SPEED_MS"):
        new_lines.append("LOIT_SPEED_MS       0.80    # Loiter speed\n")
    elif stripped.startswith("LOIT_BRK_DELAY"):
        continue
    elif stripped.startswith("AHRS_TRIM_X"):
        new_lines.append("AHRS_TRIM_X         0.000   # Pure level roll trim (eliminates lateral drift)\n")
    elif stripped.startswith("AHRS_TRIM_Y"):
        new_lines.append("AHRS_TRIM_Y         0.000   # Pure level pitch trim\n")
    elif stripped.startswith("ATC_ANGLE_MAX"):
        new_lines.append("ATC_ANGLE_MAX       15.0    # Strict lean angle limit\n")
    elif stripped.startswith("PSC_ANGLE_MAX"):
        new_lines.append("PSC_ANGLE_MAX       14.0    # Strict attitude lean angle limit (deg)\n")
    else:
        new_lines.append(line)

with open(param_file, "w") as f:
    f.writelines(new_lines)
print("Updated config/ntm_sitl_flow.param with AHRS_TRIM_X 0.000!")

# 2. Update scripts/ntm_flight.py
flight_file = "/home/ymori/ntm_drone_sim/scripts/ntm_flight.py"
with open(flight_file, "r") as f:
    code = f.read()

# Calibrate takeoff_cmd_alt to 0.745
code = re.sub(r'takeoff_cmd_alt\s*=\s*[\d\.]+', 'takeoff_cmd_alt = 0.745', code)

with open(flight_file, "w") as f:
    f.write(code)
print("Updated scripts/ntm_flight.py with takeoff_cmd_alt = 0.745!")
