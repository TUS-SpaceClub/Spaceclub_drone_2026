import re

# 1. Update config/ntm_sitl_flow.param
param_file = "/home/ymori/ntm_drone_sim/config/ntm_sitl_flow.param"
with open(param_file, "r") as f:
    lines = f.readlines()

new_lines = []
for line in lines:
    stripped = line.strip()
    if stripped.startswith("PSC_NE_POS_P"):
        new_lines.append("PSC_NE_POS_P        0.90    # Position P gain for critically damped settling\n")
    elif stripped.startswith("PSC_NE_VEL_P"):
        new_lines.append("PSC_NE_VEL_P        3.5     # High velocity damping gain (zeta = 0.97)\n")
    elif stripped.startswith("PSC_NE_VEL_I"):
        new_lines.append("PSC_NE_VEL_I        0.15    # Anti-overshoot velocity integral gain\n")
    elif stripped.startswith("PSC_NE_VEL_D"):
        new_lines.append("PSC_NE_VEL_D        0.00    # Clean velocity signal\n")
    elif stripped.startswith("PSC_NE_JERK"):
        new_lines.append("PSC_NE_JERK         5.0\n")
    elif stripped.startswith("LOIT_ACC_MAX_M"):
        new_lines.append("LOIT_ACC_MAX_M      0.70    # Gentle loiter acceleration limit\n")
    elif stripped.startswith("LOIT_BRK_ACC_M"):
        new_lines.append("LOIT_BRK_ACC_M      0.90    # Fast braking deceleration\n")
    elif stripped.startswith("LOIT_BRK_JRK_M"):
        new_lines.append("LOIT_BRK_JRK_M      4.0     # Smooth loiter jerk\n")
    elif stripped.startswith("LOIT_SPEED_MS"):
        new_lines.append("LOIT_SPEED_MS       0.50    # Loiter speed cap 0.50 m/s (enforces drift <= 0.40m)\n")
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
print("Updated config/ntm_sitl_flow.param with critically damped parameters!")

# 2. Update scripts/ntm_flight.py
flight_file = "/home/ymori/ntm_drone_sim/scripts/ntm_flight.py"
with open(flight_file, "r") as f:
    code = f.read()

# Calibrate takeoff_cmd_alt to 0.745
code = re.sub(r'takeoff_cmd_alt\s*=\s*[\d\.]+', 'takeoff_cmd_alt = 0.745', code)

with open(flight_file, "w") as f:
    f.write(code)
print("Updated scripts/ntm_flight.py with takeoff_cmd_alt = 0.745!")
