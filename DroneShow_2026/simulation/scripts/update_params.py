param_path = '/home/ymori/ntm_drone_sim/config/ntm_sitl_flow.param'
with open(param_path, 'r') as f:
    lines = f.readlines()

new_lines = []
for line in lines:
    s = line.strip()
    if s.startswith('PSC_NE_POS_P'):
        new_lines.append('PSC_NE_POS_P        0.90    # Position P gain for fast settling\n')
    elif s.startswith('PSC_NE_VEL_P'):
        new_lines.append('PSC_NE_VEL_P        2.8     # High velocity damping gain (zeta = 0.82)\n')
    elif s.startswith('PSC_NE_VEL_I'):
        new_lines.append('PSC_NE_VEL_I        0.45    # Balanced integral gain for CG offset\n')
    elif s.startswith('PSC_NE_VEL_D'):
        new_lines.append('PSC_NE_VEL_D        0.00    # Clean velocity signal\n')
    elif s.startswith('LOIT_ACC_MAX_M'):
        new_lines.append('LOIT_ACC_MAX_M      0.80    # Gentle loiter acceleration\n')
    elif s.startswith('LOIT_BRK_ACC_M'):
        new_lines.append('LOIT_BRK_ACC_M      0.80    # Smooth braking deceleration\n')
    elif s.startswith('LOIT_BRK_JRK_M'):
        new_lines.append('LOIT_BRK_JRK_M      3.0     # Smooth loiter jerk\n')
    elif s.startswith('LOIT_SPEED_MS'):
        new_lines.append('LOIT_SPEED_MS       0.80    # Loiter speed\n')
    elif s.startswith('LOIT_BRK_DELAY'):
        new_lines.append('LOIT_BRK_DELAY      0.0     # Zero delay before braking in loiter\n')
    else:
        new_lines.append(line)

with open(param_path, 'w') as f:
    f.writelines(new_lines)
print('Updated config/ntm_sitl_flow.param')

flight_path = '/home/ymori/ntm_drone_sim/scripts/ntm_flight.py'
with open(flight_path, 'r') as f:
    flight_content = f.read()

import re
flight_content = re.sub(r'takeoff_cmd_alt\s*=\s*[0-9.]+', 'takeoff_cmd_alt = 0.730', flight_content)
with open(flight_path, 'w') as f:
    f.write(flight_content)
print('Updated scripts/ntm_flight.py with takeoff_cmd_alt = 0.730')
