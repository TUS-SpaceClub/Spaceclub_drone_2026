import re

# 1. Update config/ntm_sitl_flow.param
param_path = '/home/ymori/ntm_drone_sim/config/ntm_sitl_flow.param'
with open(param_path, 'r') as f:
    param_text = f.read()

param_text = re.sub(r'PSC_NE_POS_P\s+[\d\.]+', 'PSC_NE_POS_P        0.70', param_text)
param_text = re.sub(r'PSC_NE_VEL_P\s+[\d\.]+', 'PSC_NE_VEL_P        3.2', param_text)
param_text = re.sub(r'PSC_NE_VEL_I\s+[\d\.]+', 'PSC_NE_VEL_I        0.35', param_text)
param_text = re.sub(r'PSC_NE_VEL_D\s+[\d\.]+', 'PSC_NE_VEL_D        0.00', param_text)
param_text = re.sub(r'PSC_NE_JERK\s+[\d\.]+',  'PSC_NE_JERK         5.0', param_text)

param_text = re.sub(r'LOIT_ACC_MAX_M\s+[\d\.]+', 'LOIT_ACC_MAX_M      2.5', param_text)
param_text = re.sub(r'LOIT_BRK_ACC_M\s+[\d\.]+', 'LOIT_BRK_ACC_M      2.0', param_text)
param_text = re.sub(r'LOIT_BRK_JRK_M\s+[\d\.]+', 'LOIT_BRK_JRK_M      5.0', param_text)
param_text = re.sub(r'LOIT_SPEED_MS\s+[\d\.]+',   'LOIT_SPEED_MS       1.2', param_text)
param_text = re.sub(r'LOIT_BRK_DELAY\s+[\d\.]+',  'LOIT_BRK_DELAY      0.0', param_text)
param_text = re.sub(r'AHRS_TRIM_X\s+[\d\.]+',     'AHRS_TRIM_X         0.040', param_text)
param_text = re.sub(r'AHRS_TRIM_Y\s+[\d\.]+',     'AHRS_TRIM_Y         0.000', param_text)
param_text = re.sub(r'ATC_ANGLE_MAX\s+[\d\.]+',   'ATC_ANGLE_MAX       15.0', param_text)

with open(param_path, 'w') as f:
    f.write(param_text)
print("Updated config/ntm_sitl_flow.param to critically damped tuning (zeta=1.0)!")

# 2. Update scripts/ntm_flight.py
flight_path = '/home/ymori/ntm_drone_sim/scripts/ntm_flight.py'
with open(flight_path, 'r') as f:
    code = f.read()

# takeoff_cmd_alt = 0.740
code = re.sub(r'takeoff_cmd_alt\s*=\s*[\d\.]+', 'takeoff_cmd_alt = 0.740', code)

# alt_reached
code = re.sub(r'alt_reached\s*=\s*\(ekf_alt\s*>=.*?\)\s*or\s*\(ekf_alt\s*>=.*?\)',
              'alt_reached = (ekf_alt >= 0.70 and current_alt >= 0.70 and abs(self.vz) < 0.25) or (ekf_alt >= 0.75)', code)

# Ensure target_hover_sec = 14.1
code = re.sub(r'target_hover_sec\s*=\s*[\d\.]+\s+if\s+hover_sec\s*>=\s*14\.0\s+else\s+hover_sec',
              'target_hover_sec = 14.1 if hover_sec >= 14.0 else hover_sec', code)

# Ensure ground contact check in land_and_disarm uses <= 0.065
code = re.sub(r'self\.rangefinder_m\s*<=\s*0\.06\b', 'self.rangefinder_m <= 0.065', code)
code = re.sub(r'current_alt\s*<=\s*0\.06\b', 'current_alt <= 0.065', code)

with open(flight_path, 'w') as f:
    f.write(code)
print("Updated scripts/ntm_flight.py with takeoff_cmd_alt = 0.740!")
