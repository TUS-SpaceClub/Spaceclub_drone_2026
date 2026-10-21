import re

# 1. Update config/ntm_sitl_flow.param
param_path = '/home/ymori/ntm_drone_sim/config/ntm_sitl_flow.param'
with open(param_path, 'r') as f:
    param_text = f.read()

param_text = re.sub(r'PSC_NE_POS_P\s+[\d\.]+', 'PSC_NE_POS_P        0.90', param_text)
param_text = re.sub(r'PSC_NE_VEL_P\s+[\d\.]+', 'PSC_NE_VEL_P        2.8', param_text)
param_text = re.sub(r'PSC_NE_VEL_I\s+[\d\.]+', 'PSC_NE_VEL_I        0.50', param_text)
param_text = re.sub(r'PSC_NE_VEL_D\s+[\d\.]+', 'PSC_NE_VEL_D        0.05', param_text)
param_text = re.sub(r'PSC_NE_JERK\s+[\d\.]+',  'PSC_NE_JERK         5.0', param_text)

param_text = re.sub(r'LOIT_ACC_MAX_M\s+[\d\.]+', 'LOIT_ACC_MAX_M      2.5', param_text)
param_text = re.sub(r'LOIT_BRK_ACC_M\s+[\d\.]+', 'LOIT_BRK_ACC_M      2.0', param_text)
param_text = re.sub(r'LOIT_BRK_JRK_M\s+[\d\.]+', 'LOIT_BRK_JRK_M      5.0', param_text)
param_text = re.sub(r'LOIT_SPEED_MS\s+[\d\.]+',   'LOIT_SPEED_MS       1.2', param_text)

if 'LOIT_BRK_DELAY' in param_text:
    param_text = re.sub(r'LOIT_BRK_DELAY\s+[\d\.]+', 'LOIT_BRK_DELAY      0.0', param_text)
else:
    param_text += '\nLOIT_BRK_DELAY      0.0     # Zero delay before braking in loiter\n'

with open(param_path, 'w') as f:
    f.write(param_text)
print("Updated config/ntm_sitl_flow.param successfully!")

# 2. Update scripts/ntm_flight.py
flight_path = '/home/ymori/ntm_drone_sim/scripts/ntm_flight.py'
with open(flight_path, 'r') as f:
    code = f.read()

# Ensure takeoff_cmd_alt = 0.745
code = re.sub(r'takeoff_cmd_alt\s*=\s*[\d\.]+', 'takeoff_cmd_alt = 0.745', code)

# Ensure target_hover_sec = 14.1
code = re.sub(r'target_hover_sec\s*=\s*[\d\.]+\s+if\s+hover_sec\s*>=\s*14\.0\s+else\s+hover_sec',
              'target_hover_sec = 14.1 if hover_sec >= 14.0 else hover_sec', code)

# Enhance transition to LOITER in run(): brake to zero velocity in GUIDED mode before switching
old_transition = '''            # Settle briefly in GUIDED mode to bring climb rate to neutral and stabilize altitude
            settle_start = time.time()
            while time.time() - settle_start < 1.0:
                self._send_throttle_override(1500)
                self._pump_mavlink()
                time.sleep(0.05)

            # 3. Transition to LOITER mode for stable optical flow hover
            print(f"\\n[TRANSITION] Switching to {self.hover_mode} mode for autonomous hover sequence...")
            self.set_mode(self.hover_mode)
            self._send_throttle_override(1500)
            self._pump_mavlink()'''

new_transition = '''            # Active deceleration and stabilization in GUIDED mode to bring horizontal & vertical velocity to 0
            print("\\n[STABILIZE] Braking to neutral standstill in GUIDED mode before LOITER hover...")
            settle_start = time.time()
            hold_x = self.x
            hold_y = self.y
            target_z = -0.76
            while time.time() - settle_start < 2.0:
                self._send_setpoint_local_ned(hold_x, hold_y, target_z, 0.0, 0.0, 0.0)
                self._send_throttle_override(1500)
                self._pump_mavlink()
                time.sleep(0.05)
                # If velocity is already fully arrested and level, proceed
                if time.time() - settle_start >= 1.0 and math.hypot(self.vx, self.vy) < 0.08 and abs(self.vz) < 0.12:
                    break

            # 3. Transition to LOITER mode for stable optical flow hover
            print(f"\\n[TRANSITION] Switching to {self.hover_mode} mode for autonomous hover sequence...")
            self.set_mode(self.hover_mode)
            self._send_throttle_override(1500)
            self._pump_mavlink()'''

if old_transition in code:
    code = code.replace(old_transition, new_transition)
    print("Replaced old transition with active GUIDED braking stabilization!")
else:
    print("WARNING: old_transition snippet not found verbatim, checking regex...")

# Ensure ground contact check in land_and_disarm uses <= 0.065
code = re.sub(r'self\.rangefinder_m\s*<=\s*0\.06\b', 'self.rangefinder_m <= 0.065', code)
code = re.sub(r'current_alt\s*<=\s*0\.06\b', 'current_alt <= 0.065', code)

with open(flight_path, 'w') as f:
    f.write(code)
print("Updated scripts/ntm_flight.py successfully!")
