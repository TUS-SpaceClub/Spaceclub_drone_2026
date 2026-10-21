import re

with open('/home/ymori/ntm_drone_sim/scripts/ntm_flight.py', 'r') as f:
    code = f.read()

# Replace airborne threshold from 0.35m to 0.45m
code = code.replace('if current_alt >= 0.35:', 'if current_alt >= 0.45:')

# Replace land_and_disarm touchdown checking logic
old_pattern = """            # Ground contact condition: downward LiDAR <= 0.12m and altitude <= 0.15m
            is_on_ground = (self.rangefinder_m <= 0.12) and (current_alt <= 0.15)

            # Touchdown confirmed only when vehicle has reached ground and is disarmed
            if not self.is_armed and is_on_ground:
                print(
                    f"\\n[LANDING] Touchdown confirmed! Vehicle state is DISARMED on ground "
                    f"(Lidar: {self.rangefinder_m*100.0:.1f}cm, Alt: {current_alt:.2f}m)."
                )
                self.is_airborne = False
                return True

            # If resting on ground but autopilot hasn't auto-disarmed, send immediate disarm command
            if is_on_ground and abs(self.vz) < 0.25:
                if touchdown_start is None:
                    touchdown_start = time.time()
                elif time.time() - touchdown_start > 0.4:
                    print(
                        f"\\n[LANDING] Ground contact confirmed (Lidar: {self.rangefinder_m*100.0:.1f}cm). "
                        "Sending disarm command..."
                    )
                    self.master.mav.command_long_send(
                        self.master.target_system, self.master.target_component,
                        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                        0.0, 21196.0, 0, 0, 0, 0, 0
                    )
            else:
                touchdown_start = None"""

new_pattern = """            # Ground contact condition: downward LiDAR <= 0.12m and altitude <= 0.18m
            is_on_ground = (self.rangefinder_m <= 0.12) and (current_alt <= 0.18)

            if not self.is_armed and is_on_ground:
                print(
                    f"\\n[LANDING] Touchdown confirmed! Vehicle state is DISARMED on ground "
                    f"(Lidar: {self.rangefinder_m*100.0:.1f}cm, Alt: {current_alt:.2f}m)."
                )
                self.is_airborne = False
                return True

            # Immediate force disarm as soon as vehicle touches ground to prevent optical flow bounce
            if is_on_ground:
                print(
                    f"\\n[LANDING] Ground contact detected (Lidar: {self.rangefinder_m*100.0:.1f}cm, Alt: {current_alt:.2f}m). "
                    "Sending immediate disarm command..."
                )
                self.master.mav.command_long_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    0.0, 21196.0, 0, 0, 0, 0, 0
                )
                time.sleep(0.1)
                self._pump_mavlink()
                if not self.is_armed:
                    print(f"\\n[LANDING] Touchdown confirmed! Vehicle state is DISARMED on ground.")
                    self.is_airborne = False
                    return True"""

if old_pattern in code:
    code = code.replace(old_pattern, new_pattern)
    with open('/home/ymori/ntm_drone_sim/scripts/ntm_flight.py', 'w') as f:
        f.write(code)
    print("Successfully replaced landing logic in scripts/ntm_flight.py")
else:
    print("Warning: old_pattern was not found exactly in scripts/ntm_flight.py")
