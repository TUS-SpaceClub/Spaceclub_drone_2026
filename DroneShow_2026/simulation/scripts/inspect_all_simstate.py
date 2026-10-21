from pymavlink import mavutil
import math

mav = mavutil.mavlink_connection('/home/ymori/ntm_drone_sim/logs/flight.tlog')

while True:
    msg = mav.recv_match(type='SIMSTATE', blocking=False)
    if not msg:
        break
    # SIMSTATE lat is scaled
    print(f"SIM: r={math.degrees(msg.roll):6.2f} p={math.degrees(msg.pitch):6.2f} y={math.degrees(msg.yaw):6.2f} ax={msg.xacc:6.2f} ay={msg.yacc:6.2f} az={msg.zacc:6.2f}")
