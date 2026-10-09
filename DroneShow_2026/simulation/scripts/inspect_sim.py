from pymavlink import mavutil
import math

mav = mavutil.mavlink_connection('/home/ymori/ntm_drone_sim/logs/flight.tlog')

sim_msgs = []
while True:
    msg = mav.recv_match(type='SIMSTATE', blocking=False)
    if not msg:
        break
    sim_msgs.append(msg)

print(f"Total SIMSTATE msgs: {len(sim_msgs)}")
for i in range(0, min(100, len(sim_msgs)), 5):
    s = sim_msgs[i]
    print(f"SIM[{i:2d}]: roll={math.degrees(s.roll):.2f} pitch={math.degrees(s.pitch):.2f} yaw={math.degrees(s.yaw):.2f} xacc={s.xacc:.2f} yacc={s.yacc:.2f} zacc={s.zacc:.2f} lat={s.lat} lng={s.lng}")
