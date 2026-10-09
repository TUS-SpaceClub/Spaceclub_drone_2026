from pymavlink import mavutil
import math

mav = mavutil.mavlink_connection('/home/ymori/ntm_drone_sim/logs/flight.tlog')

while True:
    msg = mav.recv_match(type='ATTITUDE', blocking=False)
    if not msg:
        break
    d = msg.to_dict()
    t = d.get('time_boot_ms', 0)
    if 3500 <= t <= 8000 and t % 200 < 50:
        print(f"t={t:5d} roll={math.degrees(d['roll']):.1f} pitch={math.degrees(d['pitch']):.1f} yaw={math.degrees(d['yaw']):.1f}")
