from pymavlink import mavutil

mav = mavutil.mavlink_connection('/home/ymori/ntm_drone_sim/logs/flight.tlog')
while True:
    msg = mav.recv_match(type='STATUSTEXT', blocking=False)
    if not msg:
        break
    print(f"[{msg.severity}] {msg.text}")
