from pymavlink import mavutil

mav = mavutil.mavlink_connection('/home/ymori/ntm_drone_sim/logs/flight.tlog')

while True:
    msg = mav.recv_match(type='SIMSTATE', blocking=False)
    if not msg:
        break
    d = msg.to_dict()
    lat = d.get('lat')
    # find where lat corresponds to t around 4000-8000
    print(f"SIMSTATE: r={d.get('roll'):.2f} p={d.get('pitch'):.2f} y={d.get('yaw'):.2f} xacc={d.get('xacc'):.2f} yacc={d.get('yacc'):.2f} zacc={d.get('zacc'):.2f}")
