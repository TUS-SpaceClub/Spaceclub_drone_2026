import sys
from pymavlink import mavutil

mav = mavutil.mavlink_connection('/home/ymori/ntm_drone_sim/logs/flight.tlog')

simstate_msgs = []
local_pos_msgs = []

while True:
    msg = mav.recv_match(blocking=False)
    if not msg:
        break
    mtype = msg.get_type()
    if mtype == 'SIMSTATE':
        simstate_msgs.append(msg)
    elif mtype == 'LOCAL_POSITION_NED':
        local_pos_msgs.append(msg)

print(f"Total SIMSTATE: {len(simstate_msgs)}")
print(f"Total LOCAL_POSITION_NED: {len(local_pos_msgs)}")

if simstate_msgs:
    print("\nFirst SIMSTATE:", simstate_msgs[0].to_dict())
    step = max(1, len(simstate_msgs)//10)
    for s in simstate_msgs[::step]:
        d = s.to_dict()
        print(f"  lat={d.get('lat')} lng={d.get('lng')} roll={d.get('roll'):.2f} pitch={d.get('pitch'):.2f} yaw={d.get('yaw'):.2f} xacc={d.get('xacc'):.2f} yacc={d.get('yacc'):.2f} zacc={d.get('zacc'):.2f}")

print("\nLOCAL_POSITION_NED samples:")
step_lp = max(1, len(local_pos_msgs)//10)
for lp in local_pos_msgs[::step_lp]:
    d = lp.to_dict()
    print(f"  t={d.get('time_boot_ms')} x={d.get('x'):.2f} y={d.get('y'):.2f} z={d.get('z'):.2f} vx={d.get('vx'):.2f} vy={d.get('vy'):.2f} vz={d.get('vz'):.2f}")
