from pymavlink import mavutil

mav = mavutil.mavlink_connection('/home/ymori/ntm_drone_sim/logs/flight.tlog')

count = 0
first_msgs = {}
while True:
    msg = mav.recv_match(blocking=False)
    if not msg:
        break
    mtype = msg.get_type()
    if mtype not in first_msgs:
        first_msgs[mtype] = (count, msg.to_dict())
    count += 1

print(f"Total packets in tlog: {count}")
for mtype, (c, d) in sorted(first_msgs.items()):
    t = d.get('time_boot_ms', d.get('time_usec', 'no_time'))
    print(f"First {mtype:20s} at packet #{c:4d}, time={t}")
