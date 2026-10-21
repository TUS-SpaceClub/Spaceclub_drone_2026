from pymavlink import mavutil

mlog = mavutil.mavlink_connection('logs/case_a/flight.tlog')
rows = []
while True:
    m = mlog.recv_match(type=['SERVO_OUTPUT_RAW', 'LOCAL_POSITION_NED'], blocking=False)
    if not m:
        break
    if m.get_type() == 'SERVO_OUTPUT_RAW':
        rows.append(('SERVO', m._timestamp, m.servo1_raw, m.servo2_raw, m.servo3_raw, m.servo4_raw))
    elif m.get_type() == 'LOCAL_POSITION_NED':
        rows.append(('POS', m._timestamp, m.x, m.y, -m.z, m.vz))

print(f"Total rows: {len(rows)}")
for r in rows[::50][:30]:
    if r[0] == 'SERVO':
        print(f"t={r[1]:.2f} SERVO: s1={r[2]}, s2={r[3]}, s3={r[4]}, s4={r[5]}")
    else:
        print(f"t={r[1]:.2f} POS: x={r[2]:.2f}, y={r[3]:.2f}, z={r[4]:.2f}, vz={r[5]:.2f}")
