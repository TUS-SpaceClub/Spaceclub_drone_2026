from pymavlink import mavutil

mlog = mavutil.mavlink_connection('logs/case_a/flight.tlog')
nav_outputs = []
while True:
    m = mlog.recv_match(type=['NAV_CONTROLLER_OUTPUT'], blocking=False)
    if not m:
        break
    nav_outputs.append((m._timestamp, m.nav_roll, m.nav_pitch, m.alt_error))

print(f"Total NAV_CONTROLLER_OUTPUT messages: {len(nav_outputs)}")
for t in nav_outputs[::20][:25]:
    print(f"t={t[0]:.2f}: nav_roll={t[1]:.2f} deg, nav_pitch={t[2]:.2f} deg, alt_err={t[3]:.2f}m")
