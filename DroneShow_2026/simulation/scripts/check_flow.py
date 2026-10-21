from pymavlink import mavutil

mlog = mavutil.mavlink_connection('logs/case_a/flight.tlog')
flow_samples = []
while True:
    m = mlog.recv_match(type=['OPTICAL_FLOW'], blocking=False)
    if not m:
        break
    flow_samples.append((m._timestamp, m.quality, m.flow_x, m.flow_y, m.flow_comp_m_x, m.flow_comp_m_y, m.ground_distance))

print(f"Total OPTICAL_FLOW messages: {len(flow_samples)}")
for s in flow_samples[:30]:
    print(f"t={s[0]:.2f}: quality={s[1]}, flow_x={s[2]}, flow_y={s[3]}, comp_x={s[4]:.4f}, comp_y={s[5]:.4f}, gnd_dist={s[6]:.3f}")
