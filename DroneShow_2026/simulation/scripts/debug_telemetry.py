import csv

with open('/home/ymori/ntm_drone_sim/logs/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

for i in range(0, min(1400, len(rows)), 50):
    r = rows[i]
    print(f"Row {i:4d}: t={r['time_boot_ms']} arm={r['armed']} mod={r['mode']:8s} x={float(r['x']):6.2f} y={float(r['y']):6.2f} vx={float(r['vx']):6.2f} vy={float(r['vy']):6.2f} flow_x={float(r['flow_x']):6.2f} flow_y={float(r['flow_y']):6.2f} r={float(r['roll_deg']):5.1f} p={float(r['pitch_deg']):5.1f}")
