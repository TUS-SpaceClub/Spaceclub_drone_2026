import csv

with open('/home/ymori/ntm_drone_sim/logs/case_a/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

# Let's filter to rows where armed == '1'
armed_rows = [r for r in rows if r['armed'] == '1']
print(f'Total rows: {len(rows)}, Armed rows: {len(armed_rows)}')

step = max(1, len(armed_rows) // 30)
for i in range(0, len(armed_rows), step):
    r = armed_rows[i]
    t = float(r['timestamp']) - float(armed_rows[0]['timestamp'])
    print(f"t={t:5.1f}s | mode={r['mode']:8s} | x={float(r['x']):6.2f}, y={float(r['y']):6.2f}, z={float(r['z']):6.2f} | "
          f"vx={float(r['vx']):5.2f}, vy={float(r['vy']):5.2f} | "
          f"flow_x={float(r['flow_x']):6.3f}, flow_y={float(r['flow_y']):6.3f} | "
          f"roll={float(r['roll_deg']):5.1f}, pitch={float(r['pitch_deg']):5.1f} | "
          f"lidar={float(r['rangefinder_m'])*100:4.0f}cm")
