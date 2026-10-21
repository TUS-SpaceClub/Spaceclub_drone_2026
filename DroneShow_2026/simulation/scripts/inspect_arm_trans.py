import csv

with open('/home/ymori/ntm_drone_sim/logs/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

for i in range(1370, 1420):
    r = rows[i]
    print(f"i={i:4d} t={r['time_boot_ms']} arm={r['armed']} mode={r['mode']:8s} x={float(r['x']):6.2f} y={float(r['y']):6.2f} z={float(r['z']):6.2f} vx={float(r['vx']):6.2f} vy={float(r['vy']):6.2f} vz={float(r['vz']):6.2f} rf={float(r['rangefinder_m']):5.2f} r={float(r['roll_deg']):5.1f} p={float(r['pitch_deg']):5.1f} flow_q={r['flow_quality']} ekf={r['ekf_flags']}")
