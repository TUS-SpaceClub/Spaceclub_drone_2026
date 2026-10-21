import csv

with open('logs/case_a/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

sub = [r for r in rows if 12200 <= int(r['time_boot_ms']) <= 13100]
print(f"Count: {len(sub)}")
for r in sub[::10]:
    ms = r['time_boot_ms']
    x, y, z = float(r['x']), float(r['y']), float(r['z'])
    vx, vy, vz = float(r['vx']), float(r['vy']), float(r['vz'])
    roll, pitch = float(r['roll_deg']), float(r['pitch_deg'])
    fx, fy = float(r['flow_x']), float(r['flow_y'])
    fq = r['flow_quality']
    ekf = r['ekf_flags']
    lid = float(r['rangefinder_m'])
    print(f"ms={ms} x={x:+.2f} y={y:+.2f} z={z:+.2f} vx={vx:+.2f} vy={vy:+.2f} vz={vz:+.2f} r={roll:+.1f} p={pitch:+.1f} fx={fx:+.4f} fy={fy:+.4f} fq={fq} ekf={ekf} lid={lid:.2f}")
