import csv

with open('logs/case_a/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

loiter_rows = [r for r in rows if r['mode'] == 'LOITER']
print(f"Loiter rows: {len(loiter_rows)}")
for i in range(0, len(loiter_rows), 250):
    r = loiter_rows[i]
    t = int(r['time_boot_ms'])
    alt = -float(r['z'])
    lid = float(r['rangefinder_m'])
    vz = float(r['vz'])
    x = float(r['x'])
    y = float(r['y'])
    roll = float(r['roll_deg'])
    pitch = float(r['pitch_deg'])
    print(f"{t} ms | alt={alt:.2f}m lid={lid:.2f}m vz={vz:+.2f} | x={x:+.2f} y={y:+.2f} | roll={roll:+.1f} pitch={pitch:+.1f}")
