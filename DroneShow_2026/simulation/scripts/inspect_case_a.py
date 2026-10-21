import csv
import math

with open('logs/case_a/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

armed_rows = [r for r in rows if r['armed'] == '1']
print(f"Total armed rows: {len(armed_rows)}")
step = max(1, len(armed_rows) // 30)
for i in range(0, len(armed_rows), step):
    r = armed_rows[i]
    z = -float(r['z'])
    rf = float(r['rangefinder_m'])
    roll = float(r['roll_deg'])
    pitch = float(r['pitch_deg'])
    vx = float(r['vx'])
    vy = float(r['vy'])
    x = float(r['x'])
    y = float(r['y'])
    d = math.sqrt(x**2 + y**2)
    print(f"t_ms={r['time_boot_ms']:6s} mode={r['mode']:9s} alt={z:5.2f}m rf={rf:5.2f}m roll={roll:5.1f} pitch={pitch:5.1f} vx={vx:5.2f} vy={vy:5.2f} x={x:5.2f} y={y:5.2f} d={d:5.2f}m")

# Check LOITER specifics
loiter_rows = [r for r in armed_rows if r['mode'] == 'LOITER']
if loiter_rows:
    x0 = float(loiter_rows[0]['x'])
    y0 = float(loiter_rows[0]['y'])
    drifts = [math.sqrt((float(r['x'])-x0)**2 + (float(r['y'])-y0)**2) for r in loiter_rows]
    print(f"\n[LOITER STATS] rows={len(loiter_rows)} anchor=({x0:.2f}, {y0:.2f}) max_drift={max(drifts):.2f}m final_drift={drifts[-1]:.2f}m")
