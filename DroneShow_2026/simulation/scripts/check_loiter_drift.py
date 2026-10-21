import csv
import math

with open('/home/ymori/ntm_drone_sim/logs/case_a/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

armed_rows = [r for r in rows if r['armed'] == '1']
loiter_rows = [r for r in armed_rows if r['mode'] == 'LOITER']

x0 = float(loiter_rows[0]['x'])
y0 = float(loiter_rows[0]['y'])
t0 = int(loiter_rows[0]['time_boot_ms'])
print(f"LOITER Origin: ({x0:.3f}, {y0:.3f}) at t={t0} ms")

last_s = -1
max_d = 0.0
for r in loiter_rows:
    t_s = (int(r['time_boot_ms']) - t0) / 1000.0
    x = float(r['x'])
    y = float(r['y'])
    dx = x - x0
    dy = y - y0
    d = math.sqrt(dx**2 + dy**2)
    if d > max_d:
        max_d = d
    sec = int(t_s)
    if sec != last_s:
        last_s = sec
        vx = float(r['vx'])
        vy = float(r['vy'])
        roll = float(r['roll_deg'])
        pitch = float(r['pitch_deg'])
        alt = -float(r['z'])
        print(f"t={t_s:4.1f}s | pos=({x:6.2f}, {y:6.2f}) | dx={dx:6.2f} dy={dy:6.2f} | drift={d:5.2f}m (max={max_d:5.2f}m) | vx={vx:5.2f} vy={vy:5.2f} | r={roll:4.1f} p={pitch:4.1f} | alt={alt:.2f}m")

print(f"\nFinal max drift: {max_d:.2f}m, Final drift: {d:.2f}m")
