import csv
with open('/home/ymori/ntm_drone_sim/logs/case_a/flight_telemetry.csv', 'r') as f:
    rows = list(csv.DictReader(f))

print('Total rows:', len(rows))
armed = [r for r in rows if r['armed'] == '1']
from itertools import groupby
print('Armed mode transitions:', [(k, len(list(g))) for k, g in groupby(armed, key=lambda r: r['mode'])])

loiter = [r for r in rows if r['mode'] == 'LOITER' and r['armed'] == '1']
guided = [r for r in rows if r['mode'] == 'GUIDED' and r['armed'] == '1']
print('Armed Guided rows:', len(guided))
if guided:
    step_g = max(1, len(guided) // 10)
    for i in range(0, len(guided), step_g):
        r = guided[i]
        print(f"guided {i:3d}: t={r['time_boot_ms']}ms, x={float(r['x']):.2f}, y={float(r['y']):.2f}, alt={-float(r['z']):.2f}m, lidar={float(r['rangefinder_m']):.2f}m, roll={float(r['roll_deg']):.1f}, pitch={float(r['pitch_deg']):.1f}, vx={float(r['vx']):.2f}, vy={float(r['vy']):.2f}")

print('Armed Loiter rows:', len(loiter))
if loiter:
    zs = [-float(r['z']) for r in loiter]
    lidars = [float(r['rangefinder_m']) for r in loiter]
    rolls = [abs(float(r['roll_deg'])) for r in loiter]
    pitches = [abs(float(r['pitch_deg'])) for r in loiter]
    x0, y0 = float(loiter[0]['x']), float(loiter[0]['y'])
    drifts = [((float(r['x']) - x0)**2 + (float(r['y']) - y0)**2)**0.5 for r in loiter]

    print(f'Loiter -z min={min(zs):.3f}, max={max(zs):.3f}, mean={sum(zs)/len(zs):.3f}')
    print(f'Loiter lidar min={min(lidars):.3f}, max={max(lidars):.3f}, mean={sum(lidars)/len(lidars):.3f}')
    print(f'Loiter roll max={max(rolls):.2f} deg, pitch max={max(pitches):.2f} deg')
    print(f'Loiter drift max={max(drifts):.3f} m')
    t0_ms = int(loiter[0]["time_boot_ms"])
    t1_ms = int(loiter[-1]["time_boot_ms"])
    print(f'Loiter duration: {(t1_ms - t0_ms)/1000.0:.2f}s, samples: {len(loiter)}')

    print("\nLoiter drift progression every ~1.5s:")
    step_l = max(1, len(loiter) // 10)
    for i in range(0, len(loiter), step_l):
        r = loiter[i]
        x, y = float(r['x']), float(r['y'])
        d = ((x - x0)**2 + (y - y0)**2)**0.5
        print(f"  loiter {i:4d}: t={r['time_boot_ms']} x={x:5.2f} y={y:5.2f} drift={d:4.2f}m alt={-float(r['z']):4.2f}m vx={float(r['vx']):5.2f} vy={float(r['vy']):5.2f} roll={float(r['roll_deg']):4.1f} pitch={float(r['pitch_deg']):4.1f}")


