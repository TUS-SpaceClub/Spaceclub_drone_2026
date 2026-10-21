
import glob, csv, math
csvs = sorted(glob.glob('/home/ymori/ntm_drone_sim/logs/case_a/*.csv'))
csv_file = csvs[-1]
rows = []
with open(csv_file) as f:
    for row in csv.DictReader(f):
        if row['armed'] == '1' and row['mode'] == 'LOITER':
            rows.append(row)

print('Armed LOITER rows count:', len(rows))
if rows:
    x0, y0 = float(rows[0]['x']), float(rows[0]['y'])
    print(f'Start armed LOITER pos: x0={x0:.3f}, y0={y0:.3f}')
    max_d = 0.0
    max_idx = 0
    for i, r in enumerate(rows):
        d = math.hypot(float(r['x']) - x0, float(r['y']) - y0)
        if d > max_d:
            max_d = d
            max_idx = i
    print(f'Max drift from start: {max_d:.3f}m at index {max_idx}/{len(rows)}')
    print('Max drift sample:', rows[max_idx])
    print('Final drift:', math.hypot(float(rows[-1]['x']) - x0, float(rows[-1]['y']) - y0))

    # Also calculate min/max x and y
    xs = [float(r['x']) for r in rows]
    ys = [float(r['y']) for r in rows]
    print(f'X range: [{min(xs):.3f}, {max(xs):.3f}], span: {max(xs)-min(xs):.3f}m')
    print(f'Y range: [{min(ys):.3f}, {max(ys):.3f}], span: {max(ys)-min(ys):.3f}m')
    print('--- Progression every 200 samples ---')
    for i in range(0, len(rows), 200):
        r = rows[i]
        x, y = float(r['x']), float(r['y'])
        d = math.hypot(x - x0, y - y0)
        t = int(r['time_boot_ms'])
        roll = float(r['roll_deg'])
        pitch = float(r['pitch_deg'])
        vx = float(r['vx'])
        vy = float(r['vy'])
        print(f'{i:4d} (t={t}ms): x={x:+.3f}, y={y:+.3f}, d={d:.3f}m | vx={vx:+.3f}, vy={vy:+.3f} | r={roll:+.1f}, p={pitch:+.1f}')
