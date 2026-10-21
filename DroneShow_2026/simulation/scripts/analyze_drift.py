import glob, csv, math

csvs = sorted(glob.glob('/home/ymori/ntm_drone_sim/logs/case_a/*.csv'))
if not csvs:
    print('No CSV found')
    exit()
csv_file = csvs[-1]
print('Reading:', csv_file)
rows = []
with open(csv_file) as f:
    r = csv.DictReader(f)
    for row in r:
        if row['mode'] == 'LOITER':
            rows.append(row)

print('LOITER sample count:', len(rows))
if rows:
    x0 = float(rows[0]['x'])
    y0 = float(rows[0]['y'])
    print(f'Start LOITER pos: x={x0:.3f}, y={y0:.3f}, vx={float(rows[0][
