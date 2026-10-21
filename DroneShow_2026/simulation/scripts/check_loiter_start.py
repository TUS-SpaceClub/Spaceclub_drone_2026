import csv

with open('/home/ymori/ntm_drone_sim/logs/case_a/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

armed_rows = [r for r in rows if r['armed'] == '1']
loiter_rows = [r for r in armed_rows if r['mode'] == 'LOITER']
print('Total armed rows:', len(armed_rows))
print('Total loiter rows in armed:', len(loiter_rows))
for i in range(min(25, len(loiter_rows))):
    r = loiter_rows[i]
    print(f"i={i:2d} t={r['time_boot_ms']} alt={-float(r['z']):.2f}m rng={r['rangefinder_m']} x={r['x']} y={r['y']}")
