import csv

with open('/home/ymori/ntm_drone_sim/logs/case_a/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

armed_rows = [r for r in rows if r['armed'] == '1']
print(f"Total rows: {len(rows)}, Total armed: {len(armed_rows)}")

# Find mode changes in armed_rows
current_mode = None
for i, r in enumerate(armed_rows):
    m = r['mode']
    if m != current_mode:
        current_mode = m
        print(f"Index {i:4d} | t={r['time_boot_ms']} | mode={m} | pos=({float(r['x']):.3f}, {float(r['y']):.3f}, {-float(r['z']):.3f}) | Lidar={r['rangefinder_m']}")
