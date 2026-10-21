import csv

rows = list(csv.DictReader(open('logs/flight_telemetry.csv')))
armed_rows = [r for r in rows if r['armed'] == '1']
print(f"Total armed rows: {len(armed_rows)}")
for r in armed_rows[::20]:
    print(f"boot={r['time_boot_ms']} alt={-float(r['z']):.2f}m lidar={float(r['rangefinder_m']):.2f}m roll={float(r['roll_deg']):6.2f} pitch={float(r['pitch_deg']):6.2f} vz={float(r['vz']):5.2f} mode={r['mode']}")
print("\nFinal 10 rows:")
for r in armed_rows[-10:]:
    print(f"boot={r['time_boot_ms']} alt={-float(r['z']):.2f}m lidar={float(r['rangefinder_m']):.2f}m roll={float(r['roll_deg']):6.2f} pitch={float(r['pitch_deg']):6.2f} vz={float(r['vz']):5.2f} mode={r['mode']}")
