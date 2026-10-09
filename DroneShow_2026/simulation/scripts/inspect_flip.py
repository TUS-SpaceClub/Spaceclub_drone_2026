import csv

with open('/home/ymori/ntm_drone_sim/logs/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

armed_rows = [r for r in rows if r['armed'] == '1']
for i in range(2990, min(len(armed_rows), 3300), 10):
    r = armed_rows[i]
    print(f"row={i} t={r['time_boot_ms']} z={r['z']} vz={r['vz']} roll={r['roll_deg']} pitch={r['pitch_deg']} lidar={r['rangefinder_m']} mode={r['mode']}")
