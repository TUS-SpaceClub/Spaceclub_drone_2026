import csv

with open('/home/ymori/ntm_drone_sim/logs/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

for i in range(0, min(len(rows), 1200), 50):
    r = rows[i]
    print(f"i={i:4d} t={r['time_boot_ms']} mode={r['mode']:9s} r={float(r['roll_deg']):5.2f} p={float(r['pitch_deg']):5.2f} y={float(r['yaw_deg']):5.2f} x={float(r['x']):.2f} y={float(r['y']):.2f} rf={float(r['rangefinder_m']):.2f}")
