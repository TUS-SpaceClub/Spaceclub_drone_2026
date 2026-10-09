import csv

with open('logs/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

for i in range(80, 220, 5):
    r = rows[i]
    print(f"row #{i:03d} boot={r['time_boot_ms']} roll={float(r['roll_deg']):5.2f} pitch={float(r['pitch_deg']):5.2f} yaw={float(r['yaw_deg']):5.1f} lidar={float(r['rangefinder_m']):.2f}m")
