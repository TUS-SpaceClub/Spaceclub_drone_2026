import csv

with open("logs/case_a/flight_telemetry.csv") as f:
    rows = [r for r in csv.DictReader(f) if r["armed"] == "1"]

for i in range(300, 1175, 50):
    r = rows[i]
    print(f"Guided step {i:4d}: alt={-float(r['z']):.2f}m, lidar={float(r['rangefinder_m']):.2f}m, roll={float(r['roll_deg']):5.1f}, pitch={float(r['pitch_deg']):5.1f}, vx={float(r['vx']):5.2f}, vy={float(r['vy']):5.2f}")
