import csv

with open('/home/ymori/ntm_drone_sim/logs/flight_telemetry.csv') as f:
    rows = list(csv.DictReader(f))

for i in range(1000, 1370, 20):
    r = rows[i]
    print(f"i={i:4d} t={r['time_boot_ms']} flow_x={float(r['flow_x']):.4f} flow_y={float(r['flow_y']):.4f} vx={float(r['vx']):.4f} vy={float(r['vy']):.4f}")
