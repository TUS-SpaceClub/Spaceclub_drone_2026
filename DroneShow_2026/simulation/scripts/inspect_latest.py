import csv

with open("/home/ymori/ntm_drone_sim/logs/flight_telemetry.csv") as f:
    rows = list(csv.DictReader(f))

for i in [800, 900, 1000, 1100, 1200]:
    r = rows[i]
    flow_x = float(r['flow_x'])
    flow_y = float(r['flow_y'])
    vx = float(r['vx'])
    vy = float(r['vy'])
    print(f"row={i} flow_x={flow_x:.4f} flow_y={flow_y:.4f} vx={vx:.4f} vy={vy:.4f}")
