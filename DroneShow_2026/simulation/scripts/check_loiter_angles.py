import csv

with open("logs/case_a/flight_telemetry.csv") as f:
    r = list(csv.DictReader(f))

last_str = ""
for x in r:
    t = int(x["time_boot_ms"])
    if 25000 <= t <= 26000:
        s = f"t={t} m={x['mode']} alt={-float(x['z']):.2f} rf={x['rangefinder_m']} roll={float(x['roll_deg']):.1f} pitch={float(x['pitch_deg']):.1f} vx={float(x['vx']):.2f} vy={float(x['vy']):.2f}"
        if s != last_str:
            print(s)
            last_str = s
