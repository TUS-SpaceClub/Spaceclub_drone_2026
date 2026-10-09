import csv

with open("logs/flight_telemetry.csv") as f:
    rows = list(csv.DictReader(f))

print(f"Total rows: {len(rows)}")
for i, r in enumerate(rows):
    roll = float(r["roll_deg"])
    if abs(roll) > 14.5:
        z = -float(r["z"])
        rf = float(r["rangefinder_m"])
        vz = float(r["vz"])
        pitch = float(r["pitch_deg"])
        print(f"Row {i:4d}: t={r['time_boot_ms']} alt={z:.2f}m range={rf:.2f}m vz={vz:.2f} roll={roll:.2f} pitch={pitch:.2f} mode={r['mode']}")
