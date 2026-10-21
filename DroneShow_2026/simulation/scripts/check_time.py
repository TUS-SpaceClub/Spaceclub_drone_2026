import csv

with open("logs/case_a/flight_telemetry.csv") as f:
    rows = [r for r in csv.DictReader(f) if r["mode"] == "LOITER"]

print(f"Total loiter rows: {len(rows)}")
t0 = int(rows[0]["time_boot_ms"])
t1 = int(rows[-1]["time_boot_ms"])
print(f"t0_ms: {t0}, t1_ms: {t1}, diff_s: {(t1 - t0)/1000.0}")
print(f"Wallclock timestamp diff: {float(rows[-1]['timestamp']) - float(rows[0]['timestamp'])}")
print("First 5 time_boot_ms:", [r["time_boot_ms"] for r in rows[:5]])
print("Last 5 time_boot_ms:", [r["time_boot_ms"] for r in rows[-5:]])
