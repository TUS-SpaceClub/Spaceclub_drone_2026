import glob
import os
import csv
import math

pattern = "/home/ymori/ntm_drone_sim/logs/case_a/*.csv"
files = glob.glob(pattern)
if not files:
    print("No CSV files found in case_a")
    exit(1)

latest = max(files, key=os.path.getmtime)
print(f"Reading: {latest}")

with open(latest, "r") as f:
    rows = list(csv.DictReader(f))

print(f"Total rows: {len(rows)}")
loiter_rows = [r for r in rows if r["mode"] == "LOITER"]
print(f"Loiter rows: {len(loiter_rows)}")

if loiter_rows:
    x0 = float(loiter_rows[0]["x"])
    y0 = float(loiter_rows[0]["y"])
    print(f"Loiter start at: x0={x0:.3f}, y0={y0:.3f}")

    drifts = []
    step = max(1, len(loiter_rows) // 20)
    for i in range(0, len(loiter_rows), step):
        r = loiter_rows[i]
        x = float(r["x"])
        y = float(r["y"])
        z = -float(r["z"])
        vx = float(r.get("vx", 0))
        vy = float(r.get("vy", 0))
        roll = float(r["roll_deg"])
        pitch = float(r["pitch_deg"])
        t = float(r["time_boot_ms"]) / 1000.0
        d = math.sqrt((x - x0)**2 + (y - y0)**2)
        drifts.append(d)
        print(f"t={t:6.1f}s | x={x:6.2f} y={y:6.2f} | dx={x-x0:6.2f} dy={y-y0:6.2f} | d={d:5.2f}m | vx={vx:5.2f} vy={vy:5.2f} | r={roll:5.1f} p={pitch:5.1f} | z={z:5.2f}m")

    last = loiter_rows[-1]
    xl = float(last["x"])
    yl = float(last["y"])
    dl = math.sqrt((xl - x0)**2 + (yl - y0)**2)
    print(f"Final: dx={xl-x0:.2f}, dy={yl-y0:.2f}, drift={dl:.2f}m, max_drift={max(drifts):.2f}m")
