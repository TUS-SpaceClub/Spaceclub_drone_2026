#!/usr/bin/env python3
import csv
import sys
import math

csv_path = sys.argv[1] if len(sys.argv) > 1 else "logs/diagnostics_time_sync_20261022_212112.csv"

with open(csv_path, "r", encoding="utf-8") as f:
    rows = list(csv.DictReader(f))

print(f"Total rows: {len(rows)}")

seen = []
for r in rows:
    p = r["Phase"]
    if not seen or seen[-1] != p:
        seen.append(p)

for p in seen:
    p_rows = [r for r in rows if r["Phase"] == p]
    r0, r1 = p_rows[0], p_rows[-1]
    dt_boot = float(r1["FC_Boot_Time_s"]) - float(r0["FC_Boot_Time_s"])
    dt_sim = float(r1["GZ_Sim_Time_s"]) - float(r0["GZ_Sim_Time_s"])
    dt_host = float(r1["Host_Time_s"]) - float(r0["Host_Time_s"])
    rtf = dt_boot / dt_host if dt_host > 0 else 0
    print(f"=== Phase: {p} ({len(p_rows)} rows) ===")
    print(f"  Duration: FC_Boot={dt_boot:.3f}s | GZ_Sim={dt_sim:.3f}s | Host={dt_host:.3f}s | RTF={rtf:.2f}")
    print(f"  Cmd Target: X={r1['Cmd_Target_X']}")
    print(f"  FC Target:  X={r1['FC_Target_X']} (Sys={r1['FC_Target_SysID']}, Comp={r1['FC_Target_CompID']}, Match={r1['FC_Target_Match']}, Diff={r1['FC_Target_Diff_m']})")
    try:
        e0, e1 = float(r0['Est_RelX_m']), float(r1['Est_RelX_m'])
        ei0, ei1 = float(r0['Est_Int_Vx_m']), float(r1['Est_Int_Vx_m'])
        print(f"  Est RelX:   {e0:+.4f} -> {e1:+.4f} (Delta: {e1 - e0:+.4f}m)")
        print(f"  Est IntVx:  {ei0:+.4f} -> {ei1:+.4f} (Delta: {ei1 - ei0:+.4f}m)")
    except ValueError:
        print("  Est RelX: NaN")
    try:
        t_rel0, t_rel1 = float(r0["True_RelX_m"]), float(r1["True_RelX_m"])
        t_int0, t_int1 = float(r0["True_Int_Vx_m"]), float(r1["True_Int_Vx_m"])
        print(f"  True RelX:  {t_rel0:+.4f} -> {t_rel1:+.4f} (Delta: {t_rel1 - t_rel0:+.4f}m)")
        print(f"  True IntVx: {t_int0:+.4f} -> {t_int1:+.4f} (Delta: {t_int1 - t_int0:+.4f}m)")
    except ValueError:
        print("  True RelX: NaN")
    print(f"  Velocities: EstVx={r1['Est_Vx_mps']} | TrueVx={r1['True_Vx_mps']}")
    print(f"  Attitudes:  EstPitch={r1['Est_Pitch_deg']} | TruePitch={r1['True_Pitch_deg']} | NavPitch={r1['Nav_Pitch_deg']}")
