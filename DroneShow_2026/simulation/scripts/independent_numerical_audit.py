#!/usr/bin/env python3
"""
independent_numerical_audit.py — Independent Numerical Cross-Check of FC and Gazebo Integrals
Tokyo University of Science Space Club Drone Team

This script performs an independent trapezoidal and rectangular numerical integration
using strictly unique timestamps from LOCAL_POSITION_NED (FC) and dynamic_pose (Gazebo).
It does NOT reuse any online integration calculations from the diagnostic logger.
"""

import os
import sys
import csv
import math

def analyze_dataset(csv_path):
    print("=" * 80)
    print(f"INDEPENDENT NUMERICAL AUDIT: {os.path.basename(csv_path)}")
    print("=" * 80)
    
    with open(csv_path, "r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
        
    print(f"Total CSV Telemetry Rows: {len(rows)}")
    
    # -------------------------------------------------------------------------
    # 1. FC (LOCAL_POSITION_NED) Independent Check
    # -------------------------------------------------------------------------
    fc_samples = []
    seen_boots = set()
    fc_retrogrades = 0
    fc_duplicates = 0
    
    for idx, r in enumerate(rows):
        b_str = r.get("FC_Boot_Time_s", "")
        if not b_str or b_str == "nan":
            continue
        boot = float(b_str)
        
        if fc_samples and boot < fc_samples[-1]["boot"]:
            fc_retrogrades += 1
            print(f"  [FC TIME ANOMALY] Retrograde boot time at row {idx}: {fc_samples[-1]['boot']} -> {boot}")
            
        if boot in seen_boots:
            fc_duplicates += 1
            continue
            
        seen_boots.add(boot)
        
        rx = float(r["Est_RelX_m"]) if r.get("Est_RelX_m") and r["Est_RelX_m"] != "nan" else float("nan")
        ry = float(r["Est_RelY_m"]) if r.get("Est_RelY_m") and r["Est_RelY_m"] != "nan" else float("nan")
        vx = float(r["Est_Vx_mps"]) if r.get("Est_Vx_mps") and r["Est_Vx_mps"] != "nan" else float("nan")
        vy = float(r["Est_Vy_mps"]) if r.get("Est_Vy_mps") and r["Est_Vy_mps"] != "nan" else float("nan")
        phase = r.get("Phase", "")
        online_int = float(r["Est_Int_Vx_m"]) if r.get("Est_Int_Vx_m") and r["Est_Int_Vx_m"] != "nan" else 0.0
        
        fc_samples.append({
            "boot": boot,
            "phase": phase,
            "rx": rx,
            "ry": ry,
            "vx": vx,
            "vy": vy,
            "online_int": online_int
        })
        
    print(f"\n[FC Telemetry Extraction]")
    print(f"  Unique boot timestamps: {len(fc_samples)}")
    print(f"  Duplicate rows skipped: {fc_duplicates}")
    print(f"  Retrograde jumps      : {fc_retrogrades}")
    
    # Post-origin valid samples
    valid_fc = [s for s in fc_samples if not math.isnan(s["rx"]) and not math.isnan(s["vx"])]
    print(f"  Valid post-origin FC samples: {len(valid_fc)}")
    
    # -------------------------------------------------------------------------
    # 2. Gazebo (dynamic_pose) Independent Check
    # -------------------------------------------------------------------------
    gz_samples = []
    seen_gz_times = set()
    gz_retrogrades = 0
    gz_duplicates = 0
    
    for idx, r in enumerate(rows):
        gz_str = r.get("GZ_Sim_Time_s", "")
        if not gz_str or gz_str == "nan":
            continue
        gzt = float(gz_str)
        
        if gz_samples and gzt < gz_samples[-1]["time"]:
            gz_retrogrades += 1
            print(f"  [GZ TIME ANOMALY] Retrograde sim time at row {idx}: {gz_samples[-1]['time']} -> {gzt}")
            
        if gzt in seen_gz_times:
            gz_duplicates += 1
            continue
            
        seen_gz_times.add(gzt)
        
        trx = float(r["True_RelX_m"]) if r.get("True_RelX_m") and r["True_RelX_m"] != "nan" else float("nan")
        try_ = float(r["True_RelY_m"]) if r.get("True_RelY_m") and r["True_RelY_m"] != "nan" else float("nan")
        tvx = float(r["True_Vx_mps"]) if r.get("True_Vx_mps") and r["True_Vx_mps"] != "nan" else float("nan")
        tvy = float(r["True_Vy_mps"]) if r.get("True_Vy_mps") and r["True_Vy_mps"] != "nan" else float("nan")
        phase = r.get("Phase", "")
        tv_valid = int(float(r.get("True_Valid", 0)))
        online_gz_int = float(r["True_Int_Vx_m"]) if r.get("True_Int_Vx_m") and r["True_Int_Vx_m"] != "nan" else 0.0
        
        gz_samples.append({
            "time": gzt,
            "phase": phase,
            "trx": trx,
            "try": try_,
            "tvx": tvx,
            "tvy": tvy,
            "valid": tv_valid,
            "online_int": online_gz_int
        })
        
    print(f"\n[Gazebo Telemetry Extraction]")
    print(f"  Unique sim_time timestamps: {len(gz_samples)}")
    print(f"  Duplicate rows skipped     : {gz_duplicates}")
    print(f"  Retrograde jumps           : {gz_retrogrades}")
    valid_gz = [s for s in gz_samples if s["valid"] == 1 and not math.isnan(s["trx"]) and not math.isnan(s["tvx"])]
    print(f"  Valid post-origin GZ samples: {len(valid_gz)}")
    
    # -------------------------------------------------------------------------
    # 3. Independent Numerical Quadrature: FC Clock
    # -------------------------------------------------------------------------
    print("\n" + "-" * 80)
    print("  FC LOCAL_POSITION_NED: INDEPENDENT NUMERICAL INTEGRATION PER PHASE")
    print("-" * 80)
    
    fc_phases = []
    for s in valid_fc:
        if not fc_phases or fc_phases[-1] != s["phase"]:
            fc_phases.append(s["phase"])
            
    for p in fc_phases:
        p_s = [s for s in valid_fc if s["phase"] == p]
        if len(p_s) < 2:
            continue
        dt_total = p_s[-1]["boot"] - p_s[0]["boot"]
        dx_actual = p_s[-1]["rx"] - p_s[0]["rx"]
        
        # Trapezoidal quadrature
        trap_vx = 0.0
        left_vx = 0.0
        right_vx = 0.0
        dts = []
        for i in range(len(p_s) - 1):
            dt = p_s[i+1]["boot"] - p_s[i]["boot"]
            dts.append(dt)
            trap_vx += 0.5 * (p_s[i]["vx"] + p_s[i+1]["vx"]) * dt
            left_vx += p_s[i]["vx"] * dt
            right_vx += p_s[i+1]["vx"] * dt
            
        online_dx = p_s[-1]["online_int"] - p_s[0]["online_int"]
        mean_dt = sum(dts) / len(dts)
        max_dt = max(dts)
        min_dt = min(dts)
        
        print(f"Phase: {p:18s} | N={len(p_s):3d} unique samples | Total dt={dt_total:.3f}s (mean dt={mean_dt*1000:.1f}ms, min={min_dt*1000:.1f}ms, max={max_dt*1000:.1f}ms)")
        print(f"  Actual Delta RelX     : {dx_actual:+.4f} m (from position states)")
        print(f"  Trapezoidal Int(Vx dt): {trap_vx:+.4f} m (Discrepancy with actual: {trap_vx - dx_actual:+.4f} m, Ratio: {trap_vx/dx_actual if dx_actual!=0 else float('nan'):.2f}x)")
        print(f"  Left-Riemann Int(Vx dt: {left_vx:+.4f} m")
        print(f"  Right-Riemann Int(Vx) : {right_vx:+.4f} m")
        print(f"  Logger Online Integral: {online_dx:+.4f} m")
        print(f"  Start Vx -> End Vx    : {p_s[0]['vx']:+.4f} -> {p_s[-1]['vx']:+.4f} m/s")

    # -------------------------------------------------------------------------
    # 4. Independent Numerical Quadrature: Gazebo Clock
    # -------------------------------------------------------------------------
    print("\n" + "-" * 80)
    print("  GAZEBO DYNAMIC POSE: INDEPENDENT NUMERICAL INTEGRATION PER PHASE")
    print("-" * 80)
    print("  NOTE ON INDEPENDENCE: In diagnose_guided_command_acceptance_v2.py,")
    print("  true_vx was computed via finite-difference (p[k] - p[k-1])/dt with exponential smoothing (alpha=0.30).")
    print("  Therefore, integrating true_vx is a smoothed recreation of delta position, NOT an independent external velocity sensor.")
    
    gz_phases = []
    for s in valid_gz:
        if not gz_phases or gz_phases[-1] != s["phase"]:
            gz_phases.append(s["phase"])
            
    for p in gz_phases:
        p_s = [s for s in valid_gz if s["phase"] == p]
        if len(p_s) < 2:
            continue
        dt_total = p_s[-1]["time"] - p_s[0]["time"]
        dx_actual = p_s[-1]["trx"] - p_s[0]["trx"]
        
        trap_vx = 0.0
        left_vx = 0.0
        right_vx = 0.0
        dts = []
        for i in range(len(p_s) - 1):
            dt = p_s[i+1]["time"] - p_s[i]["time"]
            dts.append(dt)
            trap_vx += 0.5 * (p_s[i]["tvx"] + p_s[i+1]["tvx"]) * dt
            left_vx += p_s[i]["tvx"] * dt
            right_vx += p_s[i+1]["tvx"] * dt
            
        online_dx = p_s[-1]["online_int"] - p_s[0]["online_int"]
        mean_dt = sum(dts) / len(dts)
        max_dt = max(dts)
        min_dt = min(dts)
        
        print(f"Phase: {p:18s} | N={len(p_s):3d} unique samples | Total dt={dt_total:.3f}s (mean dt={mean_dt*1000:.1f}ms, min={min_dt*1000:.1f}ms, max={max_dt*1000:.1f}ms)")
        print(f"  Actual Delta TrueX    : {dx_actual:+.4f} m (from position states)")
        print(f"  Trapezoidal Int(Vx dt): {trap_vx:+.4f} m (Discrepancy with actual: {trap_vx - dx_actual:+.4f} m, Ratio: {trap_vx/dx_actual if dx_actual!=0 else float('nan'):.2f}x)")
        print(f"  Left-Riemann Int(Vx dt: {left_vx:+.4f} m")
        print(f"  Right-Riemann Int(Vx) : {right_vx:+.4f} m")
        print(f"  Logger Online Integral: {online_dx:+.4f} m")
        print(f"  Start Vx -> End Vx    : {p_s[0]['tvx']:+.4f} -> {p_s[-1]['tvx']:+.4f} m/s")

if __name__ == "__main__":
    csv1 = sys.argv[1] if len(sys.argv) > 1 else r"C:\Users\ymori\OneDrive - 東京理科大学\ドキュメント\ChatGPT\宇宙クラブ　ドローン\simulation_review\diagnostics_time_sync_20261022_212112.csv"
    csv2 = sys.argv[2] if len(sys.argv) > 2 else r"C:\Users\ymori\OneDrive - 東京理科大学\ドキュメント\ChatGPT\宇宙クラブ　ドローン\simulation_review\diagnostics_time_sync_20261022_212450.csv"
    analyze_dataset(csv1)
    print("\n\n")
    analyze_dataset(csv2)
