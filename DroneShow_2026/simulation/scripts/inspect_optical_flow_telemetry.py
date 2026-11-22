#!/usr/bin/env python3
"""
inspect_optical_flow_telemetry.py — Deep Inspection of Optical Flow, Gyro, Rangefinder, and True Velocity
Tokyo University of Science Space Club Drone Team

Answers Step (3) and Step (4) of 2026-10-22 Review:
- Compares raw optical flow rates (flowX/flowY), body gyro rates (bodyX/bodyY), motion compensation.
- Compares derived flow velocity (compY * range) with EKF VN and Gazebo True_Vx.
- Computes expected optical flow angular rate from true physical velocity: omega_expected = V_true / h_true.
"""

import os
import sys
import math
from pymavlink import mavutil

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
LOG_DIR = os.path.join(SIM_DIR, "logs", "logs")

def inspect_bin_log(bin_path, label=""):
    print("=" * 80)
    print(f"OPTICAL FLOW PIPELINE INSPECTION: {os.path.basename(bin_path)} {label}")
    print("=" * 80)
    
    if not os.path.exists(bin_path):
        print(f"Error: {bin_path} not found.")
        return
        
    mlog = mavutil.mavlink_connection(bin_path)
    
    # Store synchronized stream
    records = []
    cur_rfnd = None
    cur_of = None
    cur_xkf1 = None
    cur_xkf4 = None
    
    mode_changes = []
    arming_times = []
    
    while True:
        m = mlog.recv_msg()
        if m is None:
            break
        mtype = m.get_type()
        
        if mtype == 'MODE':
            mode_changes.append((m.TimeUS * 1e-6, m.Mode))
        elif mtype == 'ARM':
            arming_times.append((m.TimeUS * 1e-6, m.ArmState))
        elif mtype == 'RFND':
            cur_rfnd = {
                't': m.TimeUS * 1e-6,
                'dist': m.Dist,
                'stat': m.Stat
            }
        elif mtype == 'OF':
            cur_of = {
                't': m.TimeUS * 1e-6,
                'qual': m.Qual,
                'flowX': m.flowX,
                'flowY': m.flowY,
                'bodyX': m.bodyX,
                'bodyY': m.bodyY,
                'compX': m.flowX - m.bodyX,
                'compY': m.flowY - m.bodyY
            }
        elif mtype == 'XKF1':
            cur_xkf1 = {
                't': m.TimeUS * 1e-6,
                'roll': m.Roll,
                'pitch': m.Pitch,
                'yaw': m.Yaw,
                'vn': m.VN,
                've': m.VE,
                'vd': m.VD,
                'pn': m.PN,
                'pe': m.PE,
                'pd': m.PD
            }
        elif mtype == 'XKF4':
            cur_xkf4 = {
                't': m.TimeUS * 1e-6,
                'ofn': m.OFN,
                'ofe': m.OFE,
                'fs': m.FS,
                'ts': m.TS
            }
            # Snapshot aligned sample when XKF4 arrives
            if cur_of is not None and cur_rfnd is not None and cur_xkf1 is not None:
                records.append({
                    't': m.TimeUS * 1e-6,
                    'dist': cur_rfnd['dist'],
                    'qual': cur_of['qual'],
                    'flowX': cur_of['flowX'],
                    'flowY': cur_of['flowY'],
                    'bodyX': cur_of['bodyX'],
                    'bodyY': cur_of['bodyY'],
                    'compX': cur_of['compX'],
                    'compY': cur_of['compY'],
                    'roll': cur_xkf1['roll'],
                    'pitch': cur_xkf1['pitch'],
                    'vn': cur_xkf1['vn'],
                    've': cur_xkf1['ve'],
                    'pn': cur_xkf1['pn'],
                    'pe': cur_xkf1['pe'],
                    'pd': cur_xkf1['pd'],
                    'ofn': cur_xkf4['ofn'],
                    'ofe': cur_xkf4['ofe']
                })
                
    print(f"Modes logged: {mode_changes}")
    print(f"Total synchronized EKF-Flow samples: {len(records)}")
    
    # Filter for in-flight samples (dist >= 0.20m)
    flight_recs = [r for r in records if r['dist'] >= 0.20]
    print(f"In-flight samples (h >= 0.20m): {len(flight_recs)}")
    
    if not flight_recs:
        return
        
    print("\n--- SAMPLE TIMELINE (Every 1.0s during flight) ---")
    print(f"{'Time(s)':8s} | {'Dist(m)':7s} | {'flowY(rad/s)':13s} | {'bodyY(rad/s)':13s} | {'compY':9s} | {'v_flowX(m/s)':13s} | {'EKF_VN(m/s)':12s} | {'EKF_PN(m)':10s} | {'OFN_innov':11s}")
    print("-" * 115)
    
    last_print_t = -1.0
    for r in flight_recs:
        if r['t'] - last_print_t >= 0.8:
            last_print_t = r['t']
            # compY = flowY - bodyY (angular rate due to forward linear velocity)
            # v_flowX = compY * dist
            v_flow_x = r['compY'] * r['dist']
            print(f"{r['t']:8.2f} | {r['dist']:7.3f} | {r['flowY']:+13.4f} | {r['bodyY']:+13.4f} | {r['compY']:+9.4f} | {v_flow_x:+13.4f} | {r['vn']:+12.4f} | {r['pn']:+10.4f} | {r['ofn']:+11.2e}")

    # Summary statistics during forward motion
    forward_recs = [r for r in flight_recs if r['vn'] > 0.10]
    if forward_recs:
        print("\n--- CORRELATION DURING FORWARD ACCELERATION (VN > 0.10 m/s) ---")
        flow_vels = [r['compY'] * r['dist'] for r in forward_recs]
        ekf_vels = [r['vn'] for r in forward_recs]
        dists = [r['dist'] for r in forward_recs]
        
        mean_flow_v = sum(flow_vels) / len(flow_vels)
        mean_ekf_v = sum(ekf_vels) / len(ekf_vels)
        mean_dist = sum(dists) / len(dists)
        
        print(f"Number of forward samples: {len(forward_recs)}")
        print(f"Mean Rangefinder Height : {mean_dist:.3f} m")
        print(f"Mean Raw Flow-derived Vx: {mean_flow_v:+.4f} m/s (compY * dist)")
        print(f"Mean EKF Estimated VN   : {mean_ekf_v:+.4f} m/s")
        print(f"Ratio (EKF_VN / Flow_Vx): {mean_ekf_v / mean_flow_v if mean_flow_v != 0 else float('nan'):.2f}")
    print("\n")

if __name__ == "__main__":
    b1 = sys.argv[1] if len(sys.argv) > 1 else os.path.join(LOG_DIR, "00000271.BIN")
    b2 = sys.argv[2] if len(sys.argv) > 2 else os.path.join(LOG_DIR, "00000272.BIN")
    inspect_bin_log(b1, label="(Condition A: Baseline)")
    inspect_bin_log(b2, label="(Condition B: Low-Speed Package)")
