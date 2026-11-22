import pandas as pd
import numpy as np

csv_path = r"C:\Users\ymori\OneDrive - 東京理科大学\ドキュメント\ChatGPT\宇宙クラブ　ドローン\simulation_review\diagnostics_guided_acceptance_20261022_205053.csv"
df = pd.read_csv(csv_path)

for phase in ["HOVER_INITIAL", "MOVE_FORWARD", "HOVER_MID", "MOVE_BACKWARD", "HOVER_FINAL"]:
    p_df = df[df["Phase"] == phase].copy()
    if len(p_df) < 2:
        continue
    dt = p_df["Time_s"].diff()
    int_est_vx = (p_df["Est_Vx_mps"] * dt).sum()
    int_true_vx = (p_df["True_Vx_mps"] * dt).sum()
    pos_diff_est = p_df["Est_RelX_m"].iloc[-1] - p_df["Est_RelX_m"].iloc[0]
    pos_diff_true = p_df["True_RelX_m"].iloc[-1] - p_df["True_RelX_m"].iloc[0]
    dur = p_df["Time_s"].iloc[-1] - p_df["Time_s"].iloc[0]
    
    print(f"=== Phase: {phase:<15} (Dur={dur:.2f}s) ===")
    print(f"  Est Pos Diff:  {pos_diff_est:+.4f} m | Int(Est_Vx dt):  {int_est_vx:+.4f} m | Ratio (Pos/Int): {pos_diff_est/int_est_vx if abs(int_est_vx)>1e-4 else float('nan'):.3f}")
    print(f"  True Pos Diff: {pos_diff_true:+.4f} m | Int(True_Vx dt): {int_true_vx:+.4f} m | Ratio (Pos/Int): {pos_diff_true/int_true_vx if abs(int_true_vx)>1e-4 else float('nan'):.3f}")
