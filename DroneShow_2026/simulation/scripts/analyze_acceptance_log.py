import pandas as pd
import numpy as np

csv_path = r"C:\Users\ymori\OneDrive - 東京理科大学\ドキュメント\ChatGPT\宇宙クラブ　ドローン\simulation_review\diagnostics_guided_acceptance_20261022_205053.csv"
df = pd.read_csv(csv_path)

print("=== PHASES SUMMARY ===")
for phase, group in df.groupby("Phase", sort=False):
    t_start = group["Time_s"].iloc[0]
    t_end = group["Time_s"].iloc[-1]
    dur = t_end - t_start
    print(f"Phase: {phase:<22} Duration: {dur:5.2f}s | Rows: {len(group)}")
    print(f"   CmdX: [{group['Cmd_Target_X'].min():.3f}, {group['Cmd_Target_X'].max():.3f}] | FC_TargetX: [{group['FC_Target_X'].min():.3f}, {group['FC_Target_X'].max():.3f}]")
    print(f"   EstX: [{group['Est_RelX_m'].min():+.3f}, {group['Est_RelX_m'].max():+.3f}] | TrueX: [{group['True_RelX_m'].min():+.3f}, {group['True_RelX_m'].max():+.3f}]")
    print(f"   EstVx: [{group['Est_Vx_mps'].min():+.3f}, {group['Est_Vx_mps'].max():+.3f}] | TrueVx: [{group['True_Vx_mps'].min():+.3f}, {group['True_Vx_mps'].max():+.3f}]")
    print(f"   NavPitch: [{group['Nav_Pitch_deg'].min():+.2f}, {group['Nav_Pitch_deg'].max():+.2f}] | EstPitch: [{group['Est_Pitch_deg'].min():+.2f}, {group['Est_Pitch_deg'].max():+.2f}] | TruePitch: [{group['True_Pitch_deg'].min():+.2f}, {group['True_Pitch_deg'].max():+.2f}]")
    print(f"   EstRoll:  [{group['Est_Roll_deg'].min():+.2f}, {group['Est_Roll_deg'].max():+.2f}] | TrueRoll:  [{group['True_Roll_deg'].min():+.2f}, {group['True_Roll_deg'].max():+.2f}]")
    print(f"   EstY: [{group['Est_RelY_m'].min():+.3f}, {group['Est_RelY_m'].max():+.3f}] | TrueY: [{group['True_RelY_m'].min():+.3f}, {group['True_RelY_m'].max():+.3f}]")
    print(f"   Lidar: [{group['Lidar_Dist_cm'].min():.1f}, {group['Lidar_Dist_cm'].max():.1f}]cm | FlowQ: [{group['Flow_Qual'].min()}, {group['Flow_Qual'].max()}]")
    print()

print("=== DETAILED CORRELATION DURING MOVE_FORWARD ===")
mf = df[df["Phase"] == "MOVE_FORWARD"]
corr_vx = mf["Est_Vx_mps"].corr(mf["True_Vx_mps"])
corr_vy = mf["Est_Vy_mps"].corr(mf["True_Vy_mps"])
corr_x = mf["Est_RelX_m"].corr(mf["True_RelX_m"])
print(f"Correlation Est_Vx vs True_Vx: {corr_vx:.4f}")
print(f"Correlation Est_Vy vs True_Vy: {corr_vy:.4f}")
print(f"Correlation Est_RelX vs True_RelX: {corr_x:.4f}")

print("\n=== SAMPLE ROWS DURING MOVE_FORWARD ===")
cols = ["Time_s", "Phase", "Cmd_Target_X", "FC_Target_X", "Nav_Pitch_deg", "Est_Pitch_deg", "True_Pitch_deg", "Est_Vx_mps", "True_Vx_mps", "Est_RelX_m", "True_RelX_m"]
print(mf[cols].iloc[::25].to_string())

print("\n=== SAMPLE ROWS DURING MOVE_BACKWARD ===")
mb = df[df["Phase"] == "MOVE_BACKWARD"]
print(mb[cols].iloc[::25].to_string())

print("\n=== CUMULATIVE VELOCITY VS POSITION ===")
flight = df[df["Phase"].isin(["HOVER_INITIAL", "MOVE_FORWARD", "HOVER_MID", "MOVE_BACKWARD", "HOVER_FINAL"])].copy()
flight["dt"] = flight["Time_s"].diff().fillna(0)
flight["cum_est_vx"] = (flight["Est_Vx_mps"] * flight["dt"]).cumsum()
flight["cum_true_vx"] = (flight["True_Vx_mps"] * flight["dt"]).cumsum()

for p in ["HOVER_INITIAL", "MOVE_FORWARD", "HOVER_MID", "MOVE_BACKWARD", "HOVER_FINAL"]:
    p_end = flight[flight["Phase"] == p].iloc[-1]
    print(f"End of {p:<15}: CumEstVx={p_end['cum_est_vx']:+.3f}m | EstRelX={p_end['Est_RelX_m']:+.3f}m | CumTrueVx={p_end['cum_true_vx']:+.3f}m | TrueRelX={p_end['True_RelX_m']:+.3f}m")
