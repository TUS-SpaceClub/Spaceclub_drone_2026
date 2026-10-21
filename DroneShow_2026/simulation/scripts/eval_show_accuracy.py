import pandas as pd
import numpy as np

df = pd.read_csv(r'C:\Users\ymori\Box\宇宙クラブ\ドローン\Spaceclub_drone_show\DroneShow_2026\simulation\logs\drone_show_telemetry.csv')

active = df[df['t_show_s'] >= 0].copy()
horiz_err = np.sqrt((active['x'] - active['x_sp'])**2 + (active['y'] - active['y_sp'])**2)
alt_err = np.abs(active['z'] - active['z_sp'])

print(f"Total samples: {len(active)}")
print(f"Total flight duration: {active['t_show_s'].max():.2f} s")
print(f"Horizontal Tracking Error (RMSE): {np.sqrt(np.mean(horiz_err**2)):.3f} m")
print(f"Horizontal Tracking Error (Mean): {horiz_err.mean():.3f} m, Max: {horiz_err.max():.3f} m")
print(f"Vertical Tracking Error (RMSE): {np.sqrt(np.mean(alt_err**2)):.3f} m")
print(f"Vertical Tracking Error (Mean): {alt_err.mean():.3f} m, Max: {alt_err.max():.3f} m")
print(f"Roll max: {active['roll_deg'].abs().max():.2f} deg, mean: {active['roll_deg'].abs().mean():.2f} deg")
print(f"Pitch max: {active['pitch_deg'].abs().max():.2f} deg, mean: {active['pitch_deg'].abs().mean():.2f} deg")
print(f"Max distance from origin (radius): {np.sqrt(active['x']**2 + active['y']**2).max():.3f} m")
print(f"Altitude min: {active['z'].min():.3f} m, max: {active['z'].max():.3f} m")
print(f"Min rangefinder at touchdown: {active['rangefinder_m'].min():.3f} m")
print(f"Final armed status: {active['armed'].iloc[-1]}")

print("\n--- Per Act Breakdown ---")
for act in active['act_title'].unique():
    group = active[active['act_title'] == act]
    h_err = np.sqrt((group['x'] - group['x_sp'])**2 + (group['y'] - group['y_sp'])**2)
    z_err = np.abs(group['z'] - group['z_sp'])
    t_start = group['t_show_s'].min()
    t_end = group['t_show_s'].max()
    max_tilt = max(group['roll_deg'].abs().max(), group['pitch_deg'].abs().max())
    print(f"Act: {act}")
    print(f"  Time: {t_start:.1f}s - {t_end:.1f}s (duration: {t_end - t_start:.1f}s)")
    print(f"  H_RMSE: {np.sqrt(np.mean(h_err**2)):.3f} m, Max H_Err: {h_err.max():.3f} m")
    print(f"  Z_RMSE: {np.sqrt(np.mean(z_err**2)):.3f} m, Max Z_Err: {z_err.max():.3f} m")
    print(f"  Max Tilt: {max_tilt:.1f} deg")
