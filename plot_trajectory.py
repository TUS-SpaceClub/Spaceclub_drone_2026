import pandas as pd
import matplotlib.pyplot as plt
import os
import glob

def main():
    log_dir = "flight_logs"
    if not os.path.exists(log_dir):
        print("フライトログが見つかりません。GUIを一度実行してログを作成してください。")
        return
        
    csv_files = glob.glob(os.path.join(log_dir, "*.csv"))
    if not csv_files:
        print("CSVファイルが見つかりません。")
        return
        
    latest_csv = max(csv_files, key=os.path.getmtime)
    print(f"最新のログを読み込んでいます: {latest_csv}")
    
    try:
        df = pd.read_csv(latest_csv)
    except Exception as e:
        print(f"読み込みエラー: {e}")
        return

    # Create figure
    plt.figure(figsize=(7, 10))
    
    # Draw field boundaries (Rotated map: X=0..30, Y=0..42)
    plt.plot([0, 30, 30, 0, 0], [0, 0, 42, 42, 0], 'k-', lw=2)
    
    # Marginal areas
    plt.fill_between([0, 30], 40, 42, color='gray', alpha=0.3, label='Marginal')
    plt.fill_between([0, 30], 0, 2, color='gray', alpha=0.3)
    
    # Target Circle
    circle = plt.Circle((15, 21), 7, color='green', fill=False, linestyle='--', lw=2)
    plt.gca().add_patch(circle)
    
    # Takeoff runway
    plt.plot([12.5, 12.5, 13.5, 13.5, 12.5], [32, 41, 41, 32, 32], 'r-', lw=2, label='Takeoff Runway')
    
    # Plot Trajectory (Armed only)
    armed_df = df[df['Armed'] == 1]
    if not armed_df.empty:
        # Convert Drone NED back to Rotated Map
        map_x = 13.0 + armed_df['Rel_Y_m']
        map_y = 36.5 - armed_df['Rel_X_m']
        
        plt.plot(map_x, map_y, 'b-', alpha=0.7, lw=2, label='Flight Path')
        plt.plot(map_x.iloc[0], map_y.iloc[0], 'go', markersize=8, label='Start (Armed)')
        plt.plot(map_x.iloc[-1], map_y.iloc[-1], 'ro', markersize=8, label='End (Disarmed)')

    plt.xlim(-2, 32)
    plt.ylim(44, -2) # Inverted Y so 0 is top
    plt.gca().set_aspect('equal', adjustable='box')
    plt.grid(True, linestyle=':')
    plt.title(f"Flight Trajectory: {os.path.basename(latest_csv)}")
    plt.legend()
    plt.show()

if __name__ == "__main__":
    main()
