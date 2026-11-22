import pandas as pd
import subprocess

# Read valid CSV
df = pd.read_csv(r"C:\Users\ymori\Box\宇宙クラブ\ドローン\Spaceclub_drone_show\DroneShow_2026\gcs\flight_logs\droneshow_sim_step1_20261022_152316.csv")

# Create Fault CSV 1: Mid-air disarm (alt = 0.40m when disarming)
df_midair = df.copy()
# Make disarm happen at row 240 where alt is 0.31m
df_midair.loc[240:, "Armed"] = 0
df_midair.to_csv("test_midair_disarm.csv", index=False)

# Create Fault CSV 2: Missing phase (skip MOVE_BACKWARD)
df_skip = df[df["Pattern"] != "Step1:MOVE_BACKWARD"].copy()
df_skip.to_csv("test_skip_phase.csv", index=False)

# Create Fault CSV 3: Attitude roll spike (Roll = 26.0 deg)
df_roll = df.copy()
df_roll.loc[100, "Roll_deg"] = 26.5
df_roll.to_csv("test_roll_spike.csv", index=False)

print("Created fault injection CSVs.")
