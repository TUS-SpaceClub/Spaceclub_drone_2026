import re

with open("models/ntm_drone/model.sdf") as f:
    text = f.read()

print("--- Rotor Links ---")
for m in re.finditer(r'<link name=.(rotor_\d+).>.*?<pose.*?>(.*?)</pose>', text, re.DOTALL):
    print(f"{m.group(1)}: pose = {m.group(2).strip()}")

print("\n--- Joint Poses ---")
for m in re.finditer(r'<joint name=.(rotor_\d+_joint).>.*?<pose.*?>(.*?)</pose>', text, re.DOTALL):
    print(f"{m.group(1)}: pose = {m.group(2).strip()}")

print("\n--- Plugin Motor Controls ---")
for m in re.finditer(r'<control channel=.(\d+).>.*?<jointName>(.*?)</jointName>.*?<multiplier>(.*?)</multiplier>', text, re.DOTALL):
    print(f"Channel {m.group(1)} -> Joint: {m.group(2).strip()}, Multiplier: {m.group(3).strip()}")
