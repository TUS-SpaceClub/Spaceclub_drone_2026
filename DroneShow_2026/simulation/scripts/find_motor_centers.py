import numpy as np

vertices = []
with open("models/ntm_drone/meshes/ntm_frame.stl", "r", errors="ignore") as f:
    for line in f:
        line = line.strip()
        if line.startswith("vertex"):
            parts = line.split()
            vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])

v = np.array(vertices)

# In each quadrant, the motor mount is around radius > 140mm (0.14m)
for name, q_cond in [
    ("Rotor 0 (Front Right)", (v[:,0] > 0) & (v[:,1] < 0)),
    ("Rotor 1 (Rear Left)",   (v[:,0] < 0) & (v[:,1] > 0)),
    ("Rotor 2 (Front Left)",  (v[:,0] > 0) & (v[:,1] > 0)),
    ("Rotor 3 (Rear Right)",  (v[:,0] < 0) & (v[:,1] < 0)),
]:
    qv = v[q_cond]
    # distance from origin in XY
    r = np.sqrt(qv[:,0]**2 + qv[:,1]**2)
    # The motor mount pad is near max radius
    max_r = np.max(r)
    pad = qv[r > max_r - 25.0]
    # center of the pad in XY
    center_x = (np.min(pad[:,0]) + np.max(pad[:,0])) / 2.0
    center_y = (np.min(pad[:,1]) + np.max(pad[:,1])) / 2.0
    center_z = np.max(pad[:,2])
    print(f"{name}: Center X={center_x:.3f} mm, Y={center_y:.3f} mm, Top Z={center_z:.3f} mm")
    print(f"   In meters: pose: {center_x/1000.0:.4f} {center_y/1000.0:.4f} {center_z/1000.0 + 0.01:.4f}")
