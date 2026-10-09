import numpy as np

vertices = []
with open("models/ntm_drone/meshes/ntm_frame.stl", "r", errors="ignore") as f:
    for line in f:
        line = line.strip()
        if line.startswith("vertex"):
            parts = line.split()
            vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])

v = np.array(vertices)
# Check points near center (|X| < 20mm, |Y| < 20mm)
center_pts = v[(np.abs(v[:,0]) < 20) & (np.abs(v[:,1]) < 20)]
print(f"Points within 20mm of center: {len(center_pts)}")
if len(center_pts) > 0:
    print(f"Z range at center: {center_pts[:,2].min():.2f} to {center_pts[:,2].max():.2f} mm")
