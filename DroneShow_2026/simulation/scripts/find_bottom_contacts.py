import numpy as np

vertices = []
with open("models/ntm_drone/meshes/ntm_frame.stl", "r", errors="ignore") as f:
    for line in f:
        line = line.strip()
        if line.startswith("vertex"):
            parts = line.split()
            vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])

v = np.array(vertices)
min_z = np.min(v[:,2])
bottom_points = v[v[:,2] < min_z + 2.0]
print(f"Min Z: {min_z:.3f} mm")
print(f"Number of bottom points: {len(bottom_points)}")
# Find clusters in XY
for q, (cx, cy) in enumerate([(1, -1), (-1, 1), (1, 1), (-1, -1)]):
    cond = (bottom_points[:,0]*cx > 0) & (bottom_points[:,1]*cy > 0)
    subset = bottom_points[cond]
    if len(subset) > 0:
        print(f"Quadrant (cx={cx}, cy={cy}): mean=({subset[:,0].mean():.2f}, {subset[:,1].mean():.2f}, {subset[:,2].mean():.2f}) mm")
        print(f"   max extents: X=[{subset[:,0].min():.1f}, {subset[:,0].max():.1f}], Y=[{subset[:,1].min():.1f}, {subset[:,1].max():.1f}]")
