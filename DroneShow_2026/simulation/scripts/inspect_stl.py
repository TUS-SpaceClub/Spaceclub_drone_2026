import numpy as np

# Let's find extremal regions in four quadrants
vertices = []
with open("models/ntm_drone/meshes/ntm_frame.stl", "r", errors="ignore") as f:
    for line in f:
        line = line.strip()
        if line.startswith("vertex"):
            parts = line.split()
            vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])

v = np.array(vertices)
# Find max distance points from center in each quadrant
# Q1: X>0, Y>0
# Q2: X<0, Y>0
# Q3: X>0, Y<0
# Q4: X<0, Y<0
for name, cond in [
    ("Front Right (X>0, Y<0)", (v[:,0]>50) & (v[:,1]<-50)),
    ("Rear Left (X<0, Y>0)", (v[:,0]<-50) & (v[:,1]>50)),
    ("Front Left (X>0, Y>0)", (v[:,0]>50) & (v[:,1]>50)),
    ("Rear Right (X<0, Y<0)", (v[:,0]<-50) & (v[:,1]<-50)),
]:
    subset = v[cond]
    # find highest z points or centroid of motor arm tip
    r2 = subset[:,0]**2 + subset[:,1]**2
    far_points = subset[r2 > np.percentile(r2, 95)]
    mean_pos = far_points.mean(axis=0)
    print(f"{name}: mean of arm tip: X={mean_pos[0]:.2f}mm, Y={mean_pos[1]:.2f}mm, Z={mean_pos[2]:.2f}mm")
