import re

path = "/usr/local/share/ardupilot_gazebo/models/iris_with_standoffs/meshes/iris_prop_ccw.dae"
with open(path) as f:
    text = f.read()

# Look for float_array
match = re.search(r'<float_array[^>]*>([^<]+)</float_array>', text)
if match:
    floats = [float(x) for x in match.group(1).split()]
    xs = floats[0::3]
    ys = floats[1::3]
    zs = floats[2::3]
    print(f"X: {min(xs):.4f} to {max(xs):.4f} (span: {max(xs)-min(xs):.4f} m = {(max(xs)-min(xs))/0.0254:.2f} in)")
    print(f"Y: {min(ys):.4f} to {max(ys):.4f} (span: {max(ys)-min(ys):.4f} m = {(max(ys)-min(ys))/0.0254:.2f} in)")
    print(f"Z: {min(zs):.4f} to {max(zs):.4f} (span: {max(zs)-min(zs):.4f} m)")
