import xml.etree.ElementTree as ET
import sys

def verify_model(sdf_path):
    print("==========================================================")
    print("  NTM Drone SDF Specification Verification")
    print("==========================================================")
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    model = root.find("model")
    assert model is not None, "Root does not contain <model> element!"
    print(f"Model name: {model.get('name')}")

    # 1. Verify NO iris.dae in visuals
    visual_uris = []
    for visual in model.iter("visual"):
        uri = visual.find(".//uri")
        if uri is not None and uri.text:
            visual_uris.append(uri.text)

    print(f"Found visual URIs: {visual_uris}")
    iris_dae_found = any("iris.dae" in u for u in visual_uris)
    assert not iris_dae_found, "FAIL: iris.dae is still referenced in visuals!"
    print("[PASS] iris.dae is completely eliminated from visuals!")

    frame_stl_found = any("ntm_frame.stl" in u for u in visual_uris)
    assert frame_stl_found, "FAIL: ntm_frame.stl is NOT found in visuals!"
    print("[PASS] ntm_frame.stl is present in visuals!")

    prop_found = any("iris_prop" in u for u in visual_uris)
    assert prop_found, "FAIL: Propeller visuals not found!"
    print("[PASS] Propeller visuals are present!")

    # Check prop scales
    scales = [v.find(".//scale").text for v in model.iter("visual") if v.find(".//scale") is not None]
    print(f"Mesh scales: {scales}")

    # 2. Total mass and Center of Gravity
    total_mass = 0.0
    weighted_y = 0.0
    weighted_x = 0.0
    weighted_z = 0.0

    links = model.findall("link")
    print(f"\nLinks found ({len(links)}):")
    for link in links:
        name = link.get("name")
        inertial = link.find("inertial")
        link_pose_str = link.find("pose")
        link_x, link_y, link_z = 0.0, 0.0, 0.0
        if link_pose_str is not None and link_pose_str.text:
            parts = [float(p) for p in link_pose_str.text.split()]
            link_x, link_y, link_z = parts[0], parts[1], parts[2]

        if inertial is not None:
            mass_el = inertial.find("mass")
            mass = float(mass_el.text) if mass_el is not None else 0.0
            pose_el = inertial.find("pose")
            in_x, in_y, in_z = 0.0, 0.0, 0.0
            if pose_el is not None and pose_el.text:
                p_parts = [float(p) for p in pose_el.text.split()]
                in_x, in_y, in_z = p_parts[0], p_parts[1], p_parts[2]

            cg_x = link_x + in_x
            cg_y = link_y + in_y
            cg_z = link_z + in_z

            total_mass += mass
            weighted_x += mass * cg_x
            weighted_y += mass * cg_y
            weighted_z += mass * cg_z
            print(f"  - {name:20s}: mass = {mass*1000.0:6.2f}g, CG = ({cg_x*1000.0:6.2f}, {cg_y*1000.0:6.2f}, {cg_z*1000.0:6.2f}) mm")

    cg_x_total = weighted_x / total_mass
    cg_y_total = weighted_y / total_mass
    cg_z_total = weighted_z / total_mass

    print("\n----------------------------------------------------------")
    print(f"Total Drone Mass        : {total_mass*1000.0:.2f} g (Target: 277.4g ± 15g)")
    print(f"Center of Gravity (CG)  : X={cg_x_total*1000.0:.2f}mm, Y={cg_y_total*1000.0:.2f}mm, Z={cg_z_total*1000.0:.2f}mm")
    print(f"CG Y Offset             : {cg_y_total*1000.0:.2f} mm (Target: +15.0mm)")
    print("----------------------------------------------------------")

    assert abs(total_mass * 1000.0 - 277.4) <= 15.0, f"Mass {total_mass*1000.0}g not within ±15g of 277.4g!"
    assert abs(cg_y_total * 1000.0 - 15.0) <= 2.0, f"CG Y offset {cg_y_total*1000.0}mm not close to +15.0mm!"
    print("[PASS] Mass and CG offset meet all acceptance criteria!")

if __name__ == "__main__":
    verify_model("/home/ymori/ntm_drone_sim/models/ntm_drone/model.sdf")
