import xml.etree.ElementTree as ET

tree = ET.parse('/home/ymori/ntm_drone_sim/models/ntm_drone/model.sdf')
root = tree.getroot()
model = root.find('model')

print("--- ROTOR LINKS ---")
for link in model.findall('link'):
    name = link.get('name')
    if 'rotor' in name:
        pose = link.find('pose').text if link.find('pose') is not None else 'no_pose'
        print(f"{name:10s}: pose={pose}")

print("\n--- LIFT DRAG PLUGINS ---")
for plugin in model.findall('plugin'):
    if plugin.get('name') == 'gz::sim::systems::LiftDrag':
        link_name = plugin.find('link_name').text
        fwd = plugin.find('forward').text
        up = plugin.find('upward').text
        cp = plugin.find('cp').text
        cla = plugin.find('cla').text
        a0 = plugin.find('a0').text
        print(f"LiftDrag on {link_name:10s}: cp={cp:12s} fwd={fwd:10s} up={up:8s} a0={a0} cla={cla}")

print("\n--- ARDUPILOTPLUGIN CONTROLS ---")
for plugin in model.findall('plugin'):
    if 'ArduPilot' in plugin.get('name'):
        for ctrl in plugin.findall('control'):
            ch = ctrl.get('channel')
            jname = ctrl.find('jointName').text
            mult = ctrl.find('multiplier').text
            smin = ctrl.find('servo_min').text
            smax = ctrl.find('servo_max').text
            print(f"Channel {ch}: joint={jname:15s} mult={mult:8s} min={smin} max={smax}")
