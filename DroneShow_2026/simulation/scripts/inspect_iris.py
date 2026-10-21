import xml.etree.ElementTree as ET

tree = ET.parse('/usr/local/share/ardupilot_gazebo/models/iris_with_ardupilot/model.sdf')
root = tree.getroot()
model = root.find('model')

print("--- IRIS ROTOR LINKS ---")
for link in model.findall('link'):
    name = link.get('name')
    if 'rotor' in name:
        pose = link.find('pose').text if link.find('pose') is not None else 'no_pose'
        print(f"{name:10s}: pose={pose}")

print("\n--- IRIS LIFT DRAG PLUGINS ---")
for plugin in model.findall('plugin'):
    if plugin.get('name') == 'gz::sim::systems::LiftDrag':
        link_name = plugin.find('link_name').text
        fwd = plugin.find('forward').text
        up = plugin.find('upward').text
        cp = plugin.find('cp').text
        cla = plugin.find('cla').text
        a0 = plugin.find('a0').text
        print(f"LiftDrag on {link_name:10s}: cp={cp:12s} fwd={fwd:10s} up={up:8s} a0={a0} cla={cla}")

print("\n--- IRIS ARDUPILOTPLUGIN CONTROLS ---")
for plugin in model.findall('plugin'):
    if 'ArduPilot' in plugin.get('name'):
        for ctrl in plugin.findall('control'):
            ch = ctrl.get('channel')
            jname = ctrl.find('jointName').text
            mult = ctrl.find('multiplier').text
            smin = ctrl.find('servo_min').text if ctrl.find('servo_min') is not None else 'default'
            smax = ctrl.find('servo_max').text if ctrl.find('servo_max') is not None else 'default'
            print(f"Channel {ch}: joint={jname:35s} mult={mult:8s} min={smin} max={smax}")
