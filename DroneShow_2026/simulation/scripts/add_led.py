with open('/home/ymori/ntm_drone_sim/models/ntm_drone/model.sdf', 'r') as f:
    text = f.read()

if 'drone_show_led_visual' not in text:
    led = '''
      <!-- Drone Show RGB LED Module -->
      <visual name="drone_show_led_visual">
        <pose>0 0 -0.045 0 0 0</pose>
        <geometry>
          <sphere>
            <radius>0.022</radius>
          </sphere>
        </geometry>
        <material>
          <ambient>0.0 0.0 0.0 1.0</ambient>
          <diffuse>0.1 0.1 0.1 1.0</diffuse>
          <specular>0.8 0.8 0.8 1.0</specular>
          <emissive>0.0 0.0 0.0 1.0</emissive>
        </material>
      </visual>
      <light type="point" name="drone_show_led_light">
        <pose>0 0 -0.045 0 0 0</pose>
        <diffuse>0.0 0.0 0.0 1.0</diffuse>
        <specular>0.0 0.0 0.0 1.0</specular>
        <attenuation>
          <range>8.0</range>
          <constant>0.2</constant>
          <linear>0.05</linear>
          <quadratic>0.01</quadratic>
        </attenuation>
        <cast_shadows>false</cast_shadows>
      </light>
'''
    idx = text.find('    </link>')
    text = text[:idx]+led+text[idx:]
    with open('/home/ymori/ntm_drone_sim/models/ntm_drone/model.sdf', 'w') as f:
        f.write(text)
    print('LED Successfully Added')
else:
    print('LED Already Present')
