import re

sdf_path = "/home/ymori/ntm_drone_sim/models/ntm_drone/model.sdf"
with open(sdf_path, "r") as f:
    content = f.read()

# 1. Update inertial of base_link
old_inertial = """      <inertial>
        <pose>0 0.0161 0.005 0 0 0</pose>
        <mass>0.2584</mass>
        <inertia>
          <ixx>0.00100</ixx>
          <ixy>0.0</ixy>
          <ixz>0.0</ixz>
          <iyy>0.00100</iyy>
          <iyz>0.0</iyz>
          <izz>0.00180</izz>
        </inertia>
      </inertial>"""

new_inertial = """      <!-- Base mass 0.2634 kg + 4 rotors (4 * 0.0035 kg) = 0.2774 kg (277.40g exact) -->
      <!-- Inertial pose Y = +0.015797m yields total model CG Y = +0.0150m (+15.0mm exact) -->
      <inertial>
        <pose>0 0.015797 0.00491 0 0 0</pose>
        <mass>0.2634</mass>
        <inertia>
          <ixx>0.00100</ixx>
          <ixy>0.0</ixy>
          <ixz>0.0</ixz>
          <iyy>0.00100</iyy>
          <iyz>0.0</iyz>
          <izz>0.00180</izz>
        </inertia>
      </inertial>"""

assert old_inertial in content, "old_inertial not found!"
content = content.replace(old_inertial, new_inertial)

# 2. Add sensors directly inside base_link before </link>
sensors_to_add = """
      <!-- ==================================================================== -->
      <!-- Sensors directly mounted on base_link (Zero constraint jitter)      -->
      <!-- ==================================================================== -->
      <!-- IMU Sensor (Orientation matches ArduPilot NED convention) -->
      <sensor name="imu_sensor" type="imu">
        <gz_frame_id>base_link</gz_frame_id>
        <pose degrees="true">0 0 0 180 0 0</pose>
        <always_on>1</always_on>
        <update_rate>1000.0</update_rate>
      </sensor>

      <!-- Downward Optical Flow Camera Sensor (PMW3901 Equivalent) -->
      <sensor name="flow_camera" type="camera">
        <!-- Pitch 90 deg points camera straight down (-Z body / towards ground) -->
        <pose degrees="true">0 0 -0.020 0 90 0</pose>
        <always_on>1</always_on>
        <update_rate>50</update_rate>
        <topic>flow_camera</topic>
        <camera>
          <horizontal_fov>1.047</horizontal_fov>
          <image>
            <width>64</width>
            <height>64</height>
            <format>R8G8B8</format>
          </image>
          <clip>
            <near>0.02</near>
            <far>10.0</far>
          </clip>
        </camera>
      </sensor>

      <!-- Downward LiDAR Rangefinder Sensor (VL53L0X Equivalent) -->
      <sensor name="lidar" type="gpu_lidar">
        <!-- Pitch 90 deg points laser beam straight down -->
        <pose degrees="true">0 0 -0.020 0 90 0</pose>
        <always_on>1</always_on>
        <update_rate>50</update_rate>
        <topic>lidar</topic>
        <lidar>
          <scan>
            <horizontal>
              <samples>1</samples>
              <resolution>1</resolution>
              <min_angle>0</min_angle>
              <max_angle>0</max_angle>
            </horizontal>
            <vertical>
              <samples>1</samples>
              <resolution>1</resolution>
              <min_angle>0</min_angle>
              <max_angle>0</max_angle>
            </vertical>
          </scan>
          <range>
            <min>0.02</min>
            <max>4.00</max>
            <resolution>0.001</resolution>
          </range>
        </lidar>
      </sensor>
    </link>"""

# Match the end of base_link
content = content.replace("        </surface>\n      </collision>\n    </link>", "        </surface>\n      </collision>" + sensors_to_add)

# 3. Remove imu_link and imu_joint block
imu_block_pattern = r"    <!-- =+\s*-->\s*<!-- IMU Link & Sensor.*?<!-- =+\s*-->\s*<!-- 4 Rotors"
match = re.search(imu_block_pattern, content, re.DOTALL)
assert match, "IMU block pattern not matched!"
content = content[:match.start()] + "    <!-- ==================================================================== -->\n    <!-- 4 Rotors" + content[match.end():]

# 4. Remove matek_3901_l0x_link and sensor_mount_joint block
matek_block_pattern = r"    <!-- =+\s*-->\s*<!-- MATEKSYS 3901-L0X Sensor Suite Link.*?<!-- =+\s*-->\s*<!-- System Plugins"
match2 = re.search(matek_block_pattern, content, re.DOTALL)
assert match2, "Matek block pattern not matched!"
content = content[:match2.start()] + "    <!-- ==================================================================== -->\n    <!-- System Plugins" + content[match2.end():]

# 5. Update imuName in ArduPilotPlugin
content = content.replace("<imuName>imu_link::imu_sensor</imuName>", "<imuName>base_link::imu_sensor</imuName>")

with open(sdf_path, "w") as f:
    f.write(content)

print("Updated model.sdf successfully!")
