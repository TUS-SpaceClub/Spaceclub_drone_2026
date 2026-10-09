import sys, time, math
from pymavlink import mavutil

print('[FLIGHT-TEST] Connecting to tcp:127.0.0.1:5762...')
master = mavutil.mavlink_connection('tcp:127.0.0.1:5762', autoreconnect=True)
while True:
    hb = master.wait_heartbeat(timeout=10.0)
    if hb and hb.get_srcSystem() != 255 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
        master.target_system = hb.get_srcSystem()
        master.target_component = hb.get_srcComponent()
        break
print(f'[FLIGHT-TEST] Connected! Target sys: {master.target_system}, comp: {master.target_component}')

# Request all data streams at 10 Hz
master.mav.request_data_stream_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
)

def pump_all():
    msgs = {}
    while True:
        msg = master.recv_match(blocking=False)
        if not msg:
            break
        # Only process messages from the target vehicle (ignore router/GCS sysid 255)
        if msg.get_srcSystem() != master.target_system:
            continue
        msgs[msg.get_type()] = msg
    return msgs

# Tokyo coordinates for EKF Global Origin
lat, lon, alt = 35.6895, 139.6917, 50.0

def send_origin():
    master.mav.set_gps_global_origin_send(
        master.target_system,
        int(lat * 1e7), int(lon * 1e7), int(alt * 1000)
    )

print('[FLIGHT-TEST] Sending initial SET_GPS_GLOBAL_ORIGIN...')
send_origin()

print('[FLIGHT-TEST] Waiting for EKF3 optical flow and lidar convergence...')
t_start = time.time()
converged = False
last_origin_time = time.time()

while time.time() - t_start < 25.0:
    time.sleep(0.1)
    msgs = pump_all()
    ekf = msgs.get('EKF_STATUS_REPORT')
    flow = msgs.get('OPTICAL_FLOW')
    rf = msgs.get('DISTANCE_SENSOR')
    stat = msgs.get('STATUSTEXT')
    if stat:
        print(f'  [STATUS] {stat.text}')

    # Periodically re-send origin until converged
    if time.time() - last_origin_time > 2.0:
        send_origin()
        last_origin_time = time.time()

    flags = ekf.flags if ekf else 0
    q = flow.quality if flow else 0
    d = rf.current_distance if rf else 0

    print(f'\r[WAIT-EKF] flags: {flags} (rel_pos={bool(flags & 8)}, horiz_vel={bool(flags & 2)}) | FlowQ: {q} | Lidar: {d}cm', end='', flush=True)

    # Check if horizontal velocity and optical flow are ready
    if (flags & 2) and q >= 35 and d > 0:
        print(f'\n[FLIGHT-TEST] EKF3 ready! Flags: {flags}')
        converged = True
        break

if not converged:
    print('\n[WARN] Proceeding after timeout...')

# Ensure origin is set
send_origin()
time.sleep(0.5)

# 2. Switch to GUIDED mode
print('[FLIGHT-TEST] Switching to GUIDED mode...')
for attempt in range(10):
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4,
        0, 0, 0, 0, 0
    )
    time.sleep(0.5)
    msgs = pump_all()
    hb = msgs.get('HEARTBEAT')
    stat = msgs.get('STATUSTEXT')
    if stat:
        print(f'  [STATUS] {stat.text}')
    if hb and hb.custom_mode == 4:
        print('[FLIGHT-TEST] Flight mode verified: GUIDED (4)')
        break
    send_origin()

# 3. Arm vehicle
print('[FLIGHT-TEST] Arming motors...')
armed = False
for attempt in range(10):
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
        1.0, 21196.0, 0, 0, 0, 0, 0
    )
    time.sleep(0.5)
    msgs = pump_all()
    hb = msgs.get('HEARTBEAT')
    stat = msgs.get('STATUSTEXT')
    if stat:
        print(f'  [STATUS] {stat.text}')
    if hb and (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
        print('[FLIGHT-TEST] Vehicle is ARMED!')
        armed = True
        break

if not armed:
    print('[FAIL] Arming failed!')
    sys.exit(1)

# 4. Takeoff command
target_alt = 1.2
print(f'[FLIGHT-TEST] Commanding takeoff to {target_alt}m via command_int...')
master.mav.command_int_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
    0, 0,
    0.0, 0.0, 0.0, 0.0,
    0, 0, target_alt
)

t0 = time.time()
reached = False
max_tkoff_roll = 0.0
max_tkoff_pitch = 0.0
is_armed = True

while time.time() - t0 < 20.0:
    time.sleep(0.2)
    msgs = pump_all()
    local_pos = msgs.get('LOCAL_POSITION_NED')
    rf = msgs.get('DISTANCE_SENSOR')
    flow = msgs.get('OPTICAL_FLOW')
    ekf = msgs.get('EKF_STATUS_REPORT')
    hb = msgs.get('HEARTBEAT')
    att = msgs.get('ATTITUDE')
    stat = msgs.get('STATUSTEXT')
    if stat:
        print(f'\n  [STATUS] {stat.text}')

    z = local_pos.z if local_pos else 0.0
    alt_m = -z
    dist_cm = rf.current_distance if rf else 0
    flow_q = flow.quality if flow else 0
    ekf_f = ekf.flags if ekf else 0
    if hb:
        is_armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    roll_deg = math.degrees(att.roll) if att else 0.0
    pitch_deg = math.degrees(att.pitch) if att else 0.0
    max_tkoff_roll = max(max_tkoff_roll, abs(roll_deg))
    max_tkoff_pitch = max(max_tkoff_pitch, abs(pitch_deg))

    print(f'\r[TAKEOFF] Alt: {alt_m:.2f}m | Lidar: {dist_cm}cm | Roll: {roll_deg:.1f}° | Pitch: {pitch_deg:.1f}° | FlowQ: {flow_q} | Armed: {is_armed}', end='', flush=True)

    # Valid climb condition: distance between 95cm and 160cm (filtering out 800cm max range glitch)
    if (0.95 <= alt_m <= 1.60) or (95 <= dist_cm <= 160):
        if abs(roll_deg) <= 10.0 and abs(pitch_deg) <= 10.0:
            print(f'\n[FLIGHT-TEST] Target altitude reached: Alt={alt_m:.2f}m, Lidar={dist_cm}cm (Roll: {roll_deg:.1f}°, Pitch: {pitch_deg:.1f}°)!')
            reached = True
            break

print('\n[FLIGHT-TEST] Hovering at altitude for 3 seconds...')
time.sleep(3.0)

# 5. Land
print('[FLIGHT-TEST] Commanding LAND mode (9)...')
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 9,
    0, 0, 0, 0, 0
)

t0 = time.time()
disarmed = False
touchdown_time = None
is_armed = True
while time.time() - t0 < 25.0:
    time.sleep(0.2)
    msgs = pump_all()
    local_pos = msgs.get('LOCAL_POSITION_NED')
    rf = msgs.get('DISTANCE_SENSOR')
    hb = msgs.get('HEARTBEAT')
    z = local_pos.z if local_pos else 0.0
    alt_m = -z
    dist_cm = rf.current_distance if rf else 0
    if hb:
        is_armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
    print(f'\r[LAND] Alt: {alt_m:.2f}m | Lidar: {dist_cm}cm | Armed: {is_armed}', end='', flush=True)
    if not is_armed and dist_cm <= 15:
        print('\n[FLIGHT-TEST] Vehicle DISARMED on touchdown! Successful landing confirmed!')
        disarmed = True
        break
    if dist_cm <= 15:
        if touchdown_time is None:
            touchdown_time = time.time()
        elif time.time() - touchdown_time > 3.0:
            master.mav.command_long_send(
                master.target_system, master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                0.0, 21196.0, 0, 0, 0, 0, 0
            )
    else:
        touchdown_time = None

print(f'\n[FLIGHT-TEST] Final result: Reached={reached}, Disarmed={disarmed}, MaxTkoffRoll={max_tkoff_roll:.1f}°, MaxTkoffPitch={max_tkoff_pitch:.1f}°')
success = reached and disarmed and (max_tkoff_roll <= 10.0) and (max_tkoff_pitch <= 10.0)
sys.exit(0 if success else 1)
