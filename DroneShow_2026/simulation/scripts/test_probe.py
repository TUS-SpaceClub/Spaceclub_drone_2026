import sys, time
from pymavlink import mavutil

print('[PROBE] Connecting to tcp:127.0.0.1:5762...')
master = mavutil.mavlink_connection('tcp:127.0.0.1:5762', autoreconnect=True)
hb = master.wait_heartbeat(timeout=10.0)
print(f'[PROBE] Heartbeat from sys {master.target_system}, comp {master.target_component}')

# Request streams
master.mav.request_data_stream_send(master.target_system, master.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

# Request DISTANCE_SENSOR message interval (100000 us = 10 Hz)
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
    132, 100000, 0, 0, 0, 0, 0
)

# Request OPTICAL_FLOW message interval
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
    100, 100000, 0, 0, 0, 0, 0
)

# Listen for 5 seconds
t_start = time.time()
msg_types = set()
dist_msgs = []
flow_msgs = []
ekf_msgs = []

while time.time() - t_start < 5.0:
    msg = master.recv_match(blocking=True, timeout=0.5)
    if msg:
        mtype = msg.get_type()
        msg_types.add(mtype)
        if mtype == 'DISTANCE_SENSOR':
            dist_msgs.append(msg)
        elif mtype == 'RANGEFINDER':
            dist_msgs.append(msg)
        elif mtype == 'OPTICAL_FLOW':
            flow_msgs.append(msg)
        elif mtype == 'EKF_STATUS_REPORT':
            ekf_msgs.append(msg)

print('[PROBE] Received message types:', sorted(list(msg_types)))
print(f'[PROBE] DISTANCE_SENSOR/RANGEFINDER count: {len(dist_msgs)}')
if dist_msgs:
    print(f'  Sample: {dist_msgs[-1]}')
print(f'[PROBE] OPTICAL_FLOW count: {len(flow_msgs)}')
if flow_msgs:
    print(f'  Sample: {flow_msgs[-1]}')
print(f'[PROBE] EKF_STATUS_REPORT count: {len(ekf_msgs)}')
if ekf_msgs:
    print(f'  Sample: {ekf_msgs[-1]}')

