import sys, time, math
from pymavlink import mavutil

print("[DIAG] Connecting to tcp:127.0.0.1:5762...")
master = mavutil.mavlink_connection('tcp:127.0.0.1:5762', timeout=5)
start_conn = time.time()
while time.time() - start_conn < 10.0:
    hb = master.wait_heartbeat(timeout=1.0)
    if hb and hb.get_srcSystem() == 1:
        print(f"[DIAG] Connected to vehicle sys {master.target_system}")
        break

if not master.target_system:
    print("[DIAG] Heartbeat timeout!")
    sys.exit(1)

master.mav.request_data_stream_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
)

start = time.time()
while time.time() - start < 10.0:
    msg = master.recv_match(blocking=True, timeout=1.0)
    if not msg:
        continue
    mtype = msg.get_type()
    if mtype == 'RAW_IMU':
        print(f"RAW_IMU: ax={msg.xacc:5d} ay={msg.yacc:5d} az={msg.zacc:5d} gx={msg.xgyro:5d} gy={msg.ygyro:5d} gz={msg.zgyro:5d}")
    elif mtype == 'ATTITUDE':
        print(f"ATTITUDE: r={math.degrees(msg.roll):6.2f} p={math.degrees(msg.pitch):6.2f} y={math.degrees(msg.yaw):6.2f}")
    elif mtype == 'AHRS2':
        print(f"AHRS2:    r={math.degrees(msg.roll):6.2f} p={math.degrees(msg.pitch):6.2f} y={math.degrees(msg.yaw):6.2f}")
    elif mtype == 'STATUSTEXT':
        print(f"STATUS:   [{msg.severity}] {msg.text}")
