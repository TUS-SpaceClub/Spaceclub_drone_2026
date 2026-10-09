from pymavlink import mavutil
import math

mav = mavutil.mavlink_connection('/home/ymori/ntm_drone_sim/logs/flight.tlog')

imu_msgs = []
while True:
    msg = mav.recv_match(type='RAW_IMU', blocking=False)
    if not msg:
        break
    imu_msgs.append(msg)

print(f"Total RAW_IMU: {len(imu_msgs)}")
if imu_msgs:
    for i in range(0, min(len(imu_msgs), 100), 10):
        m = imu_msgs[i]
        print(f"RAW_IMU[{i}]: t={m.time_usec} xacc={m.xacc} yacc={m.yacc} zacc={m.zacc} xgyro={m.xgyro} ygyro={m.ygyro} zgyro={m.zgyro}")
else:
    # Try SCALED_IMU
    mav.rewind()
    while True:
        msg = mav.recv_match(type='SCALED_IMU', blocking=False)
        if not msg:
            break
        imu_msgs.append(msg)
    print(f"Total SCALED_IMU: {len(imu_msgs)}")
    for i in range(0, min(len(imu_msgs), 100), 10):
        m = imu_msgs[i]
        print(f"SCALED_IMU[{i}]: t={m.time_boot_ms} xacc={m.xacc} yacc={m.yacc} zacc={m.zacc} xgyro={m.xgyro} ygyro={m.ygyro} zgyro={m.zgyro}")
