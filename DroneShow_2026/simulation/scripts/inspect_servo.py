from pymavlink import mavutil

mav = mavutil.mavlink_connection('/home/ymori/ntm_drone_sim/logs/flight.tlog')

while True:
    msg = mav.recv_match(type='SERVO_OUTPUT_RAW', blocking=False)
    if not msg:
        break
    t = msg.time_usec // 1000
    if 6500 <= t <= 9000 and t % 200 < 50:
        print(f"SERVO: t={t:5d} s1={msg.servo1_raw} s2={msg.servo2_raw} s3={msg.servo3_raw} s4={msg.servo4_raw}")
