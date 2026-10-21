from pymavlink import mavutil
import math

mlog = mavutil.mavlink_connection('logs/case_a/flight.tlog')
targets = []
while True:
    m = mlog.recv_match(type=['ATTITUDE_TARGET'], blocking=False)
    if not m:
        break
    # Convert quaternion to euler
    q = m.q
    # roll from quat
    sinr_cosp = 2 * (q[0] * q[1] + q[2] * q[3])
    cosr_cosp = 1 - 2 * (q[1] * q[1] + q[2] * q[2])
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

    sinp = 2 * (q[0] * q[2] - q[3] * q[1])
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, sinp))))

    targets.append((m._timestamp, roll, pitch, m.thrust))

print(f"Total ATTITUDE_TARGET messages: {len(targets)}")
for t in targets[::50][:20]:
    print(f"t={t[0]:.2f}: target_roll={t[1]:.2f} deg, target_pitch={t[2]:.2f} deg, thrust={t[3]:.2f}")
