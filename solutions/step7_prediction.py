"""Reference solution for step 7 (see exercises/step7_prediction.py)."""
import math

MAX_ACCEL = 0.12    # m/s^2
MAX_SPEED = 0.3     # m/s
DT_MAX = 0.05       # s


def predict(pose, commands, rtt):
    ghost = pose.copy()
    vx, vy, vz = pose.vx, pose.vy, pose.vz           # c) the ghost's own velocity

    for duration, cmd in commands:
        n = max(1, math.ceil(duration / DT_MAX))
        dt = duration / n
        for _ in range(n):
            # b) commanded velocity: body frame -> station frame
            c, s = math.cos(ghost.yaw), math.sin(ghost.yaw)
            wx = cmd.vx * c - cmd.vy * s
            wy = cmd.vx * s + cmd.vy * c
            wz = cmd.vz
            speed = math.sqrt(wx**2 + wy**2 + wz**2)
            if speed > MAX_SPEED:
                wx, wy, wz = wx * MAX_SPEED / speed, wy * MAX_SPEED / speed, wz * MAX_SPEED / speed

            # c) speed up / brake with at most MAX_ACCEL
            dvx, dvy, dvz = wx - vx, wy - vy, wz - vz
            dv = math.sqrt(dvx**2 + dvy**2 + dvz**2)
            if dv > MAX_ACCEL * dt:
                k = MAX_ACCEL * dt / dv
                dvx, dvy, dvz = dvx * k, dvy * k, dvz * k
            vx, vy, vz = vx + dvx, vy + dvy, vz + dvz

            ghost.x += vx * dt
            ghost.y += vy * dt
            ghost.z += vz * dt
            ghost.yaw += cmd.wz * dt

    ghost.vx, ghost.vy, ghost.vz = vx, vy, vz
    # d) the further ahead, the less sure: 2 cm + 3 cm per second of prediction
    ghost.uncertainty = 0.02 + 0.03 * rtt
    return ghost
