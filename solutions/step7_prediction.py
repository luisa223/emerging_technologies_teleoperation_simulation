"""Reference solution for step 7 (see exercises/step7_prediction.py).

Same structure as the exercise: the TODO lines are filled in.
"""
import math

MAX_ACCEL = 0.12    # m/s^2, how fast Int-Ball can speed up or brake (c)
MAX_SPEED = 0.3     # m/s, Int-Ball never flies faster (c)
DT_MAX = 0.05       # s, largest integration step (c)


def to_station(cmd, yaw):
    """b) The command's velocity (body frame) in the station frame."""
    x = cmd.vx * math.cos(yaw) - cmd.vy * math.sin(yaw)
    y = cmd.vx * math.sin(yaw) + cmd.vy * math.cos(yaw)
    z = cmd.vz                  # up stays up (we ignore pitch)
    return x, y, z


def limit_change(vx, vy, vz, wx, wy, wz, max_change):
    """c) Change velocity (vx, vy, vz) towards (wx, wy, wz) by at most max_change (m/s)."""
    dx = wx - vx
    dy = wy - vy
    dz = wz - vz
    size = math.sqrt(dx**2 + dy**2 + dz**2)
    if size > max_change:
        dx = dx * max_change / size
        dy = dy * max_change / size
        dz = dz * max_change / size
    return vx + dx, vy + dy, vz + dz


def limit_speed(vx, vy, vz, max_speed):
    """Scale velocity (vx, vy, vz) down to at most max_speed."""
    speed = math.sqrt(vx**2 + vy**2 + vz**2)
    if speed > max_speed:
        vx = vx * max_speed / speed
        vy = vy * max_speed / speed
        vz = vz * max_speed / speed
    return vx, vy, vz


def predict(pose, commands, rtt):
    ghost = pose.copy()
    vx, vy, vz = pose.vx, pose.vy, pose.vz      # c) the ghost's own velocity, starts as measured

    for duration, cmd in commands:
        # cut each command into n small steps of dt <= DT_MAX seconds
        n = max(1, math.ceil(duration / DT_MAX))   # number of steps (round up, at least 1)
        dt = duration / n                          # length of one step (s)
        for _ in range(n):
            # the commanded velocity in the station frame
            wx, wy, wz = to_station(cmd, ghost.yaw)
            wx, wy, wz = limit_speed(wx, wy, wz, MAX_SPEED)

            # the ghost's velocity in this step
            # b) would be: vx, vy, vz = wx, wy, wz  (Int-Ball flies the command at once)
            # c) speeds up / brakes with at most MAX_ACCEL:
            vx, vy, vz = limit_change(vx, vy, vz, wx, wy, wz, MAX_ACCEL * dt)

            # b) move the ghost with (vx, vy, vz) for dt seconds, and turn it with cmd.wz
            ghost.x += vx * dt
            ghost.y += vy * dt
            ghost.z += vz * dt
            ghost.yaw += cmd.wz * dt

    ghost.vx, ghost.vy, ghost.vz = vx, vy, vz

    # d) the further ahead, the less sure: 2 cm + 3 cm per second of prediction
    ghost.uncertainty = 0.02 + 0.03 * rtt

    return ghost
