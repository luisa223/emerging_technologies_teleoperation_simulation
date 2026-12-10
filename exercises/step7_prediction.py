"""STEP 7 - Predictive display: show where Int-Ball WILL be.

With delay, the 3D view shows Int-Ball as it WAS. Your predict() returns a
green GHOST: Int-Ball after all commands you have already sent.
The lab calls it 20 times per second:

    pose       newest pose from the downlink (Pose, station frame:
               x towards the airlock, y left, z up)
               pose.x/y/z (m), pose.yaw (rad, + = left), pose.vx/vy/vz (m/s),
               pose.uncertainty (m, sphere around the ghost)
    commands   commands NOT yet executed at `pose`: list of (duration, cmd),
               oldest first. cmd in the BODY frame (as in step 1):
               cmd.vx forward, cmd.vy left, cmd.vz up (m/s), cmd.wz turn left (rad/s)
    rtt        all durations added up: how far ahead the ghost looks (s)

Run:    python3 run.py --step 7 --delay 1000     (--truth: real pose in orange)
Check:  python3 check.py 7

TODO (the loop over the commands is already there, fill in the TODO lines):
  a) No prediction: just run it as it is.
     Test: ghost on Int-Ball, both move ~2 s after you press W.
  b) Dead reckoning: to_station() and the four "TODO b)" lines in predict().
     Test: the ghost moves at once. Release W: does Int-Ball stop where the ghost did?
  c) Int-Ball's model: it cannot jump to a new velocity. Replace the line
     "vx, vy, vz = wx, wy, wz" in predict() with a call of limit_change().
     Test: --delay 3000, short taps on W. Does the ghost still jump?
  d) Bonus: set ghost.uncertainty, e.g. growing with rtt.
     Test: --jitter 500, then --surprise obstacle: what does the ghost NOT know?
"""
import math

from teleop.prediction import Pose  # noqa: F401  (the type of `pose`)

MAX_ACCEL = 0.12    # m/s^2, how fast Int-Ball can speed up or brake (c)
MAX_SPEED = 0.3     # m/s, Int-Ball never flies faster (c)
DT_MAX = 0.05       # s, largest integration step (c)


def to_station(cmd, yaw):
    """b) The command's velocity (body frame) in the station frame."""
    # TODO b): turn the command by yaw - pseudocode:
    #   x = forward * cos(yaw) - left * sin(yaw)
    #   y = forward * sin(yaw) + left * cos(yaw)
    # with forward = cmd.vx, left = cmd.vy (use math.cos, math.sin)
    x, y = 0.0, 0.0
    z = cmd.vz                  # up stays up (we ignore pitch)
    return x, y, z


def limit_change(vx, vy, vz, wx, wy, wz, max_change):
    """c) Change velocity (vx, vy, vz) towards (wx, wy, wz) by at most max_change (m/s). Ready to use."""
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
    """Scale velocity (vx, vy, vz) down to at most max_speed. Ready to use."""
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
        # cut each command into n small steps of dt <= DT_MAX seconds,
        # e.g. 0.12 s -> 3 steps of 0.04 s. Small steps matter for c): the velocity
        # may only change by MAX_ACCEL * dt per step.
        n = max(1, math.ceil(duration / DT_MAX))   # number of steps (round up, at least 1)
        dt = duration / n                          # length of one step (s)
        for _ in range(n):
            # the commanded velocity in the station frame
            wx, wy, wz = to_station(cmd, ghost.yaw)
            wx, wy, wz = limit_speed(wx, wy, wz, MAX_SPEED)

            # the ghost's velocity in this step
            # b) Int-Ball flies the commanded velocity at once:
            vx, vy, vz = wx, wy, wz
            # c) TODO: REPLACE the line above. Int-Ball's velocity changes towards the
            #    command by at most MAX_ACCEL * dt per step - use limit_change(...)

            # b) TODO: move the ghost with (vx, vy, vz) for dt seconds, and turn it with cmd.wz
            # ghost.x += ...
            # ghost.y += ...
            # ghost.z += ...
            # ghost.yaw += ...

    ghost.vx, ghost.vy, ghost.vz = vx, vy, vz

    # d) TODO (bonus): ghost.uncertainty = ...

    return ghost
