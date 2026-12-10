"""Predictive display (step 7), operator side.

The operator station knows two things the robot's telemetry does not show yet:
the commands it has already sent. The lab hands them to the student's

    predict(pose, commands, rtt) -> Pose

together with the newest pose from the downlink, and draws the returned pose as
a "ghost" in the 3D view: Int-Ball after all commands sent so far.

Timing (one-way delays d_down, d_up):

    pose measured on board at   ts            (arrives at the station at ts + d_down = now)
    a command sent at t acts on board from t + d_up
    -> commands sent after ts - d_up were NOT yet executed when the pose was measured
    -> the ghost shows Int-Ball at now + d_up, when the newest command has arrived

The durations of the commands in the window add up to now + d_up - ts (about
one round trip): the prediction horizon `rtt`.
"""
from __future__ import annotations

import bisect
import dataclasses
from dataclasses import dataclass

from teleop.commands import VelocityCommand
from teleop.mathutil import quat_to_euler


@dataclass
class Pose:
    """Int-Ball's pose in the station frame (x along Kibo towards the airlock, y left, z up)."""
    x: float
    y: float
    z: float
    yaw: float                  # rad, 0 = towards the airlock, positive = turned left
    pitch: float = 0.0          # rad, positive = nose down (not predicted)
    vx: float = 0.0             # velocity in the station frame, m/s
    vy: float = 0.0
    vz: float = 0.0
    uncertainty: float = 0.0    # m, radius of the "unsure" sphere drawn around the ghost

    def copy(self) -> "Pose":
        return dataclasses.replace(self)

    @classmethod
    def from_nav(cls, d: dict) -> "Pose":
        """From a nav/pose message payload."""
        _, pitch, yaw = quat_to_euler(d["q"])
        v = d.get("v", [0.0, 0.0, 0.0])
        return cls(*map(float, d["p"]), yaw=yaw, pitch=pitch, vx=float(v[0]), vy=float(v[1]), vz=float(v[2]))


class CommandHistory:
    """The velocity commands the operator station has sent, with their send times."""

    KEEP_S = 120.0

    def __init__(self):
        self.times: list[float] = []
        self.cmds: list[VelocityCommand] = []

    def clear(self):
        self.times, self.cmds = [], []

    def add(self, t: float, cmd: VelocityCommand):
        self.times.append(t)
        self.cmds.append(cmd)
        if self.times[0] < t - self.KEEP_S:
            k = bisect.bisect_left(self.times, t - self.KEEP_S / 2)
            del self.times[:k], self.cmds[:k]

    def since(self, start: float, now: float) -> list[tuple[float, VelocityCommand]]:
        """(duration, command) pairs covering [start, now], oldest first. The
        first entry is the command that was already active at `start`."""
        i = bisect.bisect_right(self.times, start)
        active = self.cmds[i - 1] if i > 0 else VelocityCommand()
        out, t_prev = [], start
        for t, c in zip(self.times[i:], self.cmds[i:]):
            if t > t_prev:
                out.append((t - t_prev, active))
            active, t_prev = c, t
        if now > t_prev:
            out.append((now - t_prev, active))
        return [(d, dataclasses.replace(c)) for d, c in out]       # copies: student code may change them
