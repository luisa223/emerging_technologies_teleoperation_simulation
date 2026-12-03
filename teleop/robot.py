"""Everything that runs ON Int-Ball (robot side of the link).

    uplink msgs ──> command handling ──> watchdog ──> velocity controller ──> fans
                                                                              │
    downlink msgs <── sensor sampling + camera encoding <── simulated world <─┘

From step 4 on, a high-level command (cmd/task) switches Int-Ball to TASK mode:
the on-board executive (teleop/reasoning/executive.py) plans and sets pose
goals, a position controller flies there. Any key press of the operator takes
over again (velocity mode).
"""
from __future__ import annotations

import io
import math
from dataclasses import asdict, dataclass

import numpy as np
from PIL import Image

from teleop.commands import VelocityCommand
from teleop.mathutil import quat_from_euler, quat_to_euler, wrap_angle
from teleop.messages import Message, Publisher, TOPICS
from teleop.reasoning.knowledge import LOCATIONS, OBJECTS
from teleop.sim.freeflyer import FreeFlyer
from teleop.sim.world import World

MAX_SPEED = 0.3          # m/s, hard limit of the onboard controller
MAX_RATE = 0.8           # rad/s
CAMERA_HFOV_DEG = 80.0   # Int-Ball2 main camera
TASK_SPEED = 0.2         # m/s, cruise speed in task mode
APPROACH_GAIN = 1.0      # 1/s, task mode: slow down over the last TASK_SPEED/APPROACH_GAIN metres
PHOTO_MAX_SPEED = 0.05   # m/s, faster -> blurred photo


@dataclass
class CameraSettings:
    width: int = 800
    height: int = 600
    fps: float = 10.0
    quality: int = 75          # JPEG quality 1..95
    grayscale: bool = False

    def update(self, d: dict):
        for k, v in d.items():
            if hasattr(self, k):
                setattr(self, k, type(getattr(self, k))(v))
        self.width = int(np.clip(self.width, 64, 1280))
        self.height = int(np.clip(self.height, 48, 960))
        self.fps = float(np.clip(self.fps, 0.2, 30))
        self.quality = int(np.clip(self.quality, 1, 95))


class RobotSide:
    def __init__(self, world: World, watchdog, seed: int = 0):
        self.world = world                  # the TRUE world (the simulation)
        self.watchdog = watchdog
        self.executive = None               # set by the lab from step 4 on
        self.start_docked = False
        self.surprises: set[str] = set()
        self.ff = FreeFlyer()
        self.pub = Publisher()
        self.rng = np.random.default_rng(seed)
        self.camera = CameraSettings()
        self.rates = {name: spec.rate_hz for name, spec in TOPICS.items() if spec.direction == "down"}
        self.reset(0.0)

    # ------------------------------------------------------------------ state
    def reset(self, now: float):
        w = self.world
        self.ff.reset(w.start_pos.copy(), quat_from_euler(0, 0, w.start_yaw))
        self.cmd = VelocityCommand()
        self.cmd_rx_time = -1e9          # when the last velocity command arrived
        self.mode = "velocity"              # "velocity" (keyboard) | "task" (on-board executive)
        self.docked = self.start_docked
        if self.docked:                     # steps 4-6 start in the docking station
            self.ff.reset(np.array(LOCATIONS["dock"], float), quat_from_euler(0, 0, 0.0))
        self.pose_goal = None               # (position, yaw, pitch) for the position controller
        self.photos_ok: set[str] = set()    # objects with a good photo
        self.photo_request = None           # next camera frame is sent as a task photo
        self._bumped = False
        self._pushed = False
        self._status_due = 0.0
        self.task_done = False
        self.in_target_since: float | None = None   # inspection: when the robot settled at the target
        self.collisions = 0
        self.last_impact_time = -1e9
        self.battery = 100.0
        self.path_length = 0.0
        self._next_pub = {t: now for t in self.rates}
        self._next_cam = now
        self._events: list[Message] = []
        self._prev_vel = np.zeros(3)
        self._acc = np.zeros(3)


    def truth(self) -> dict:
        return {"p": self.ff.pos.round(4).tolist(), "q": self.ff.quat.round(5).tolist(),
                "v": self.ff.vel.round(4).tolist()}

    # ------------------------------------------------------------------ uplink
    def on_message(self, msg: Message, now: float):
        if msg.topic == "cmd/velocity":
            self.cmd = VelocityCommand.from_json(msg.payload)
            self.cmd_rx_time = now
            if not self.cmd.is_zero() and (self.mode == "task" or self.docked):
                self.mode, self.docked, self.pose_goal = "velocity", False, None
                if self.executive is not None:
                    self.executive.stop("operator took over (keyboard)")
        elif msg.topic == "cmd/task" and self.executive is not None:
            d = msg.payload
            if d.get("stop"):
                self.executive.stop("stopped by the operator")
            else:
                self.mode = "task"
                self.executive.start(int(d["id"]), str(d.get("text", "")), now)

    # ------------------------------------------------------------------ task mode
    def _pose_controller(self) -> VelocityCommand:
        """Fly to pose_goal: P-controller on position (world frame, speed-limited)
        and on yaw/pitch, as a body-frame velocity command for the velocity controller."""
        ff = self.ff
        p, yaw_d, pitch_d = self.pose_goal
        e = p - ff.pos
        dist = float(np.linalg.norm(e))
        v_world = e / dist * min(TASK_SPEED, APPROACH_GAIN * dist) if dist > 1e-6 else np.zeros(3)
        v_body = ff.rot.T @ v_world
        _, pitch, yaw = quat_to_euler(ff.quat)
        wz = 1.2 * wrap_angle(yaw_d - yaw) * math.cos(pitch)
        wy = 1.2 * (pitch_d - pitch)
        return VelocityCommand(*v_body, 0.0, wy, wz)

    def at_pose_goal(self, pos_tol=0.04, ang_tol=math.radians(8)) -> bool:
        if self.pose_goal is None:
            return True
        p, yaw_d, pitch_d = self.pose_goal
        _, pitch, yaw = quat_to_euler(self.ff.quat)
        return (np.linalg.norm(p - self.ff.pos) < pos_tol and np.linalg.norm(self.ff.vel) < 0.03
                and abs(wrap_angle(yaw_d - yaw)) < ang_tol and abs(pitch_d - pitch) < ang_tol)

    def _true_box(self, obj: str):
        for b in self.world.obstacles:
            if b.name == obj:
                return b.lo, b.hi
        if obj in OBJECTS and "box" in OBJECTS[obj]:
            return tuple(np.array(v, float) for v in OBJECTS[obj]["box"])
        return None

    def search(self, obj: str, near, radius: float = 1.0):
        """Perception: look around near a position for obj. Returns its box (lo, hi)
        if it is really there (checked against the TRUE world), else None."""
        box = self._true_box(obj)
        if box is None:
            return None
        c = (box[0] + box[1]) / 2
        return box if abs(float(c[0]) - float(np.asarray(near)[0])) < radius else None

    def after_action(self, action: str, now: float, last: bool = False):
        """Called by the executive when an action's operations are finished, just
        before it observes the world (surprise "push": after the last fly action of a plan)."""
        if "push" in self.surprises and not self._pushed and last and action.startswith("fly("):
            self._pushed = True
            self.ff.pos = self.ff.pos + np.array([0.0, 0.45, 0.0])
            self.ff.vel = np.zeros(3)
            self.pose_goal = None                 # don't fly back by itself: hold where it was pushed to
            self._event(now, {"type": "surprise", "text": "a crew member pushed Int-Ball aside"})

    def take_photo(self, obj: str, now: float):
        """Perception: does the photo really show the object? Checked against the
        TRUE world (not the robot's belief): object in the field of view, nothing
        in between, and Int-Ball still enough for a sharp image."""
        if "bump" in self.surprises and not self._bumped:
            self._bumped = True
            self.ff.vel += np.array([0.0, 0.12, 0.06])
            self.ff.omega += np.array([0.0, 0.0, 0.4])
            self._event(now, {"type": "surprise", "text": "a crew member bumped into Int-Ball"})
        ok, reason = False, "not in the image"
        box = self._true_box(obj)
        if box is not None:
            lo, hi = box
            c = (lo + hi) / 2
            v = c - self.ff.pos
            dist = float(np.linalg.norm(v))
            vc = self.ff.rot.T @ v                     # in camera (body) coordinates
            hfov = math.radians(CAMERA_HFOV_DEG) / 2
            vfov = math.atan(math.tan(hfov) * self.camera.height / self.camera.width)
            in_view = vc[0] > 0 and abs(math.atan2(vc[1], vc[0])) < 0.9 * hfov and abs(math.atan2(vc[2], vc[0])) < 0.9 * vfov
            if in_view and dist < 3.0:
                t = self.world.raycast(self.ff.pos, v / dist, dist + 0.5)
                hit = self.ff.pos + v / dist * t
                if np.all(hit >= lo - 0.06) and np.all(hit <= hi + 0.06):
                    ok, reason = True, ""
                else:
                    reason = "something is in the way"
        speed = float(np.linalg.norm(self.ff.vel))
        if ok and speed > PHOTO_MAX_SPEED:
            ok, reason = False, f"blurred (moving at {speed:.2f} m/s)"
        if ok:
            self.photos_ok.add(obj)
        self.photo_request = {"obj": obj, "ok": ok, "reason": reason, "stamp": now}
        self._event(now, {"type": "photo", "obj": obj, "ok": ok, "reason": reason})

    # ------------------------------------------------------------------ control
    def _velocity_controller(self, cmd: VelocityCommand):
        """Onboard PD-type velocity controller -> body force/torque."""
        ff = self.ff
        R = ff.rot
        v_cmd = cmd.linear
        n = np.linalg.norm(v_cmd)
        if n > MAX_SPEED:
            v_cmd = v_cmd * MAX_SPEED / n
        v_des_world = R @ v_cmd
        f_world = ff.p.mass * 1.5 * (v_des_world - ff.vel)
        f_body = R.T @ f_world

        roll, pitch, _ = quat_to_euler(ff.quat)
        w_des = np.clip(cmd.angular, -MAX_RATE, MAX_RATE)
        w_des[0] += -2.0 * roll                       # keep "up" up (auto-level roll)
        if abs(pitch) > math.radians(75) and np.sign(w_des[1]) == np.sign(pitch):
            w_des[1] = 0.0                            # don't flip over
        I = ff.p.inertia
        t_body = I @ (4.0 * (w_des - ff.omega)) + np.cross(ff.omega, I @ ff.omega)
        return f_body, t_body

    def step(self, now: float, dt: float):
        if self.mode == "task" and self.executive is not None:
            self.executive.step(now)
        if self.docked:
            self.pose_goal = (np.array(LOCATIONS["dock"], float), 0.0, 0.0)
        if self.mode == "task" or self.docked:
            if self.pose_goal is None:                     # nothing to do: hold position
                _, pitch, yaw = quat_to_euler(self.ff.quat)
                self.pose_goal = (self.ff.pos.copy(), yaw, pitch)
            cmd = self._pose_controller()                  # autonomous: no watchdog, no operator needed
        else:
            cmd = self.watchdog(self.cmd, now - self.cmd_rx_time)
        f, t = self._velocity_controller(cmd)

        p_prev = self.ff.pos.copy()
        self.ff.step(dt, f, t)
        pos, vel, impact = self.world.collide(self.ff.pos, self.ff.vel, self.ff.p.radius)
        self.ff.pos, self.ff.vel = pos, vel
        if impact > 0.0:
            self.ff.omega *= 0.7
            if impact > 0.02 and now - self.last_impact_time > 0.5:
                self.collisions += 1
                self._event(now, {"type": "collision", "speed": round(impact, 3), "count": self.collisions})
            self.last_impact_time = now

        self.path_length += float(np.linalg.norm(self.ff.pos - p_prev))
        tgt = self.world.target
        if tgt is not None and not self.task_done:
            roll, pitch, yaw = quat_to_euler(self.ff.quat)
            if tgt.contains(self.ff.pos, yaw, pitch, float(np.linalg.norm(self.ff.vel))):
                if self.in_target_since is None:
                    self.in_target_since = now
                elif now - self.in_target_since >= tgt.hold_s:
                    self.task_done = True
            else:
                self.in_target_since = None

        self._acc = (self.ff.vel - self._prev_vel) / dt
        self._prev_vel = self.ff.vel.copy()
        self.battery = max(0.0, self.battery - dt * (0.002 + 0.02 * float(np.linalg.norm(self.ff.force_body))))

    def _event(self, now, payload):
        self._events.append(self.pub.make("events", payload, now))

    # ------------------------------------------------------------------ sensors
    def _due(self, topic: str, now: float) -> bool:
        rate = self.rates.get(topic, 0)
        if rate <= 0 or now + 1e-9 < self._next_pub[topic]:
            return False
        self._next_pub[topic] = max(self._next_pub[topic] + 1.0 / rate, now)
        return True

    def sensor_messages(self, now: float) -> list[Message]:
        ff, rng = self.ff, self.rng
        out, self._events = self._events, []
        if self._due("nav/pose", now):
            q = ff.quat + rng.normal(0, 0.0005, 4)
            out.append(self.pub.make("nav/pose", {
                "p": (ff.pos + rng.normal(0, 0.002, 3)).round(4).tolist(),
                "q": (q / np.linalg.norm(q)).round(5).tolist(),
                "v": (ff.vel + rng.normal(0, 0.001, 3)).round(4).tolist(),
                "w": (ff.omega + rng.normal(0, 0.002, 3)).round(4).tolist(),
            }, now))
        if self._due("imu", now):
            out.append(self.pub.make("imu", {
                "w": (ff.omega + rng.normal(0, 0.01, 3)).round(4).tolist(),
                "a": (ff.rot.T @ self._acc + rng.normal(0, 0.01, 3)).round(4).tolist(),
            }, now))
        if self._due("range", now):
            out.append(self.pub.make("range", {"d": self.ranges()}, now))
        if self._due("status", now):
            out.append(self.pub.make("status", {
                "mode": self.mode,
                "battery": round(self.battery, 1),
                "collisions": self.collisions,
                "cmd_age_ms": int(min(99999, 1000 * (now - self.cmd_rx_time))),
            }, now))
        ex = self.executive
        if ex is not None and (self._due("task/status", now) or (ex.changed and now >= self._status_due)):
            ex.changed = False
            self._status_due = now + 0.1                   # at most 10 extra updates per second
            out.append(self.pub.make("task/status", ex.status(now), now))
        return out

    def ranges(self, max_range: float = 2.5) -> list[float]:
        """Distance from the robot's surface to the nearest obstacle along +x,-x,+y,-y,+z,-z (body)."""
        R = self.ff.rot
        out = []
        for axis in range(3):
            for sign in (1, -1):
                d = R[:, axis] * sign
                r = self.world.raycast(self.ff.pos, d, max_range + self.ff.p.radius) - self.ff.p.radius
                out.append(round(float(max(0.0, r + self.rng.normal(0, 0.005))), 3))
        return out

    # ------------------------------------------------------------------ camera
    def camera_due(self, now: float) -> bool:
        if now + 1e-9 < self._next_cam:
            return False
        self._next_cam = max(self._next_cam + 1.0 / self.camera.fps, now)
        return True

    def camera_request(self) -> dict:
        """What the (browser-based) camera renderer needs to draw one frame."""
        cam = self.camera
        return {"p": self.ff.pos.tolist(), "q": self.ff.quat.tolist(),
                "w": cam.width, "h": cam.height, "hfov": CAMERA_HFOV_DEG}

    def encode_frame(self, rgba: bytes, w: int, h: int, stamp: float) -> Message:
        """Compress a raw RGBA frame into a JPEG message (this is where bandwidth
        is won or lost - session 3 will let you change this)."""
        img = Image.frombuffer("RGBA", (w, h), rgba, "raw", "RGBA", 0, -1)   # WebGL rows are bottom-up
        img = img.convert("L" if self.camera.grayscale else "RGB")
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=self.camera.quality)
        return self.pub.make("camera/image", buf.getvalue(), stamp, format="jpeg", w=w, h=h)

    def settings(self) -> dict:
        return {"camera": asdict(self.camera), "rates": self.rates}
