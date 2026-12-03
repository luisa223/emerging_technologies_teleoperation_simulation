"""What Int-Ball KNOWS about Kibo: its world model.

Two parts, like in the lecture:

  * Object storage (written by experts before the mission): the named locations
    along the aisle, which ones are connected, the objects that can be inspected,
    from where and from which side.
  * World representation (filled at runtime): where the objects are believed to
    be (boxes) and the symbolic facts that are true right now.

The world model is the robot's BELIEF. It is built once at start-up from the
module as it was known then - if the crew moves something later, the belief is
wrong until perception notices (see --surprise moved).

Geometry helpers for the geometric bodies of the action templates (step 5):

    model.position("bay2")          -> np.array([x, y, z])
    model.centre("CTB-2")           -> centre of the object's box
    model.normal("CTB-2")           -> unit vector: the side it is inspected from
    model.clearance(p)              -> distance from p to the nearest surface (m)
    model.path_is_free(a, b)        -> True if Int-Ball can fly straight from a to b
    look_at(direction)              -> (yaw, pitch) so that the camera looks along direction
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from teleop.sim.world import World

ROBOT_RADIUS = 0.09          # m, Int-Ball's collision sphere
SAFETY_MARGIN = 0.08         # m, extra distance to keep from every surface

# ---------------------------------------------------------------- object storage
# Named locations on the aisle axis (x along Kibo, y left, z up), in metres.
LOCATIONS = {
    "dock": (1.3, 0.0, 0.0),        # Int-Ball's docking station near the hatch
    "bay1": (3.3, 0.0, 0.0),
    "bay2": (5.3, 0.0, 0.0),
    "bay3": (6.8, 0.0, 0.0),
    "airlock": (7.3, 0.0, 0.6),     # in front of the gap above the JEM airlock
}
CONNECTED = [("dock", "bay1"), ("bay1", "bay2"), ("bay2", "bay3"), ("bay3", "airlock")]

# Objects that can be inspected. "normal": the side the object is inspected from
# (points from the object towards the free aisle). Boxes of the cargo bags come
# from the module description; the end wall is part of the module itself.
OBJECTS = {
    "CTB-1": {"kind": "cargo bag", "seen_from": "bay1", "normal": (0.0, 0.6, 0.8)},
    "CTB-2": {"kind": "cargo bag", "seen_from": "bay2", "normal": (0.0, -0.7, -0.7)},
    "CTB-3": {"kind": "cargo bag", "seen_from": "bay3", "normal": (0.0, 0.8, -0.6)},
    "end-wall": {"kind": "wall", "seen_from": "airlock", "normal": (-1.0, 0.0, 0.0),
                 "box": ((9.30, -0.30, 0.45), (9.40, 0.30, 0.85))},
}


def look_at(direction) -> tuple[float, float]:
    """(yaw, pitch) in radians so that Int-Ball's camera (body x) points along
    `direction`. Pitch > 0 means looking DOWN (same convention as the controller)."""
    d = np.asarray(direction, float)
    yaw = math.atan2(d[1], d[0])
    pitch = math.atan2(-d[2], math.hypot(d[0], d[1]))
    return yaw, pitch


@dataclass
class ObjectInfo:
    name: str
    kind: str
    lo: np.ndarray
    hi: np.ndarray
    normal: np.ndarray
    seen_from: str


class WorldModel:
    def __init__(self, world: World):
        self.world = world                       # module geometry (+ obstacles as believed)
        self.locations = {k: np.array(v, float) for k, v in LOCATIONS.items()}
        self.objects: dict[str, ObjectInfo] = {}
        boxes = {b.name: b for b in world.obstacles}
        for name, d in OBJECTS.items():
            if "box" in d:
                lo, hi = (np.array(v, float) for v in d["box"])
            elif name in boxes:
                lo, hi = boxes[name].lo.copy(), boxes[name].hi.copy()
            else:
                continue
            n = np.array(d["normal"], float)
            self.objects[name] = ObjectInfo(name, d["kind"], lo, hi, n / np.linalg.norm(n), d["seen_from"])

    # ------------------------------------------------------------------ symbols
    def static_facts(self) -> set[str]:
        """Facts that never change: the map and where objects can be seen from."""
        facts = set()
        for a, b in CONNECTED:
            facts |= {f"(connected {a} {b})", f"(connected {b} {a})"}
        for o in self.objects.values():
            facts.add(f"(visible-from {o.name} {o.seen_from})")
        return facts

    def objects_of_type(self, typ: str) -> list[str]:
        if typ == "location":
            return list(self.locations)
        if typ == "object":
            return list(self.objects)
        raise ValueError(f"unknown parameter type {typ!r} - use 'location' or 'object'")

    def move_object(self, obj: str, lo, hi, seen_from: str) -> None:
        """Update the belief: obj is now at box (lo, hi), inspected from seen_from
        (e.g. after the operator said where the crew put it)."""
        o = self.objects[obj]
        o.lo, o.hi, o.seen_from = np.array(lo, float), np.array(hi, float), seen_from
        for b in self.world.obstacles:
            if b.name == obj:
                b.lo, b.hi = o.lo.copy(), o.hi.copy()

    # ------------------------------------------------------------------ geometry
    def position(self, location: str) -> np.ndarray:
        return self.locations[location].copy()

    def centre(self, obj: str) -> np.ndarray:
        o = self.objects[obj]
        return (o.lo + o.hi) / 2

    def normal(self, obj: str) -> np.ndarray:
        return self.objects[obj].normal.copy()

    def clearance(self, p) -> float:
        """Distance (m) from point p to the nearest wall or obstacle, as far as the
        robot knows. Int-Ball fits at p if clearance(p) > ROBOT_RADIUS."""
        p = np.asarray(p, float)
        d = self.world.sdf(p) if self.world.sdf is not None else float(np.min(np.minimum(p - self.world.lo, self.world.hi - p)))
        for b in self.world.obstacles:
            d = min(d, float(np.linalg.norm(p - np.clip(p, b.lo, b.hi))))
        return d

    def path_is_free(self, a, b, margin: float = SAFETY_MARGIN) -> bool:
        """Can Int-Ball fly in a straight line from a to b without getting closer
        than ROBOT_RADIUS + margin to any surface?"""
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(2, int(np.linalg.norm(b - a) / 0.05) + 1)
        return all(self.clearance(a + (b - a) * t) >= ROBOT_RADIUS + margin for t in np.linspace(0, 1, n))

    def to_json(self) -> dict:
        return {"locations": {k: v.round(3).tolist() for k, v in self.locations.items()},
                "connected": CONNECTED,
                "objects": {k: {"kind": o.kind, "seen_from": o.seen_from} for k, o in self.objects.items()}}
