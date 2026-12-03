"""STEP 5 - Action templates, part 2: the geometric body.

For every template "xyz" of step 4, xyz_operations(model, ...) gets the same
parameters and returns a list of OPERATIONS, or None if the action is
geometrically impossible (then the planner never uses it: hybrid planning).

Operations:   ("fly_to", p)   ("fly_to", p, yaw, pitch)   ("hold", s)
              ("photo", obj)   ("latch",)   ("unlatch",)
World model:  model.position(loc)   model.centre(obj)
              model.normal(obj)      the side to inspect obj from (into the aisle)
              model.clearance(p)     distance from p to the nearest surface (m)
              model.path_is_free(a, b)   look_at(direction) -> (yaw, pitch)

Run:  python3 run.py --step 5      (step 4 not done? add --solution 4)

TODO (step 5): inspect_operations
  a) Viewpoint: STANDOFF m from the object's centre, along model.normal(obj).
  b) Look at the object: from the viewpoint to the centre.
  c) Operations: fly to the viewpoint, hold HOLD_S, photo, fly back to loc.
     Test:  inspect CTB-2  -> Int-Ball faces the bag, photo with a green frame
  d) Return None if Int-Ball doesn't fit at the viewpoint (MIN_CLEARANCE)
     or can't fly there straight from loc.
     Test before and after d):  --surprise blocked,  inspect end-wall
            before: collision with the bag.  after: "Geometrically impossible"
"""
from teleop.reasoning.knowledge import ROBOT_RADIUS, SAFETY_MARGIN, look_at

STANDOFF = 0.8          # m from the object's centre
HOLD_S = 1.5            # s to settle before the photo
MIN_CLEARANCE = ROBOT_RADIUS + SAFETY_MARGIN


def fly_operations(model, src, dst):
    """Example - done: possible only if the straight line is free."""
    a, b = model.position(src), model.position(dst)
    if not model.path_is_free(a, b):
        return None
    return [("fly_to", b)]


def undock_operations(model):
    """Example - done."""
    return [("unlatch",), ("hold", 0.5)]


def dock_operations(model):
    """Example - done: fly into the station facing forward, settle, latch."""
    return [("fly_to", model.position("dock"), 0.0, 0.0), ("hold", 1.0), ("latch",)]


def inspect_operations(model, obj, loc):
    # TODO a) viewpoint = ...

    # TODO d) return None if not feasible (do this last)

    # TODO b) yaw, pitch = look_at(...)

    # TODO c) return [...]
    return None
