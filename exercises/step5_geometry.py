"""STEP 5 - Action templates, part 2: the geometric body of fly.

The planner only knows symbols: "fly(bay2, bay3)" looks fine on paper. The
geometric body decides HOW Int-Ball flies there, or that it can't. It gets the
same parameters as the template and returns a list of OPERATIONS, or None if
the action is impossible (then the planner never uses it: hybrid planning).

Operations:   ("fly_to", p)   ("hold", s)   ("photo", obj)   ("latch",)   ("unlatch",)
World model:  model.position(loc)        position of a location [x, y, z] in m
              model.path_is_free(a, b)   True if Int-Ball can fly straight from a to b
undock, dock and inspect below are done - have a look at them.

Run:  python3 run.py --step 5      (step 4 not done? add --solution 4)
Before you start, every command that needs flying ends with "no plan found ...
Geometrically impossible: fly(dock, bay1), ...": your body returns None.

TODO (step 5): fly_operations
  a) Fly straight to b: return [("fly_to", b)]
     Test:  go to bay3   -> Int-Ball flies along the aisle
            --surprise blocked,  go to bay3   (a bag is strapped to the floor
            between bay2 and bay3 - Int-Ball knows it)  -> it flies into the bag!
  b) Only fly straight if the path is free (model.path_is_free); otherwise
     return None.
     Test:  --surprise blocked,  go to bay3
            -> "no plan found ... Geometrically impossible: fly(bay2, bay3)"
  c) Detour: fly over the bag via the point  over = (a + b) / 2 + DETOUR
     (the middle of the path, 0.6 m up). Possible if both parts are free.
     Test:  --surprise blocked,  go to bay3  -> Int-Ball flies over the bag
            The plan is still fly(bay2, bay3): the planner doesn't even notice.
"""
import numpy as np

from teleop.reasoning.knowledge import ROBOT_RADIUS, SAFETY_MARGIN, look_at

DETOUR = np.array([0.0, 0.0, 0.6])   # m: from the middle of the path, 0.6 m up
STANDOFF = 0.8          # m from the object's centre
HOLD_S = 1.5            # s to settle before the photo
MIN_CLEARANCE = ROBOT_RADIUS + SAFETY_MARGIN


def fly_operations(model, src, dst):
    a = model.position(src)
    b = model.position(dst)

    # TODO a) and b)

    # TODO c)

    return None


# ---------------------------------------------------------------- done: examples
def undock_operations(model):
    """Open the latch, wait a moment."""
    return [("unlatch",), ("hold", 0.5)]


def dock_operations(model):
    """Fly into the station facing forward, settle, latch."""
    return [("fly_to", model.position("dock"), 0.0, 0.0), ("hold", 1.0), ("latch",)]


def inspect_operations(model, obj, loc):
    """Fly to a viewpoint in front of the object, look at it, photo, fly back."""
    viewpoint = model.centre(obj) + STANDOFF * model.normal(obj)
    if model.clearance(viewpoint) < MIN_CLEARANCE:          # Int-Ball doesn't fit there
        return None
    if not model.path_is_free(model.position(loc), viewpoint):
        return None
    yaw, pitch = look_at(model.centre(obj) - viewpoint)     # which way to look
    return [
        ("fly_to", viewpoint, yaw, pitch),
        ("hold", HOLD_S),
        ("photo", obj),
        ("fly_to", model.position(loc)),
    ]
