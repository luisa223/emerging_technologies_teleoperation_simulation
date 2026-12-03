"""Reference solution for step 5 (see exercises/step5_geometry.py)."""
from teleop.reasoning.knowledge import ROBOT_RADIUS, SAFETY_MARGIN, look_at

STANDOFF = 0.8          # m from the object's centre
HOLD_S = 1.5            # s to settle before the photo
MIN_CLEARANCE = ROBOT_RADIUS + SAFETY_MARGIN


def fly_operations(model, src, dst):
    a, b = model.position(src), model.position(dst)
    if not model.path_is_free(a, b):
        return None
    return [("fly_to", b)]


def undock_operations(model):
    return [("unlatch",), ("hold", 0.5)]


def dock_operations(model):
    return [("fly_to", model.position("dock"), 0.0, 0.0), ("hold", 1.0), ("latch",)]


def inspect_operations(model, obj, loc):
    # a) viewpoint in front of the object
    viewpoint = model.centre(obj) + STANDOFF * model.normal(obj)

    # b) feasibility: does Int-Ball fit there, and can it get there from loc?
    if model.clearance(viewpoint) < MIN_CLEARANCE:
        return None
    if not model.path_is_free(model.position(loc), viewpoint):
        return None

    # c) look at the object
    yaw, pitch = look_at(model.centre(obj) - viewpoint)

    # d) the operations
    return [
        ("fly_to", viewpoint, yaw, pitch),
        ("hold", HOLD_S),
        ("photo", obj),
        ("fly_to", model.position(loc)),
    ]
