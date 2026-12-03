"""Reference solution for step 5 (see exercises/step5_geometry.py)."""
import numpy as np

from teleop.reasoning.knowledge import ROBOT_RADIUS, SAFETY_MARGIN, look_at

DETOUR = np.array([0.0, 0.0, 0.6])   # m: from the middle of the path, 0.6 m up
STANDOFF = 0.8          # m from the object's centre
HOLD_S = 1.5            # s to settle before the photo
MIN_CLEARANCE = ROBOT_RADIUS + SAFETY_MARGIN


def fly_operations(model, src, dst):
    a = model.position(src)
    b = model.position(dst)

    # b) straight line free? (a: just fly there)
    if model.path_is_free(a, b):
        return [("fly_to", b)]

    # c) detour: over the obstacle, via a point above the middle of the path
    over = (a + b) / 2 + DETOUR
    if model.path_is_free(a, over) and model.path_is_free(over, b):
        return [("fly_to", over), ("fly_to", b)]

    return None                      # impossible: the planner won't use this action


def undock_operations(model):
    return [("unlatch",), ("hold", 0.5)]


def dock_operations(model):
    return [("fly_to", model.position("dock"), 0.0, 0.0), ("hold", 1.0), ("latch",)]


def inspect_operations(model, obj, loc):
    viewpoint = model.centre(obj) + STANDOFF * model.normal(obj)
    if model.clearance(viewpoint) < MIN_CLEARANCE:
        return None
    if not model.path_is_free(model.position(loc), viewpoint):
        return None
    yaw, pitch = look_at(model.centre(obj) - viewpoint)
    return [
        ("fly_to", viewpoint, yaw, pitch),
        ("hold", HOLD_S),
        ("photo", obj),
        ("fly_to", model.position(loc)),
    ]
