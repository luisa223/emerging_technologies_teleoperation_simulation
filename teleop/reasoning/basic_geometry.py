"""Geometric bodies used in step 4, before students write fly in step 5.

undock, dock and inspect are the reference ones. fly is BASIC: straight
along the aisle if the path is free, otherwise impossible - no detours.
"""
from solutions.step5_geometry import dock_operations, inspect_operations, undock_operations  # noqa: F401


def fly_operations(model, src, dst):
    a, b = model.position(src), model.position(dst)
    if not model.path_is_free(a, b):
        return None
    return [("fly_to", b)]
