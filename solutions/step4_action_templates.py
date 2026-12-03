"""Reference solution for step 4 (see exercises/step4_action_templates.py)."""
from teleop.reasoning.templates import ActionTemplate


class Fly(ActionTemplate):
    name = "fly"
    parameters = [("src", "location"), ("dst", "location")]

    def preconditions(self, src, dst):
        return {f"(at {src})", f"(connected {src} {dst})", "(undocked)"}

    def add_effects(self, src, dst):
        return {f"(at {dst})"}

    def delete_effects(self, src, dst):
        return {f"(at {src})"}


class Undock(ActionTemplate):
    name = "undock"
    parameters = []

    def preconditions(self):
        return {"(docked)"}

    def add_effects(self):
        return {"(undocked)"}

    def delete_effects(self):
        return {"(docked)"}


class Dock(ActionTemplate):
    name = "dock"
    parameters = []

    def preconditions(self):
        return {"(at dock)", "(undocked)"}

    def add_effects(self):
        return {"(docked)"}

    def delete_effects(self):
        return {"(undocked)"}


class Inspect(ActionTemplate):
    name = "inspect"
    parameters = [("obj", "object"), ("loc", "location")]

    def preconditions(self, obj, loc):
        return {f"(at {loc})", f"(visible-from {obj} {loc})", "(undocked)"}

    def add_effects(self, obj, loc):
        return {f"(photographed {obj})"}

    def delete_effects(self, obj, loc):
        return set()
