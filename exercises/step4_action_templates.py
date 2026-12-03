"""STEP 4 - Action templates, part 1: the symbolic header.

Int-Ball needs to know its actions: what each one NEEDS
(preconditions) and what it CHANGES (effects). Facts are written like in PDDL,
as strings:

    "(at bay2)"                    Int-Ball is at location bay2
    "(docked)" / "(undocked)"      Int-Ball is / is not in its docking station
    "(connected bay1 bay2)"        you can fly directly from bay1 to bay2
    "(visible-from CTB-2 bay2)"    object CTB-2 can be inspected from bay2
    "(photographed CTB-2)"         there is a good photo of CTB-2

Locations: dock, bay1, bay2, bay3, airlock (in front of the gap above the JEM airlock)
Objects:   CTB-1, CTB-2, CTB-3 (cargo bags), end-wall (above the JEM airlock)

Each method returns a SET of facts.

The planner (teleop/reasoning/planner.py) tries every action with every
combination of locations/objects and searches for a sequence that reaches the
goal. Initial state: (at dock), (docked).

Run with:   python3 run.py --step 4      then type a command in the Task panel.
Before you start, every command ends with "no plan found".
After each task, restart (Ctrl+C, run again) and test it in the simulation:

TODO (step 4):
  a) Undock: only possible when docked. Afterwards: undocked, no longer docked.
     Test:  go to bay2        -> undock(), fly(dock, bay1), fly(bay1, bay2)
  b) Dock:   only possible at the dock and when undocked. Afterwards: docked.
     Test:  go to bay1, wait until done, then:  dock
                              -> Int-Ball flies back into its station and latches
  c) Inspect(obj, loc): Int-Ball must be at loc, obj must be visible from loc,
     and Int-Ball must not be docked. Afterwards: obj is photographed.
     Test:  inspect CTB-2     -> a photo of CTB-2 in the Task panel (green frame)
            inspect CTB-1, inspect end-wall, dock   -> who decides the order?
"""
from teleop.reasoning.templates import ActionTemplate


class Fly(ActionTemplate):
    """fly(src, dst): fly along the aisle to a neighbouring location. (Example - done.)"""
    name = "fly"
    parameters = [("src", "location"), ("dst", "location")]

    def preconditions(self, src, dst):
        return {f"(at {src})", f"(connected {src} {dst})", "(undocked)"}

    def add_effects(self, src, dst):
        return {f"(at {dst})"}

    def delete_effects(self, src, dst):
        return {f"(at {src})"}


class Undock(ActionTemplate):
    """undock(): leave the docking station."""
    name = "undock"
    parameters = []

    def preconditions(self):
        return {}            # TODO a)

    def add_effects(self):
        return {}            # TODO a)

    def delete_effects(self):
        return {}            # TODO a)


class Dock(ActionTemplate):
    """dock(): fly into the docking station and latch."""
    name = "dock"
    parameters = []

    def preconditions(self):
        return {}        # TODO b)

    def add_effects(self):
        return {}        # TODO b)

    def delete_effects(self):
        return {}        # TODO b)


class Inspect(ActionTemplate):
    """inspect(obj, loc): take a photo of obj from location loc."""
    name = "inspect"
    parameters = [("obj", "object"), ("loc", "location")]

    def preconditions(self, obj, loc):
        return {}        # TODO c)

    def add_effects(self, obj, loc):
        return {}        # TODO c)

    def delete_effects(self, obj, loc):
        return {}        # TODO c)  (does inspecting make anything false?)
