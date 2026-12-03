"""Action templates: one per action Int-Ball can do.

Like the action templates in the lecture (Leidner, DLR), each template has two halves:

  * SYMBOLIC HEADER (step 4, exercises/step4_action_templates.py): parameters,
    preconditions, add and delete effects - written as PDDL-like facts, e.g.
    "(at bay2)". The planner only ever sees this part.
  * GEOMETRIC BODY (step 5, exercises/step5_geometry.py): a function
    <name>_operations(model, ...) that turns one planned step into robot
    operations (fly_to, hold, photo, ...), or returns None if the step is not
    possible geometrically. The executive runs these operations.

The framework puts both halves together by name: template "inspect" <->
function inspect_operations.
"""
from __future__ import annotations

import itertools
from dataclasses import dataclass, field


class ActionTemplate:
    """Base class for the symbolic header of an action template."""
    name = "action"
    parameters: list[tuple[str, str]] = []          # [(name, type)], type: "location" | "object"

    def preconditions(self, *args) -> set[str]:
        return set()

    def add_effects(self, *args) -> set[str]:
        return set()

    def delete_effects(self, *args) -> set[str]:
        return set()


@dataclass
class GroundAction:
    """One action with concrete arguments, e.g. fly(bay1, bay2)."""
    template: ActionTemplate
    args: tuple
    pre: frozenset
    add: frozenset
    delete: frozenset
    operations: list | None = field(default=None, repr=False)

    @property
    def name(self) -> str:
        return f"{self.template.name}({', '.join(self.args)})"

    def __str__(self):
        return self.name


def templates_in(module) -> list[ActionTemplate]:
    """All action templates (subclasses of ActionTemplate) defined in a module."""
    out = []
    for obj in vars(module).values():
        if isinstance(obj, type) and issubclass(obj, ActionTemplate) and obj is not ActionTemplate \
                and obj.__module__ == module.__name__:
            out.append(obj())
    return out


def as_set(x, what: str) -> frozenset:
    if x is None:
        return frozenset()
    if isinstance(x, str):
        raise TypeError(f"{what} must return a SET of facts, e.g. {{\"(at bay1)\"}} - got the string {x!r}")
    return frozenset(x)


def ground(templates: list[ActionTemplate], model, geometry=None) -> tuple[list[GroundAction], list[GroundAction]]:
    """Instantiate every template with every combination of matching objects.

    Returns (feasible, infeasible): an action is infeasible if its geometric body
    returns None (hybrid planning: the planner never considers it).
    """
    feasible, infeasible = [], []
    for t in templates:
        domains = [model.objects_of_type(typ) for _, typ in t.parameters]
        for args in itertools.product(*domains):
            if len(set(args)) < len(args):            # fly(bay1, bay1) and the like
                continue
            ga = GroundAction(t, tuple(args),
                              as_set(t.preconditions(*args), f"{t.name}.preconditions"),
                              as_set(t.add_effects(*args), f"{t.name}.add_effects"),
                              as_set(t.delete_effects(*args), f"{t.name}.delete_effects"))
            if not ga.pre and not ga.add:
                continue
            body = getattr(geometry, f"{t.name}_operations", None) if geometry is not None else None
            if body is not None:
                ga.operations = body(model, *args)
                if ga.operations is None:
                    infeasible.append(ga)
                    continue
            feasible.append(ga)
    return feasible, infeasible
