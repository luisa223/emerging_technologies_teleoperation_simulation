"""High-level commands from the operator -> goal facts for the planner.

    inspect CTB-2                  -> (photographed CTB-2)
    inspect CTB-1 and CTB-3        -> (photographed CTB-1), (photographed CTB-3)
    go to bay3   /  fly to bay3    -> (at bay3)
    dock                           -> (docked)
    undock                         -> (undocked)

The operator can also TELL Int-Ball something about the world (step 6):
    CTB-2 is at bay1               -> Int-Ball looks for CTB-2 near bay1 and
                                      updates its world model

Several commands are separated by "," or "then". The goal is a SET of facts:
the planner chooses the order.
"""
from __future__ import annotations

import re


def parse(text: str, locations, objects) -> set[str]:
    """Only the goal (see parse_command for the world-model updates)."""
    return parse_command(text, locations, objects)[0]


def parse_command(text: str, locations, objects) -> tuple[set[str], list[tuple[str, str]]]:
    """-> (goal facts, [(object, location), ...] told by the operator)"""
    locs = {l.lower(): l for l in locations}
    objs = {o.lower(): o for o in objects}
    goal, updates = set(), []
    parts = [p.strip() for p in re.split(r",|;|\bthen\b", text.lower()) if p.strip()]
    if not parts:
        raise ValueError("empty command")
    for part in parts:
        words = part.split()
        verb, rest = words[0], " ".join(words[1:])
        m = re.fullmatch(r"(\S+) is (?:now )?(?:at|near|in front of) (\S+)", part)
        if m:
            o, l = m.groups()
            if o not in objs:
                raise ValueError(f"unknown object {o!r}. Known objects: {', '.join(objects)}")
            if l not in locs:
                raise ValueError(f"unknown location {l!r}. Known locations: {', '.join(locations)}")
            updates.append((objs[o], locs[l]))
        elif verb in ("inspect", "photograph", "film", "check"):
            names = [n.strip() for n in re.split(r"\band\b|\s+", rest) if n.strip()]
            if not names:
                raise ValueError(f"inspect what? Known objects: {', '.join(objects)}")
            for n in names:
                if n not in objs:
                    raise ValueError(f"unknown object {n!r}. Known objects: {', '.join(objects)}")
                goal.add(f"(photographed {objs[n]})")
        elif verb in ("go", "fly", "move"):
            target = rest.removeprefix("to ").strip()
            if target not in locs:
                raise ValueError(f"unknown location {target!r}. Known locations: {', '.join(locations)}")
            goal.add(f"(at {locs[target]})")
        elif verb == "dock" and not rest:
            goal.add("(docked)")
        elif verb == "undock" and not rest:
            goal.add("(undocked)")
        else:
            raise ValueError(f"don't understand {part!r}. Try: inspect CTB-2, go to bay3, dock")
    return goal, updates
