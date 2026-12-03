"""A classical planner: breadth-first search through symbolic states.

A state is a set of facts. An action is applicable if all its preconditions are
in the state; applying it removes the delete effects and adds the add effects.
Breadth-first search finds a plan with the fewest actions.

The planner knows nothing about geometry - actions that are geometrically
impossible were already removed when grounding them (templates.ground).
"""
from __future__ import annotations

from collections import deque

MAX_STATES = 200_000


def apply(state: frozenset, action) -> frozenset:
    return (state - action.delete) | action.add


def plan(state, goal, actions) -> tuple[list | None, int]:
    """Returns (plan, number of explored states). plan is None if the goal is unreachable."""
    start, goal = frozenset(state), frozenset(goal)
    if goal <= start:
        return [], 1
    parent = {start: None}
    queue = deque([start])
    while queue and len(parent) < MAX_STATES:
        s = queue.popleft()
        for a in actions:
            if not a.pre <= s:
                continue
            n = apply(s, a)
            if n in parent:
                continue
            parent[n] = (s, a)
            if goal <= n:
                steps = []
                while parent[n] is not None:
                    n, act = parent[n]
                    steps.append(act)
                return steps[::-1], len(parent)
            queue.append(n)
    return None, len(parent)
