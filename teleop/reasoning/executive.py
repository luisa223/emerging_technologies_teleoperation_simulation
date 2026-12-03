"""The executive: runs ON BOARD Int-Ball. Turns a command into a plan and the
plan into motion, and checks after every action whether it worked.

    command ──parse──> goal ──plan──> [action, action, ...]
                                         │
          for each action:  run its operations (fly_to, hold, photo, latch, unlatch)
                            observe the world   (pose, dock latch, photos)
                            monitoring: expected effects == observed?
                               yes -> next action
                               no  -> RECOVERY: retry / replan / ask the operator

Monitoring (step 6) is configured by the students in exercises/step6_monitoring.py:
    MONITORED   which facts are checked after each action, e.g. {"at", "photographed"}
    RECOVERY    what to do at the 1st, 2nd, ... failure of the same action

Operations (what the geometric bodies of the action templates return):
    ("fly_to", position, yaw=None, pitch=0.0)   fly there; yaw None = face the direction of flight
    ("hold", seconds)                           stay where you are
    ("photo", object)                           take a photo of the object
    ("latch",) / ("unlatch",)                   close / open the docking latch
"""
from __future__ import annotations

import math
import time

import numpy as np

from teleop.mathutil import quat_to_euler
from teleop.reasoning import commands, planner
from teleop.reasoning.templates import GroundAction, ground, templates_in

AT_TOLERANCE = 0.25          # m: "at a location" if this close
LATCH_DISTANCE = 0.08        # m: the dock latch only closes this close to the dock
FLY_TIMEOUT_S = 40.0
SHORT_MOVE_M = 0.5       # fly_to without a heading: shorter moves keep the heading (no turning around)
MAX_REPLANS = 3
MEASURABLE = {"at", "docked", "undocked", "photographed"}   # facts Int-Ball has a sensor for
REACTIONS = ("retry", "replan", "ask")


def fact_name(fact: str) -> str:
    """'(at bay2)' -> 'at'"""
    return fact.strip("()").split()[0]


class TaskError(Exception):
    pass


class Executive:
    def __init__(self, robot, model, templates_mod, geometry_mod, monitor_mod, on_error, on_event):
        self.robot = robot
        self.model = model
        self.templates_mod = templates_mod
        self.geometry_mod = geometry_mod
        self.monitor = monitor_mod             # None = open loop (no monitoring)
        self.on_error = on_error               # (where, exception) -> shows it in the operator station
        self.on_event = on_event               # (dict) -> events topic
        self.static = model.static_facts()
        self.belief = set(self.static)
        self.reset_task()
        self.id = 0
        self.text = ""
        self.state = "idle"
        self.message = "waiting for a command"
        self.changed = True

    # ------------------------------------------------------------------ task lifecycle
    def reset_task(self):
        self.goal: set[str] = set()
        self.plan: list[GroundAction] = []
        self.index = 0
        self.ops: list | None = None           # operations of the current action (None = not started)
        self.op_index = 0
        self.op_t0 = 0.0
        self.op_failed = ""
        self.attempts: dict[str, int] = {}
        self.replans = 0
        self.retries = 0
        self.explored = 0
        self.done_actions: list[str] = []
        self.failed_action = ""
        self.t_start = None
        self.infeasible: list[str] = []
        self.return_to = None

    def _set(self, state, message):
        self.state, self.message, self.changed = state, message, True
        self.on_event({"type": "task", "state": state, "text": message})

    def start(self, task_id: int, text: str, now: float):
        if task_id <= self.id:
            return                               # duplicate (resent by the operator)
        self.id, self.text = task_id, text
        self.reset_task()
        self.t_start = now
        self.robot.photos_ok.clear()                 # a new command wants new photos
        try:
            self.goal, updates = commands.parse_command(text, self.model.locations, self.model.objects)
        except ValueError as e:
            self._set("failed", f"command not understood: {e}")
            return
        told = []
        for obj, loc in updates:                     # the operator tells Int-Ball where something is
            box = self.robot.search(obj, self.model.position(loc))
            if box is None:
                self._set("failed", f"I looked for {obj} near {loc} but can't see it - world model unchanged")
                return
            self.model.move_object(obj, box[0], box[1], loc)
            told.append(f"{obj} is near {loc}")
        if told:
            self.static = self.model.static_facts()
            self.on_event({"type": "task", "state": "learned", "text": "world model updated: " + ", ".join(told)})
        self.check_settings()
        self._observe_belief()
        if told and not self.goal:
            self._set("done", "thanks - world model updated: " + ", ".join(told))
            return
        self._make_plan(now, first=True)

    def _observe_belief(self):
        """Belief = what the robot knows for sure (static facts) + what it sees now."""
        self.belief = self.static | self.observe()
        self.return_to = None
        if not any(f.startswith("(at ") for f in self.belief):
            # Between two locations (interrupted, or pushed aside): go back to the
            # nearest one first, and plan from there.
            name = min(self.model.locations, key=lambda l: np.linalg.norm(self.robot.ff.pos - self.model.locations[l]))
            self.belief.add(f"(at {name})")
            self.return_to = self.model.position(name)

    def stop(self, reason: str):
        if self.state in ("running", "asking"):
            self._set("aborted", reason)
        self.ops = None

    def _actions(self):
        try:
            feasible, infeasible = ground(templates_in(self.templates_mod), self.model, self.geometry_mod)
        except Exception as e:  # student code
            self.on_error("action templates", e)
            raise TaskError(f"error in your action templates: {type(e).__name__}: {e}")
        # Report only infeasible actions the map allows (fly(dock, airlock) is never possible anyway)
        static_pred = ("(connected ", "(visible-from ")
        self.infeasible = [a.name for a in infeasible
                           if all(f in self.static for f in a.pre if f.startswith(static_pred))]
        return feasible

    def _make_plan(self, now, first=False):
        try:
            actions = self._actions()
        except TaskError as e:
            self._set("failed", str(e))
            return
        t0 = time.perf_counter()
        steps, self.explored = planner.plan(self.belief, self.goal, actions)
        ms = 1000 * (time.perf_counter() - t0)
        if steps is None:
            why = ""
            if self.explored <= 1:
                why = " No action is possible in the current state - check the preconditions of your action templates."
            if self.infeasible:
                why = " Geometrically impossible: " + ", ".join(self.infeasible[:4]) + ("..." if len(self.infeasible) > 4 else "")
            self._set("failed", f"no plan found ({self.explored} states explored).{why}")
            return
        self.plan, self.index, self.ops = steps, 0, None
        if not steps and self.return_to is not None:
            # The goal holds at the nearest location, but Int-Ball is off it
            # (e.g. pushed aside): fly back there, then done.
            self._set("running", "goal holds at the nearest location - flying back there first")
            return
        if not steps and first:
            # The goal already holds (e.g. "dock" while docked): no action needed.
            self._set("done", f"nothing to do: {' '.join(sorted(self.goal))} is already true")
            return
        word = "plan" if first else "new plan"
        self._set("running", f"{word}: {len(steps)} actions, {self.explored} states explored in {ms:.0f} ms")
        if not steps:
            self._finish(now)

    def _finish(self, now):
        self._set("done", f"done in {now - self.t_start:.1f} s")

    # ------------------------------------------------------------------ perception
    def observe(self) -> set[str]:
        """What the robot can SEE right now (dynamic facts only)."""
        r = self.robot
        facts = set()
        for name, p in self.model.locations.items():
            if np.linalg.norm(r.ff.pos - p) < AT_TOLERANCE:
                facts.add(f"(at {name})")
        facts.add("(docked)" if r.docked else "(undocked)")
        facts |= {f"(photographed {o})" for o in r.photos_ok}
        return facts

    # ------------------------------------------------------------------ main loop
    def step(self, now: float):
        """Called by the robot every tick while a task is active."""
        if self.state != "running":
            return
        if not self.plan:                         # empty plan: only fly back (see _make_plan)
            if self.ops is None:
                self.ops, self.op_index, self.op_t0, self.op_failed = [("fly_to", self.return_to)], 0, now, ""
                self.return_to = None
            if self._run_op(self.ops[0], now):
                self.ops = None
                if self.op_failed:
                    self._set("failed", self.op_failed)
                else:
                    self._finish(now)
            return
        if self.ops is None:
            self._begin_action(now)
        while self.op_index < len(self.ops) and not self.op_failed:
            if not self._run_op(self.ops[self.op_index], now):
                return                            # operation still in progress
            self.op_index += 1
            self.op_t0 = now
        self._end_action(now)

    def _begin_action(self, now):
        a = self.plan[self.index]
        self.ops = list(a.operations or [])   # no geometric body: nothing to move
        if self.return_to is not None:        # first get back to the location the plan starts at
            self.ops.insert(0, ("fly_to", self.return_to))
            self.return_to = None
        self.op_index, self.op_t0, self.op_failed = 0, now, ""
        self.changed = True

    def _run_op(self, op, now) -> bool:
        r = self.robot
        kind = op[0]
        if kind == "fly_to":
            p = np.asarray(op[1], float)
            yaw = op[2] if len(op) > 2 else None
            pitch = op[3] if len(op) > 3 else 0.0
            if yaw is None:
                d = p - r.ff.pos
                yaw = math.atan2(d[1], d[0]) if np.linalg.norm(d[:2]) > SHORT_MOVE_M else quat_to_euler(r.ff.quat)[2]
                if r.pose_goal is not None and r.pose_goal[0] is not None and np.allclose(r.pose_goal[0], p):
                    yaw = r.pose_goal[1]          # keep the heading chosen at the start of this op
            r.pose_goal = (p, float(yaw), float(pitch))
            if r.at_pose_goal():
                return True
            if now - self.op_t0 > FLY_TIMEOUT_S:
                self.op_failed = f"fly_to {np.round(p, 2).tolist()} timed out"
                return True
            return False
        if kind == "hold":
            if r.pose_goal is None:
                _, pitch, yaw = quat_to_euler(r.ff.quat)
                r.pose_goal = (r.ff.pos.copy(), yaw, pitch)
            return now - self.op_t0 >= float(op[1])
        if kind == "photo":
            r.take_photo(str(op[1]), now)
            return True
        if kind == "latch":
            if np.linalg.norm(r.ff.pos - self.model.position("dock")) < LATCH_DISTANCE:
                r.docked = True
            else:
                self.op_failed = "latch did not close: not at the docking station"
            return True
        if kind == "unlatch":
            r.docked = False
            return True
        self.op_failed = f"unknown operation {kind!r}"
        self.on_error("operations", ValueError(f"unknown operation {op!r} in {self.plan[self.index]}"))
        return True

    def _end_action(self, now):
        a = self.plan[self.index]
        self.ops, self.op_index = None, 0
        last_fly = not any(b.name.startswith("fly(") for b in self.plan[self.index + 1:])
        self.robot.after_action(a.name, now, last=last_fly)   # surprises (simulation only)
        observed = self.observe()
        expected = planner.apply(frozenset(self.belief), a)

        # Monitoring: the expected effects that are checked but not observed. Nothing
        # checked (no monitoring): Int-Ball assumes the action worked.
        checked = self.monitored()
        wrong = {f for f in a.add if fact_name(f) in checked and f not in observed}
        # Nothing wrong: the belief follows the plan. Something wrong: trust the sensors.
        if wrong:
            self._observe_belief()
        else:
            self.belief = set(expected)

        if not wrong:
            self.done_actions.append(a.name)
            self.index += 1
            self.changed = True
            if self.goal <= self.belief:
                self._finish(now)
            elif self.index >= len(self.plan):
                self._set("failed", "plan finished but the goal is not reached")
            return

        n = self.attempts.get(a.name, 0) + 1
        self.attempts[a.name] = n
        detail = f"{a.name}: expected {', '.join(sorted(wrong))} - not what the sensors say"
        if self.op_failed:
            detail += f" ({self.op_failed})"
        steps = self.recovery()
        decision = steps[n - 1] if n <= len(steps) else "ask"
        self.on_event({"type": "task", "state": "monitor", "text": f"{detail} -> {decision} (failure {n})"})
        if decision == "retry":
            self.retries += 1
            self.message, self.changed = f"retry {a.name} (attempt {n + 1})", True
        elif decision == "replan":
            self.replans += 1
            if self.replans > MAX_REPLANS:
                self._ask(a, f"{detail}. Replanned {MAX_REPLANS} times without success.")
            else:
                self._make_plan(now)
        else:
            self._ask(a, detail)

    def _ask(self, action, detail):
        self.failed_action = action.name
        self._set("asking", f"{detail}. Please help: send a new command.")

    # ------------------------------------------------------------------ the students' settings (step 6)
    def monitored(self) -> set[str]:
        if self.monitor is None:
            return set()
        return {str(n).strip("() ") for n in (getattr(self.monitor, "MONITORED", None) or ())}

    def recovery(self) -> list[str]:
        steps = getattr(self.monitor, "RECOVERY", None) or []
        steps = [steps] if isinstance(steps, str) else list(steps)
        return [str(x).lower().strip() for x in steps]

    def check_settings(self):
        """Report settings Int-Ball can't use (shown as events in the operator station)."""
        for name in sorted(self.monitored() - MEASURABLE):
            self.on_event({"type": "task", "state": "monitor",
                           "text": f"MONITORED: Int-Ball has no sensor for {name!r} - it can only check "
                                   f"{', '.join(sorted(MEASURABLE))}. Ignored."})
        for x in self.recovery():
            if x not in REACTIONS:
                self.on_event({"type": "task", "state": "monitor",
                               "text": f"RECOVERY: {x!r} is unknown - use 'retry', 'replan' or 'ask'. Treated as 'ask'."})

    # ------------------------------------------------------------------ status
    def status(self, now: float) -> dict:
        dyn = sorted(f for f in self.belief if f not in self.static)
        cur = self.plan[self.index].name if self.state == "running" and self.index < len(self.plan) else ""
        op = ""
        if self.state == "running" and self.ops and self.op_index < len(self.ops):
            o = self.ops[self.op_index]
            op = o[0] + ("" if len(o) == 1 else f" {o[1] if not hasattr(o[1], 'tolist') else np.round(o[1], 2).tolist()}")
        return {"id": self.id, "text": self.text, "state": self.state, "message": self.message,
                "goal": sorted(self.goal), "plan": [a.name for a in self.plan], "index": self.index,
                "current": cur, "op": op, "failed": self.failed_action, "belief": dyn,
                "explored": self.explored, "monitoring": self.monitor is not None,
                "monitored": sorted(self.monitored()), "retries": self.retries, "replans": self.replans,
                "executed": len(self.done_actions),
                "elapsed": round(now - self.t_start, 1) if self.t_start is not None and self.state == "running" else None}
