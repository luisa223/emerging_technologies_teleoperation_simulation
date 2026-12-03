"""STEP 6 - Execution monitoring: did the action really work?

First try:  python3 run.py --step 6 --surprise moved,  inspect CTB-2
CTB-2 was moved, Int-Ball doesn't know - it says "done". Look at the photo!

After every action Int-Ball observes what it can measure (position, dock
latch, photos) and calls:
  check_effects(expected_add, expected_delete, observed) -> set of wrong facts
                                                            (empty = it worked)
  decide(action, wrong, attempt) -> "retry" | "replan" | "ask"
      attempt: how often this action has failed so far (1, 2, ...)

Python sets - like in maths, with operators:
    a = {"(at bay2)", "(undocked)"}      b = {"(at bay2)", "(docked)"}
    a - b   in a but not in b   -> {"(undocked)"}
    a & b   in both             -> {"(at bay2)"}
    a | b   in a or b ("plus")  -> {"(at bay2)", "(undocked)", "(docked)"}
    Careful: a + b does NOT work for sets - use a | b.   Empty set: set()

TODO (step 6):
  a) check_effects: expected facts that are missing + deleted facts still
     there.
     Test:  --surprise moved,  inspect CTB-2  -> ASKING instead of "done"
  b) decide: retry once, then replan once, then ask.
     Test:  --surprise bump   -> blurred photo, retry works
            --surprise moved  -> retry, replan, then ASKING
     For b) you only need attempt. action and wrong are for the bonus.
  Optionally: react to WHAT failed, e.g. "(at ...)" missing (Int-Ball was pushed
     off course) -> replan right away; "(photographed ...)" missing twice
     (the world model is probably wrong) -> ask the operator.
"""


def check_effects(expected_add, expected_delete, observed):
    wrong = set()
    # TODO a)
    return wrong


def decide(action, wrong, attempt):
    # TODO b)
    return "ask"
