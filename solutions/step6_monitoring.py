"""Reference solution for step 6 (see exercises/step6_monitoring.py)."""


def check_effects(expected_add, expected_delete, observed):
    missing = expected_add - observed            # should be true, but isn't
    still_there = expected_delete & observed     # should be false, but isn't
    return missing | still_there


def decide(action, wrong, attempt):
    if attempt == 1:
        return "retry"
    if attempt == 2:
        return "replan"
    return "ask"


def decide_bonus(action, wrong, attempt):
    """Bonus: react to WHAT failed. Not used by run.py - to try it, rename it to decide."""
    if any(fact.startswith("(at ") for fact in wrong):
        return "replan"                          # pushed off course: plan from where it is now
    if any(fact.startswith("(photographed ") for fact in wrong) and attempt >= 2:
        return "ask"                             # photo failed twice: the world model is probably wrong
    return decide(action, wrong, attempt)
