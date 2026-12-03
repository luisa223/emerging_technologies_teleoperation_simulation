"""Reference settings for step 6 (see exercises/step6_monitoring.py)."""

MONITORED = {"at", "docked", "undocked", "photographed"}   # everything Int-Ball can measure

RECOVERY = ["retry", "ask"]     # random failures: one retry fixes them; a second failure
                                # means the world model is wrong - replanning with the same
                                # model wouldn't help, only the operator can
