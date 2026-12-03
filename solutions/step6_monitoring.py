"""Reference settings for step 6 (see exercises/step6_monitoring.py)."""

MONITORED = {"at", "photographed"}   # catch push (at) and moved / bump (photographed)

RECOVERY = ["retry", "ask"]     # random failures: one retry fixes them; a second failure
                                # means the world model is wrong - replanning with the same
                                # model wouldn't help, only the operator can
