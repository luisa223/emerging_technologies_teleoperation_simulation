"""Robot reasoning on board Int-Ball (steps 4-6): knowledge, action templates,
planner, command parser and the executive that runs plans.

    operator: "inspect CTB-2, dock"
        │ cmd/task (uplink)
        ▼
    commands.parse  ->  goal facts {(photographed CTB-2), (docked)}
    planner.plan    ->  undock, fly(dock, bay1), fly(bay1, bay2), inspect(CTB-2, bay2), ...
    executive       ->  runs each action's geometric operations (fly_to, hold, photo, ...)
                        and checks the result (monitoring)
        │ task/status, task/photo (downlink)
        ▼
    operator station: plan, progress, photos
"""
