"""STEP 6 - Execution monitoring: did the action really work?

After every action Int-Ball can check its expected effects against what its
sensors say. You decide WHAT it checks and HOW it reacts. No programming -
change the two settings below, PREDICT what will happen, then test it.

    MONITORED   the facts Int-Ball checks after each action, by name:
                "at"            where it is              (position)
                "docked" / "undocked"                    (dock latch)
                "photographed"  does the photo show it?  (image check)
    RECOVERY    what to do at the 1st, 2nd, ... failure of the same action;
                after the list: ask.
                "retry"   do the same action again
                "replan"  plan again from what the sensors say
                "ask"     stop and ask the operator

Run:  python3 run.py --step 6 --surprise moved     (or bump, push)
Restart after every change. The Task panel shows the retries and replans.

TODO (step 6):
  a) Monitoring only finds what it checks. With MONITORED empty:
       --surprise moved,  inspect CTB-2   (the crew moved CTB-2)
       --surprise push,   go to bay3      (a crew member pushes Int-Ball aside)
     Int-Ball says "done" both times. Is it? (Photo, 3D view.)
     Which facts must be checked to catch each? Add them and test again.
     Hint: which effect of which action is wrong? Compare what Int-Ball
     believes (Task panel) with the photo or the 3D view.
     Could Int-Ball just check everything? Try adding "connected".
  b) Recovery is a trade-off. Keep the facts you found in a) in MONITORED.
     For each RECOVERY below, first predict, then send inspect CTB-2 with
     --surprise bump (blurred photo) and with --surprise moved:
       ["ask"]
       ["retry", "ask"]
       ["retry", "replan", "ask"]
       ["retry", "retry", "retry", "ask"]
     How often did the operator have to help? How long did it take?
     Which setting would you fly with?
  c) When Int-Ball asks about CTB-2: help it. Send
       CTB-2 is at bay1, inspect CTB-2
     Int-Ball looks for the bag near bay1, updates its world model, photo green.
"""

MONITORED = set()          # e.g. {"at"}

RECOVERY = []         # e.g. ["retry", "ask"]
