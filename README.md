# Space Robotics Teleop Simulation

Hands-on exercises on teleoperation for the THA course *Emerging Technologies*.
You fly JAXA's free-flying camera robot **Int-Ball2** through the Japanese
module *Kibo* of the ISS - first directly, then over a link with delay, jitter
and packet loss (session 1, steps 0-3). Then Int-Ball learns to reason: you give
high-level commands like `inspect CTB-2, dock` and it plans and acts on its own
(session 2, steps 4-6). Finally you fly by keyboard again, helped by a
**predictive display** that shows where Int-Ball will be (session 3, step 7).

![How the browser and the Python code work together](docs/architecture.svg)

The browser is only the operator station: it sends the keys you hold and shows
what arrives over the downlink. Everything else runs in Python - your code
(orange) sits between the keyboard and the robot. The camera image is drawn by
the browser's GPU from the robot's true pose, then goes back to Python and through
the downlink like any other sensor message.

## Setup

You need **Python 3.10 or newer** and **Chrome or Firefox**.

```bash
git clone <repo-url> teleop-lab
cd teleop-lab
python3 -m pip install -r requirements.txt      # numpy, aiohttp, Pillow
python3 run.py --step 0
```

> **Windows:** type `python` (or `py`) instead of `python3` in all commands.

Open <http://localhost:8080>. Click once into the page, then fly with the keyboard.
Keep the terminal next to the browser: experiment settings, and
errors from your code show up there.

## Steps

| Step | Run | You implement | Check |
|---|---|---|---|
| 0 Tour | `python3 run.py --step 0` | nothing - fly through Kibo to the gap above the airlock at the far end | |
| 1 Direct teleop | `python3 run.py --step 1` | `exercises/step1_command_mapping.py` | `python3 check.py 1` |
| 2 The channel | `python3 run.py --step 2 --delay 1000` | `exercises/step2_channel.py` | `python3 check.py 2` |
| 3 Feel the delay | `python3 run.py --step 3 --delay 0` (then 300, 1000, 3000) | experiment: do the inspection task at each delay | <http://localhost:8080/results> |
| 4 Action templates: symbols | `python3 run.py --step 4` | `exercises/step4_action_templates.py` | test commands in the file |
| 5 Action templates: geometry of fly | `python3 run.py --step 5 --surprise blocked` | `exercises/step5_geometry.py` | test commands in the file |
| 6 Execution monitoring | `python3 run.py --step 6 --surprise moved` | `exercises/step6_monitoring.py` | test commands in the file |
| 7 Predictive display | `python3 run.py --step 7 --delay 1000` | `exercises/step7_prediction.py` | `python3 check.py 7` |

Stuck on a step? `python3 run.py --step 3 --solution 2` uses the reference
channel so you can continue. Steps 4-6 always use the reference keyboard
mapping and channel, so everybody starts from the same point. Not done with
step 4? `python3 run.py --step 5 --solution 4`.

In steps 4-6, every sub-task ends with a **Test**: a command to send in the
Task panel and what you should see in the simulation. The tests are listed at
the top of each exercise file.

### Step 2 sub-task by sub-task

After each sub-task, restart with the command from the table and check what
you see in the operator station. (Step 1 not finished? Add `--solution 1` so
you can fly.)

| Sub-task | Run | What you should see |
|---|---|---|
| a) Delay | `python3 run.py --step 2 --delay 1000` | link monitor: ~1000 ms latency; *image age* ~1 s; a key press shows in the image after ~2 s |
| b) Jitter | `python3 run.py --step 2 --delay 500 --jitter 300` | latency varies between 500 and 800 ms; the image arrives unevenly |
| c) Loss | `python3 run.py --step 2 --loss 20` | ~20 % loss on all topics in the link monitor; flying still works |
| d) Watchdog | `python3 run.py --step 2 --outage 5:3` | hold W: the link drops 5 s after your first key press. Before d), Int-Ball keeps flying; after d), it stops 0.5 s after the link drops (see below) |
| e) Bonus: packets | `python3 run.py --step 2 --loss 5` | telemetry loses ~5 %, the camera almost everything; compare with `--loss 5 --camera 320x240 --quality 50` |

Check all sub-tasks at once with `python3 check.py 2`.

**What `--outage 5:3` means (sub-task d):** `START:DURATION` in seconds. 5 s
after your first key press (not the program start, so you have time to get
ready), the link goes down for 3 s - in both directions: no commands reach the
robot, no images or telemetry reach you. Messages sent in that time are lost,
not delayed. After 8 s the link works normally again.

1. Hold W from the start. At 5 s the link drops; release W at about 6 s.
2. Without the watchdog: your release ("stop") never arrives - Int-Ball keeps
   executing its last "forward" until the link is back at 8 s. You only notice
   afterwards, when the images catch up (or after a collision).
3. With the watchdog: Int-Ball notices that no command has arrived for 0.5 s
   and stops by itself, at about 5.5 s.

During the outage, *image age* climbs and NO SIGNAL appears; *cmd age* freezes,
because the telemetry carrying it is cut off too, and briefly shows a high value
when the link is back. The option can be repeated, e.g.
`--outage 5:3 --outage 15:1`.

**What `--loss 5` means (sub-task e):** a 5 % loss chance - but *per what*
depends on your code. With c) alone, each **message** is lost with 5 %, small
or large. With e), each **1200-byte packet** is lost with 5 %, and a message
only arrives if all its packets do (probability 0.95ⁿ for n packets):

| Message | Packets | Arrives |
|---|---|---|
| telemetry, commands (~150 B) | 1 | 95 % |
| camera 320×240, quality 50 (~10 kB) | ~9 | ~63 % |
| camera 800×600, quality 75 (~82 kB, default) | ~69 | ~3 % |

The same link that barely touches the telemetry almost kills the camera -
smaller images survive much better.

## Steps 4-6: robot reasoning

From step 4 on, Int-Ball starts in its **docking station** near the hatch, and
the operator station has a **Task** panel. Type a command (or click the buttons
below the input) and press Enter:

| Command | Goal for the planner |
|---|---|
| `inspect CTB-2` | `(photographed CTB-2)` |
| `inspect CTB-1 and CTB-3` | `(photographed CTB-1)`, `(photographed CTB-3)` |
| `go to bay3` | `(at bay3)` |
| `dock` | `(docked)` |
| `CTB-2 is at bay1` | no goal: tells Int-Ball where the bag is now (step 6) |
| `inspect end-wall, dock` | several goals at once, separated by `,` or `then` |

The command goes up the link (`cmd/task`). Everything else happens **on board**:

1. The planner (`teleop/reasoning/planner.py`) searches for a sequence of
   actions that reaches the goal, using the **symbolic header** of your action
   templates (step 4): preconditions and effects as PDDL-like facts.
2. Actions whose **geometric body** (step 5) returns `None` are impossible
   and never planned (hybrid planning). In step 5 you write the body of `fly`;
   in step 4 a basic one is used (straight line only, no detours).
3. The executive (`teleop/reasoning/executive.py`) runs the operations of each
   action (`fly_to`, `hold`, `photo`, `latch`, `unlatch`) and, from step 6 on,
   checks whether the expected effects really happened: which facts it checks
   (`MONITORED`) and how it reacts (`RECOVERY`) are your settings in step 6.

What Int-Ball knows - locations, connections, objects and where they can be
seen from - is in `teleop/reasoning/knowledge.py` (its world model).

| Location | Where |
|---|---|
| `dock` | docking station near the hatch (start) |
| `bay1`, `bay2`, `bay3` | on the aisle in front of the cargo bags CTB-1, CTB-2, CTB-3 |
| `airlock` | in front of the gap above the JEM airlock (for `end-wall`) |

The Task panel shows the plan with the current action and operation, what
Int-Ball believes (its symbolic state), and the inspection photos (green frame:
the object is in the picture, red: it is not). Press **Stop** or any flying
key to take over manually.

**Surprises** (`--surprise NAME`, repeatable) - things the plan does not expect:

| Name | What happens | Shows |
|---|---|---|
| `blocked` | a cargo bag is strapped to the floor of the aisle between bay2 and bay3; Int-Ball knows it | hybrid planning: without the check Int-Ball flies into the bag; with it, `fly(bay2, bay3)` is impossible; with a detour, Int-Ball flies over it |
| `push` | a crew member pushes Int-Ball aside after the last flight of a task | monitoring of `at`: retry or replan |
| `bump` | a crew member bumps Int-Ball during its first photo | monitoring of `photographed`: retry |
| `moved` | the crew moved CTB-2 (now near bay1); Int-Ball's world model still has the old position | monitoring: the belief is wrong - ask the operator, who answers `CTB-2 is at bay1` |

**Telling Int-Ball something (step 6):** `CTB-2 is at bay1` is not a goal but
knowledge from the operator. Int-Ball looks for the bag near bay1 with its
camera and, if it finds it, updates its world model. Combine it with a goal:
`CTB-2 is at bay1, inspect CTB-2`.

**Compare with last week:** run `python3 run.py --step 6 --delay 3000` and
send `inspect end-wall` - the same place as the step 3 task. The time from
sending the command until the operator sees "done" is saved to
`results/runs.csv` and shown in orange on <http://localhost:8080/results>.

## Step 7: predictive display

Back to the keyboard and the delay of session 1 - but now the operator station
helps you. With delay, the 3D view shows Int-Ball as it *was*. Your
`predict(pose, commands, rtt)` adds a green **ghost**: Int-Ball after all the
commands you have already sent. You fly the ghost; the real Int-Ball follows
one round trip later.

**The idea.** With 1 s delay each way, the newest pose was measured 1 s ago,
and everything you sent in the last 2 s had not been executed yet at that time.
The operator station knows these commands - the robot has not even received
them. Ghost = pose + the effect of these commands.

The operator station calls `predict` 20 times per second with

- `pose`: the newest `nav/pose` from the downlink, as a `Pose` (`x, y, z, yaw`
  and the velocity `vx, vy, vz` in the station frame: x towards the airlock,
  y left, z up; `teleop/prediction.py`),
- `commands`: the velocity commands Int-Ball had *not yet executed* when it
  measured that pose, as `(duration, cmd)` pairs, oldest first. `cmd` is in
  Int-Ball's *body* frame, as in step 1,
- `rtt`: the sum of the durations - how far ahead the ghost looks
  (about one round trip).

**What is already in `exercises/step7_prediction.py`:** the loop over the
commands, cut into small steps of at most `DT_MAX`; the ghost's own velocity
`vx, vy, vz`; and two helpers, `limit_change()` and `limit_speed()`. You fill
in the lines marked `TODO`:

| Sub-task | What you write | What you should see (`--delay 1000`) |
|---|---|---|
| a) | nothing - run it as it is | the ghost sits on Int-Ball, both lag ~2 s behind your keys |
| b) | dead reckoning: `to_station()` turns the command into the station frame with `yaw`; move the ghost by `vx, vy, vz` × `dt` (for now `vx, vy, vz = wx, wy, wz`: the command, at once) and turn it by `cmd.wz * dt` | the ghost reacts at once - but stops at once when you release W, Int-Ball does not |
| c) | a model of Int-Ball: replace the line `vx, vy, vz = wx, wy, wz` with `limit_change(vx, vy, vz, wx, wy, wz, MAX_ACCEL * dt)` | the ghost no longer jumps when a new pose arrives; try `--delay 3000` and short taps |
| d) (bonus) | `ghost.uncertainty`: a sphere around the ghost, e.g. growing with `rtt` | try `--jitter 500` and `--surprise obstacle` |
| e) | fly the course twice with `--course --delay 3000`: with and without the ghost (checkbox *ghost*) | compare time, collisions and waits in the terminal / `results/runs.csv` |

Why c)? Int-Ball's fans are weak: 0.40 N on 3.3 kg gives at most
`MAX_ACCEL` = 0.12 m/s². From standstill it needs about 2 s to reach full
speed (0.25 m/s), and from full speed it brakes over about 26 cm. Dead
reckoning (b) ignores this.

Add `--truth` to see in orange where Int-Ball really is right now. The *ghost*
checkbox in the 3D view hides the ghost; with the ghost on, *follow* follows
the ghost. `python3 check.py 7` tests each sub-task and, as a bonus, flies a
fixed key sequence in the simulation and measures how far your ghost is from
the real Int-Ball (b: ~10 cm at 1 s delay, c: ~2 cm).

**`--surprise obstacle`** (works in every step): when Int-Ball passes CTB-1, a
cargo bag (CTB-5) comes loose and floats into the aisle. The camera and the
range sensors show it - after the delay. The 3D view still shows it strapped
to the rack, and the ghost flies right through it: the prediction models the
*robot*, not the *world*.

## The operator station

The browser page is the system you work on: it shows only what an operator of
the real Int-Ball would see - everything that came down the (simulated) link.

| Element | What it shows |
|---|---|
| **Main camera** | JPEG frames from Int-Ball's front camera after the downlink. Top right: resolution, size per frame, frame rate as received. *image age*: how old the picture is (now − time it was taken). *NO SIGNAL*: no frame for 1.5 s. |
| **Telemetry** (below the camera) | From `nav/pose`, `status` and `range`: position, speed, attitude, battery, collisions, *cmd age* (how long ago the robot received its last command). The numbers are averaged and refreshed 4× per second. Bars: distance to the nearest surface in six directions - red below 0.15 m. |
| **3D view** | A model of Int-Ball placed at the last *received* pose inside Kibo, with its trail. *follow* keeps the view behind the robot. Step 7: the green ghost from your `predict()`. |
| **Link monitor** | Per topic, measured over the last 2 s: messages per second, data rate, latency (receive time − send time) and loss. ↓ downlink (robot → you), ↑ uplink (you → robot). |
| **Events & faults** | Collisions reported by the robot, and exceptions raised by your code (file and line). |
| **Status bar** | Connection to Python, the velocity command your `keys_to_command` produced, and the keys currently held. |
| **Task** (steps 4-6) | Command input, the plan and its progress, Int-Ball's belief, inspection photos. Arrives over the downlink (`task/status`, `task/photo`). |

## Command line

Everything about the experiment is set when you start the code. To change a
setting, press Ctrl+C and start again - the open browser tab reconnects by
itself. `python3 run.py --help` lists all options.

| Option | Meaning |
|---|---|
| `--step N` | exercise step 0..7 |
| `--solution 1,2` | use the reference solution for these exercises; with a letter only up to that sub-task, e.g. `--solution 2b` = delay + jitter (files in `solutions/step1/`, `solutions/step2/`). Steps 4-7: e.g. `--solution 4,5` or `--solution 7` |
| `--delay MS`, `--jitter MS`, `--loss PCT` | link properties (from step 2 on - before that the link is ideal) |
| `--outage START:DUR` | link down for DUR seconds, START seconds after your first key press; can be repeated |
| `--camera WxH`, `--fps F`, `--quality Q`, `--gray` | camera stream (default 800x600, 10 fps, JPEG quality 75) |
| `--course` | timed inspection task (always on in step 3, see below) |
| `--truth` | show the simulator's ground truth in the 3D view (not available in reality) |
| `--surprise NAME` | steps 4-6: `blocked`, `bump`, `push` or `moved` (see above); every step: `obstacle` (see step 7) |

## The inspection task (step 3)

Int-Ball's job on the ISS is to film for the ground team. Your task: fly from
the hatch to the far end of Kibo and into the narrow **gap above the JEM
airlock**, between the airlock and the ceiling. Face the end wall and hold still
there for 2 s. The clock starts with your first key press; the terminal tells
you when you are in position and prints the result (time, collisions, path
length, idle time, number of waits), which is also saved to `results/runs.csv`.

## Controls

| Key | Motion | Key | Motion |
|---|---|---|---|
| W / S | forward / back | Q / E | yaw left / right |
| A / D | left / right | ↑ / ↓ | look up / down |
| R / F | up / down | | |

## Repository layout

```
run.py            start the lab
check.py          automatic checks for your exercises
exercises/        <- your code goes here
teleop/           framework: simulation, robot side, operator side, server
teleop/reasoning/ on-board reasoning: world model, planner, executive (steps 4-6)
web/              operator UI (three.js)
assets/intball2/  Int-Ball2 3D model (JAXA)
results/          your course runs (CSV)
```

## Credits

Int-Ball2 model and inertia parameters: JAXA, from the
[Int-Ball2 simulator](https://github.com/jaxa/int-ball2_simulator).
Kibo interior: cut out of an ISS interior model with `tools/build_kibo.py`
3D rendering: [three.js](https://threejs.org) (MIT).
