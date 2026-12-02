# Search Bot — Mobile Robotics Capstone (Project A)

Python 3.5 / EV3Dev2 implementation of the seven behaviours in the
*Search Bot* brief, on the threaded Subsumption framework from the lectures.

---

## 1. What is in each file

| file | contents |
|---|---|
| `main.py` | builds the sensors, robot and arbiter, adds the seven behaviours, starts the mission |
| `config.py` | **every number** — speeds, times, thresholds, gains, calibration readings |
| `subsumption.py` | `Timer`, `Behavior` (base class) and `Arbitrator` (the framework) |
| `sensors.py` | `SensorManager` — all four sensors + the brick buttons, and the 0.2 s shade debounce |
| `outputs.py` | `Screen` (LCD) and `Speaker` (non-blocking tones) |
| `robot.py` | motors, odometry, heading P controllers, the `Move` helper, shared mission state |
| `b_search.py` | Behaviour 0: Search (lawnmower) |
| `b_terrain.py` | Behaviour 1: Terrain |
| `b_hazard.py` | Behaviour 2: Hazard (water) |
| `b_bumper.py` | Behaviour 3: Bumper (low block) |
| `b_ultrasound.py` | Behaviour 4: Ultrasound (tall brick / wall) |
| `b_survivor.py` | Behaviour 5: Survivor (latched state machine) |
| `b_button.py` | Behaviour 6: Button (victory tune + exit) |
| `calibrate.py` | prints live sensor values so you can do the lab calibration |

Copy the whole folder to `/home/robot/search_bot` on the brick and run
`python3 main.py`.

---

## 2. Build and test it in this order

You cannot test seven behaviours at once. Do them in this order, and only
move on when the current one is reliable.

### Step 1 — Wiring and ports
Touch → 1, light → 2, ultrasonic → 3, gyro → 4, motors → B and C.
Run `python3 calibrate.py` and check that every value in the printout
changes when it should. If the light value is stuck at 0 your sensor is in
the wrong mode; if the gyro starts drifting the robot was moving at startup.

### Step 2 — Calibrate the light sensor (needed by Behaviours 1, 2 and 5)
Put the robot on each shade in turn and note the `light` value after it
settles. Fill in `SHADE_READINGS` in `config.py`, then recompute the four
thresholds as the halfway point between neighbours, e.g.
white 80 and light grey 60 give `(80 + 60) / 2 = 70`.
Put those numbers in `SHADE_THRESHOLDS` **and** in the report.

### Step 3 — Check the gyro direction
Put the robot down facing North, reset, then turn it 90° to the right by
hand. `Hdg` must go to 090. If it goes to 270, set `GYRO_SIGN = -1` in
`config.py` — that single number fixes every turn in the project.

### Step 4 — Behaviour 0 alone
You can watch it on its own without touching `main.py`:

```
python3 ../tests/run_mission.py --only search
```

(or temporarily comment out the other six `arbitrator.add(...)` lines and
run it on the brick). You should see a clean lawnmower: straight, 90° right, 1 s step,
90° right, then the pattern turns left for the next leg. Tune
`STRAIGHT_KP`, `TURN_KP` and `MAX_TURN_SPEED` until the turns settle without
oscillating. Watch `x` and `y` on the screen: drive 1 m by hand and check
the numbers agree with a tape measure; adjust `WHEEL_DIAMETER_MM` if not.

### Step 5 — Behaviours 2, 3, 4 (the avoidance manoeuvres)
Re-enable one at a time. For each one, measure the reverse distance with a
ruler and the turn with the gyro `Hdg` reading. If the reverse comes up
short, the wheel is slipping — check `MOVE_TIMEOUT` is not cutting it off.

### Step 6 — Behaviour 1 (terrain)
Re-enable it and drive the robot by hand across a shade boundary. It should
beep once, show the new terrain and change the leg length. Cross white →
black quickly: it must **not** report grassland, sand or water on the way
(because of `SHADE_SETTLE_TIME = 0.2`).

### Step 7 — Behaviour 5 (survivor)
Sit the robot on the black patch. You should get `SURVIVOR FOUND`, the
beacon once a second, a 30° sweep every 5 s, and `RESCUE ARRIVED` + the 2 s
tone when you walk up in front of it after it has seen clear space.

### Step 8 — Behaviour 6 and the full mission
Left button = stop, tune, exit. Then run the whole thing on the real arena.

---

## 3. How the framework works (for the report)

```
behaviour thread  :  wants_control = take_control()      every 10 ms
arbiter thread    :  sensors.update()  ->  update_odometry()
                     winner = highest PRIORITY with wants_control
                     winner.action()                     every 10 ms
```

Three rules make it work:

1. **`action()` never blocks.** Every delay is a `Timer` compared against
   the current time, and every move is a state machine that is re-entered
   once per cycle. That is why there is no `sleep()` and no
   `on_for_seconds()` anywhere in the behaviours.
2. **A manoeuvre holds its own control.** Each avoidance behaviour returns
   `True` from `take_control()` while its state machine is not `IDLE`, so it
   cannot be interrupted by its own trigger half way through.
3. **Priority is a number.** `PRIORITY` is the behaviour number from the
   brief, so the highest number really does win. Requests are kept as a flag
   per behaviour rather than a queue, so two behaviours asking at nearly the
   same moment still resolve by priority instead of alternating.
4. **Shared state that two behaviours can touch is not shared.** Each
   reversing behaviour owns its own `Move` object; if they shared one inside
   `Robot`, a bumper manoeuvre starting mid-reversal would overwrite the
   hazard's start position and distance, and the hazard would finish its
   reverse at the wrong place.

---

## 4. Calculations the report will ask for

One encoder degree of wheel rotation:

```
C  = pi * d          = pi * 56 mm          = 175.93 mm per revolution
mm per degree        = 175.93 / 360        = 0.4887 mm/degree
```

So the encoder targets are:

```
reverse 10 cm (Hazard)   : 100 mm / 0.4887 = 204.6 degrees
reverse 15 cm (Bumper)   : 150 mm / 0.4887 = 306.9 degrees
```

The code never works in degrees: `Move.update()` converts the encoder
counts back to millimetres with `MM_PER_DEGREE` and compares with the
requested distance, so you can ask for any distance you like. The (x, y)
position converts to centimetres with `CM_PER_DEGREE`, because the rest of
the program displays position in cm.

Odometry (Lecture 2, with the heading taken from the gyro as the brief says):

```
ds     = (ds_right + ds_left) / 2
x     += ds * sin(theta)
y     += ds * cos(theta)        theta clockwise from North
```

Ultrasound P controller:

```
error = distance - 15 cm        speed = Kp * error        Kp = 3 %/cm
```

---

## 5. Things that will bite you in the lab

* **Light sensor drift.** Recalibrate every session. Mount it about 1 cm
  above the floor and shield it from the room lights.
* **The gyro must be still when you press run.** `Robot.reset()` clears it;
  if the brick was moving you will start with a random heading.
* **`MOVE_TIMEOUT`.** If the robot is against a wall the encoder reverse can
  never finish, so `update_move()` gives up after 6 s. Without it, one jammed
  manoeuvre would lock out every other behaviour.
* **Blocked wheels.** `stop_action = 'brake'` is deliberate: it stops the
  robot rolling on the sand.
* **Turn tuning is battery dependent.** A flat battery turns more slowly and
  overshoots more; re-tune if the robot starts weaving.
* **`RESCUE_CONFIRM_TIME` is deliberate.** The arrival decision is one-shot,
  so one bad ultrasonic echo must not be able to end the mission. The
  downside is that a rescue robot only briefly in view will be missed — let
  it stand in front of the beam for a moment during the demo.

---

## 6. Testing without the robot

A test harness lives next to this folder, in `../tests` (it is a development
tool, not part of the submission). It runs this exact code against a fake
`ev3dev2` package with wheel physics, a gyro, a light sensor and an
ultrasonic sensor:

```
python3 ../tests/preflight.py    # brief rules and Python 3.5 grammar
python3 ../tests/run_checks.py   # focused checks of the maths and state machines
python3 ../tests/run_mission.py   # all seven behaviours, real threads
python3 ../tests/run_mission.py --only hazard   # one behaviour at a time
```

The simulated mission takes the robot through
`SEARCH → TERRAIN → HAZARD → ULTRASOUND → BUMPER → SURVIVOR → BUTTON`,
measures each manoeuvre against its target, and fails loudly if a behaviour
does not take control, does not finish its state machine, or does not hand
control back cleanly.

The checks cover the cases you would otherwise only meet on the brick: a
turn across the 0/360 seam, a jammed robot giving up after `MOVE_TIMEOUT`,
two behaviours' moves not sharing state, repeated motor commands being
suppressed, the reverse holding its heading, the odometry agreeing with the
distance travelled, and the survivor refusing a nearby wall, a single bad
echo, and a close reading that has not persisted for
`RESCUE_CONFIRM_TIME`.

That proves the state machines, the arbiter and the geometry, but not the
real sensors, motor directions or timings — those are measured by
`brick_bench_test.py` and the arena trials described in `../TESTING.md`.
