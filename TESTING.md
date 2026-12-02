# Testing the Search Bot

Seven threads, seven behaviours and a set of sensors is not something you can
debug in the arena five minutes before the demo. Test it in levels, cheapest
first, and only move up when the level below is clean.

| level | where | command | takes | catches |
|---|---|---|---|---|
| 0 preflight | laptop | `python3 tests/preflight.py` | 2 s | rules broken, Python 3.6+ syntax |
| 1 unit checks | laptop | `python3 tests/run_checks.py` | 10 s | wrong maths, wrong state machine |
| 2 simulated mission | laptop | `python3 tests/run_mission.py` | 25 s | threading, priorities, integration |
| 2 entry point | laptop | `python3 tests/run_main.py` | 5 s | `main.py`'s own wiring and shutdown |
| 2 bench script | laptop | `python3 tests/run_bench_sim.py` | 15 s | that the bench script itself works |
| 3 bench test | EV3 | `python3 brick_bench_test.py` | 1 min | motor polarity, gyro sign, turn error |
| 4 arena trials | lab | this document | 30 min | everything the simulator cannot model |

All the laptop commands at once:

```
python3 tests/run_all.py
```

`tests/` is a development tool. It is not part of the submission and nothing
in `search_bot/` imports it.

---

## Level 0 — preflight (no brick, no simulator)

```
python3 tests/preflight.py
```

It only reads the source and checks it against the brief:

1. every file parses as **Python 3.5** (the brick's version — f-strings and
   other 3.6+ syntax would run on your laptop and fail on the EV3),
2. no `sleep()`, no `on_for_seconds()`, no `while` loop inside any
   `action()` or `take_control()`,
3. seven stand-alone behaviour classes, each with `take_control()`,
   `action()`, `PRIORITY` and `NAME`,
4. the priorities are 0–6, one each, in brief order,
5. sensors are only touched through `SensorManager`,
6. motors are only touched by `Robot`,
7. `main.py` registers all seven behaviours,
8. `main.py` stops the motors and joins the threads in a `finally` block,
9. `config.py` has no constant defined twice.

Expected last line: `All 9 checks passed.`

This is the level that catches the mistake you cannot see on a laptop:
Python 3.5 compatibility, and an accidental blocking call that would freeze
the arbitrator on the brick but look fine in a quick test.

---

## Level 1 — unit checks

```
python3 tests/run_checks.py
```

Nine sections, each one small enough that a failure tells you which piece of
logic is wrong:

* **angles** — `wrap_angle` and a physical turn across the 0/360 seam, to
  prove the robot turns the 30° the short way and not 330° the long way.
* **Timer** — starts at 0, measures real time, `reset()` works.
* **Move** — reverse distance from the encoders, the heading held during a
  reverse, `MOVE_TIMEOUT` on a jammed robot, and two behaviours not sharing
  one `Move` object.
* **motor write cache** — 20 identical `drive()` calls write twice, not 40;
  a real change is still written immediately.
* **odometry** — the (x, y) from the encoders agrees with the distance
  actually travelled.
* **light thresholds** — every shade boundary, including the exact values.
* **debounce** — 0.15 s of black is ignored, 0.25 s is accepted, and a
  one-tick glitch does not leave a timer running.
* **priority** — with various sets of flags raised, the right behaviour wins;
  nobody asking means nothing runs.
* **survivor** — a nearby wall is not a rescue, a single bad echo is not a
  rescue, and a real reading is not believed before `RESCUE_CONFIRM_TIME`.

Expected last line: `All 9 sections passed.`

This suite has already earned its keep: it found two real bugs in the robot
code (the reverse steering correction had the wrong sign, so a reversing
robot curved away from its heading, and the odometry added millimetres into
centimetre coordinates, a 10× position error).

---

## Level 2 — the simulated mission

```
python3 tests/run_mission.py
```

This runs the **real** `search_bot` code — same classes, same seven threads,
same arbitrator — on top of a fake `ev3dev2` (`tests/fakes/`) and a small
2-D world (`tests/sim_world.py`):

* two wheels on a 12 cm track, encoders in degrees, a gyro that reports the
  true heading, and a right wheel that runs 3 % slow so the controllers have
  something to correct,
* tall features the ultrasonic sensor can see, low features only the bumper
  can feel, and floor patches that set the light reading,
* physics at 250 Hz in its own thread, so the headings and distances are
  integrated the way the brick would.

The script then does what the arena would do, one behaviour at a time, and
checks the response: place water under the robot, wait for the hazard
manoeuvre, measure the reverse and the turn, and so on.

Your numbers will differ slightly from run to run (the light readings have
noise, and the simulation is real-time): the checks have tolerances, usually
±5° on a turn and ±2 cm on a distance.

**A passing run looks like this** (abridged):

```
[0] SEARCH - priority 0, always asking for control
  [ok]   starts facing North (heading 0)
  [ok]   drives forward (8.7 cm in 0.6 s)
...
[2] HAZARD - dark grey water: reverse 10 cm, turn 135 deg left
  [ok]   takes control from Search
  [ok]   counts exactly one hazard
  [ok]   reversed 10.1 cm (target 10)
  [ok]   turned -133 deg against Turn_Direction (target -135)
...
[5] SURVIVOR - black patch: beacon, sweep, rescue robot
  [ok]   beeps once per ALERT_PERIOD (3 beeps in 0.8 s)
  [ok]   swept the sensor round before finding it (+56 deg)
...
RESULT: every check passed
```

It finishes with a summary you can quote in the report: behaviour order,
mission time, estimated pose, hazard/block counts, terrain, turn direction,
sound events, and confirmation that every thread stopped and both motors are
off.

### Run the real entry point

```
python3 tests/run_main.py
```

`run_mission.py` builds the program with its own wiring. This test runs
`search_bot/main.py` itself: the one second gyro settle, `robot.reset()`,
the arbitrator start, the main loop and the `finally` shutdown. It presses
the brick's Left button two seconds in and checks that the mission was
running, the program returned, the screen ended on `BUTTON`, the tune played
and both motors stopped.

It exists so `main.py` cannot quietly drift away from what the tests check.

### Run one behaviour on its own

```
python3 tests/run_mission.py --only hazard
python3 tests/run_mission.py --only ultrasound
python3 tests/run_mission.py --only survivor
python3 tests/run_mission.py --only button
```

Names: `search terrain hazard ultrasound bumper survivor button`.

### Write your own scenario

A step is an ordinary function in `tests/run_mission.py`, and the helpers are
just method calls:

```python
def step_my_test(session):
    prepare(session)                                  # settle + fresh leg
    W.add_ahead(30, 16, 16, 'wall', 'brick')          # tall block 30 cm ahead
    session.wait_until(lambda: session.current_name() == 'ULTRASOUND', 10.0,
                       'the brick to be seen')
```

Useful world calls: `add_ahead(distance, width, depth, kind, label, value)`,
`add_under(value)`, `add_at(x, y, width, depth, angle, kind, label)`,
`remove(label)`, `clear_features()`. Kinds are `wall` (tall), `low` (short),
`patch` (floor colour) and `rescue`.

**The timings are shortened for testing** (`Leg_Time` 2.5 s instead of 4 s,
sweep 0.4 s instead of 5 s) so a mission takes 20 s instead of 3 minutes.
`config.py` keeps the brief's values; only the test process overrides them,
and the run prints what it used. Do not quote simulated timings as if they
were measured on the brick.

---

## Level 3 — bench test on the brick

This is the level the simulator cannot replace, because it measures the
physical robot.

### Copy the files

```
scp -r search_bot robot@ev3dev.local:~
scp tests/brick_bench_test.py robot@ev3dev.local:~/search_bot/
ssh robot@ev3dev.local          # password: maker (default)
cd ~/search_bot
```

### Run it

```
python3 brick_bench_test.py
```

Put the robot on the floor with about a metre of clear space; it drives
forward and turns three times. It checks, in order:

| check | what it proves | if it fails |
|---|---|---|
| left motor (B) | the motor turns and the encoder counts forward | cable, port letter, dead motor |
| right motor (C) | same for the right | same |
| turning right raises heading | motor wiring and `GYRO_SIGN` agree | set `GYRO_SIGN = -1` in `config.py`, or swap the two motor cables |
| `turn_to` 90° accuracy ×3 | the real turn error and how long a 90° turn takes | stops short: raise `TURN_KP`; overshoots and comes back: lower `MAX_TURN_SPEED` |
| straight drift, 2 s open loop | the wheel mismatch, in degrees | quote it in the report as the open-loop heading error |
| light / ultrasonic / touch | the sensors return sane numbers | wrong port, wrong mode, unplugged |

The script prints the numbers and never edits `config.py` — you decide.

### Calibrate the light sensor

```
python3 calibrate.py
```

Put the robot on each of the five shades in turn and note the `light` value
after it settles. Then in `config.py`:

1. put the five readings in `SHADE_READINGS`,
2. recompute `SHADE_THRESHOLDS` as the halfway point between neighbours,
   e.g. white 78 and light grey 59 give `(78 + 59) / 2 = 68.5`,
3. re-run `tests/run_checks.py` on the laptop if you like — the threshold
   test uses the config values, so it will follow your numbers.

Check the ultrasonic against a ruler at 10, 20 and 30 cm. The NXT sensor is
a beam, not a laser: at the edge of a brick it reads the background, so aim
it at the middle of the target.

### The four numbers to write down

| measurement | value | used by |
|---|---|---|
| `GYRO_SIGN` that passed | | every turn |
| worst `turn_to` 90° error | | `TURN_TOLERANCE`, report |
| time for one 90° turn | | `BEACON_SWEEP_PERIOD` feasibility, report |
| straight drift over 2 s | | report (open-loop error) |

---

## Level 4 — arena trials

Now the real thing. Run each behaviour deliberately before you run the whole
mission; when something misbehaves you will know which one it was.

### Deliberate drills

| behaviour | how to trigger it on purpose | pass |
|---|---|---|
| 0 Search | clear floor | straight legs, 90° turns, the step across, direction flips each cycle |
| 1 Terrain | drive over white → light grey | one beep, `TERRAIN / Grassland`, slower legs |
| 2 Hazard | put a water patch in front | stop, reverse 10 cm, turn 135° against `Turn_Direction`, `Haz 1` |
| 3 Bumper | put a low block in front | stop, reverse 15 cm, turn 90° against `Turn_Direction`, `Blk 1` |
| 4 Ultrasound | hold a brick 20 cm in front | creep to 15 cm, turn 90° with `Turn_Direction` |
| 5 Survivor | put it on black | beacon once a second, 30° sweep every 5 s, `RESCUE ARRIVED` + 2 s tone |
| 6 Button | press the brick's **Left** button | victory tune, program exits |

For the survivor drill, remember the two deliberate guards: the robot must
see **clear space first** (≥ 30 cm), and the rescue robot has to stay within
25 cm for 0.3 s. Approach from the open side and stand still in the beam —
a rescue robot that walks past during a sweep is missed.

### The run card

Do at least five full runs and write each one down. This table is worth more
in the report than any single successful run.

| run | time to survivor | hazards | blocks | terrain changes | stuck? | notes |
|---|---|---|---|---|---|---|
| 1 | | | | | | |
| 2 | | | | | | |
| 3 | | | | | | |
| 4 | | | | | | |
| 5 | | | | | | |

Things worth recording when they happen:

* where the robot was when it found the survivor (screen `x`, `y`),
* whether the lawnmower covered the arena or left gaps,
* whether `Turn_Direction` flipping after three manoeuvres helped or hurt,
* any manoeuvre that repeated because the water patch was wider than 10 cm
  (expected: it reverses again after the turn if it is still on water).

---

## When something goes wrong

| symptom | likely cause | what to change |
|---|---|---|
| spins instead of driving straight | one motor cable or port swapped | bench test, then swap the cables |
| turns left when it should turn right | gyro mounted upside down | `GYRO_SIGN = -1` |
| turns overshoot and come back | too much speed, slippery floor | lower `MAX_TURN_SPEED` (and `TURN_KP` if it oscillates) |
| turns stop short of the target | friction, or the battery is low | raise `TURN_KP` a little |
| water never detected | thresholds too high for this lighting | recalibrate `SHADE_THRESHOLDS` |
| everything reads as black | light sensor unplugged or in the wrong mode | `calibrate.py`, check port 2 |
| bumper fires by itself | touch sensor held in by the wiring | `calibrate.py`, slacken the cable |
| ultrasonic fires at nothing | reflective floor or a chair leg in the beam | check the 20 cm reading against a ruler |
| nothing happens for the first second | not a fault: `main.py` holds the robot still for 1 s so the gyro settles | wait |
| survivor triggers on white | thresholds too high | recalibrate |
| rescue never detected | no clear space seen first, or the beam is pointing away | approach from the open side, wait for a sweep |
| Ctrl-C leaves the motors running | should not happen: `finally` calls `shutdown()` | if it does, pull the battery and tell me |

---

## What the simulation cannot tell you

Be honest about this in the report. The simulated mission proves the
**logic**: the state machines, the priority order, the threading, the
shutdown, the maths. It cannot prove:

* that the light thresholds match your room,
* which way the motors are wired,
* the real turn accuracy, wheel slip, or how the robot behaves on sand,
* how wide the ultrasonic beam really is, or how it lies about soft targets,
* how fast the brick actually runs seven Python threads (it will be slower
  than the laptop, which is fine — everything is timed with `Timer`, not
  with cycle counts, but the turns will feel different).

Those are exactly the things the bench test and the arena trials measure,
which is why the levels are in this order.

---

## If you have to show that you tested it

Five minutes, three things:

1. `python3 tests/run_all.py` — preflight, the unit checks, the simulated
   mission, the real entry point and the bench script, all green in under a
   minute.
2. `python3 tests/run_mission.py --only survivor` — the latched state
   machine, the beacon, the sweep and the arrival tone in under a minute.
3. `python3 brick_bench_test.py` on the brick, and one arena run with the
   run card above filled in.

The report can then quote the four bench numbers and the run-card table,
and say which checks were run on the laptop and which on the brick.

---

## If you are asked how it was tested

One paragraph you can say out loud:

> "The program itself is unchanged. The harness only replaces the `ev3dev2`
> library with a fake one, and a small two-dimensional world computes what
> the sensors would read: wheel motion, heading, the light reading under the
> robot and the distance to a wall. The same seven threads and state
> machines then run against realistic inputs, while a scenario script puts
> water, a brick, a low block and a survivor in the robot's path and checks
> every manoeuvre: how far it reversed, how far it turned, the counters, the
> screen and the sound. Separate unit checks cover the maths and the
> survivor guards, a static check enforces the brief's rules, and a bench
> script on the brick measures the real motors, gyro sign and turn
> accuracy."

The harness is a development tool, not a shortcut: every number it checks
against comes from `config.py` or the brief, and you should be able to run
any of these commands and explain what it checks. The notes above are that
explanation.
