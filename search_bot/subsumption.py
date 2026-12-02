"""
subsumption.py - the threaded Subsumption framework from the lectures,
trimmed down to the three classes this project needs.

    Timer       the "stopwatch" used instead of sleep()
    Behavior    base class for one behaviour (a thread)
    Arbitrator  the thread that picks the winner and calls its action()

HOW IT WORKS
------------
1. Every behaviour runs in its own thread.  Its only job is to keep its
   `wants_control` flag up to date by calling take_control() ten times a
   second.
2. A behaviour that has started a manoeuvre keeps its flag up until the
   manoeuvre is finished, so nothing can interrupt it half way through.
3. The arbitrator looks at every flag, picks the highest-priority behaviour
   that is asking, and calls its action() once.  Everyone else is ignored,
   which is exactly what "suppression" means in the Subsumption
   architecture.

WHY A FLAG AND NOT A LIST OF REQUESTS
-------------------------------------
If the arbitrator emptied a queue of requests every cycle, a behaviour would
only win if its request happened to land in the same 10 ms window as the
arbitrator's.  Two behaviours asking at almost the same moment would take
control alternately, whatever their priorities - the robot stutters between
Search and Hazard instead of finishing the avoidance.  Keeping one flag per
behaviour means the comparison is always between the same two numbers, so
the higher priority always wins.

THE ONE RULE
------------
Nothing inside action() may block.  If action() called sleep(2) the
arbitrator would freeze for two seconds and every sensor would be ignored.
That is why every delay in this project is done with a Timer plus a small
state machine instead of sleep() or on_for_seconds().
"""

import time
from threading import Thread

import config


# ---------------------------------------------------------------------------
# Timer
# ---------------------------------------------------------------------------
class Timer(object):
    """A stopwatch.

    Instead of sleeping, a behaviour notes the time something started and
    compares it with the time now.  The arbitrator never has to wait.
    """

    def __init__(self):
        self.start_time = time.monotonic()
        self.started = False

    def start(self):
        self.start_time = time.monotonic()
        self.started = True

    def restart(self):
        self.start()

    def elapsed(self):
        """Seconds since start() was last called (0 if never started)."""
        if not self.started:
            return 0.0
        return time.monotonic() - self.start_time

    def reset(self):
        """Forget the start time, so elapsed() reads 0 until started again."""
        self.started = False
        self.start_time = time.monotonic()


# ---------------------------------------------------------------------------
# Behavior
# ---------------------------------------------------------------------------
class Behavior(Thread):
    """Base class for one behaviour.

    Subclasses must set PRIORITY and NAME and override take_control() and
    action().  PRIORITY is the behaviour number in the brief, so Search = 0
    (lowest) and Button = 6 (highest).
    """

    PRIORITY = 0
    NAME = 'BEHAVIOR'

    def __init__(self, arbitrator):
        Thread.__init__(self, name=self.NAME, daemon=True)
        self.arbitrator = arbitrator
        self.sensors = arbitrator.sensors
        self.robot = arbitrator.robot
        self.screen = arbitrator.screen
        self.speaker = arbitrator.speaker
        self.alive = True
        self.wants_control = False

    def run(self):
        """Thread body: refresh the flag that says "I want control"."""
        while self.alive:
            self.wants_control = self.take_control()
            time.sleep(config.LOOP_DELAY)

    def take_control(self):
        """Return True while this behaviour wants control of the robot.

        This must be quick.  It may read sensors, but it must never move the
        motors or block.
        """
        return False

    def action(self):
        """Do one small step of the behaviour.  Must not block."""
        pass


# ---------------------------------------------------------------------------
# Arbitrator
# ---------------------------------------------------------------------------
class Arbitrator(Thread):
    """Runs whatever behaviour has the highest priority."""

    def __init__(self, sensors, robot, screen, speaker):
        Thread.__init__(self, name='Arbitrator', daemon=True)
        self.sensors = sensors
        self.robot = robot
        self.screen = screen
        self.speaker = speaker
        self.behaviours = []
        self.current = None
        self.running = True

    def add(self, behaviour):
        self.behaviours.append(behaviour)

    def start(self):
        """Start every behaviour thread, then start arbitrating."""
        for behaviour in self.behaviours:
            behaviour.start()
        Thread.start(self)

    def run(self):
        while self.running:
            # 1. shared housekeeping, every cycle, whatever the winner is
            self.sensors.update()          # 0.2 s light-sensor debounce
            self.robot.update_odometry()   # dead reckoning from the encoders

            # 2. highest priority wins, everything else is suppressed
            winner = self.choose()
            if winner is not None:
                self.current = winner
                winner.action()

            time.sleep(config.LOOP_DELAY)

    def choose(self):
        """Return the highest-priority behaviour that wants control."""
        best = None
        for behaviour in self.behaviours:
            if not behaviour.wants_control:
                continue
            if best is None or behaviour.PRIORITY > best.PRIORITY:
                best = behaviour
        return best

    def stop(self):
        self.running = False

    def shutdown(self):
        """Stop the threads and the motors.  Called by main() at the end."""
        self.running = False
        for behaviour in self.behaviours:
            behaviour.alive = False
        self.robot.stop()          # stop moving before waiting for threads
        for behaviour in self.behaviours:
            behaviour.join(1.0)
        self.join(1.0)
