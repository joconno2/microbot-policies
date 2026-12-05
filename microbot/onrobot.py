"""Fitness measured on the real robot, one episode per genome.

RobotEvaluator scores episodes with the overhead camera. ManualEvaluator asks
you to measure with a ruler and type the number in.
"""

import time

import numpy as np

from .fitness import follow_fitness, locomotion_fitness


class TrackingLost(RuntimeError):
    pass


def _ask(message):
    input(message + "  Press Enter when ready. ")


class RobotEvaluator:
    """fitness(genome): load it on the robot, run one episode, score it from above.

    robot      microbot.robot.Robot (or anything with load/run/stop/ping)
    tracker    has read() -> Observation or None (microbot.overhead.ArucoTracker)
    min_start  follow: the episode will not start with the target closer than this.
               When it is, you are asked to move the target or the robot.
    home       locomotion: (x, y, radius). The robot has to start inside this circle.
               None skips the check.
    ask        called with a message when a person has to reposition something.
    """

    def __init__(self, robot, tracker, spec, task, *, episode_s=10.0, period_ms=100,
                 sample_hz=10.0, min_start=0.30, touch=0.06, home=None, settle_s=0.5,
                 ask=_ask, sleep=time.sleep):
        if task not in ("follow", "locomotion"):
            raise ValueError("task must be 'follow' or 'locomotion'")
        self.robot, self.tracker, self.spec, self.task = robot, tracker, spec, task
        self.episode_s, self.period_ms, self.sample_hz = episode_s, period_ms, sample_hz
        self.min_start, self.touch, self.home, self.settle_s = min_start, touch, home, settle_s
        self.ask, self.sleep = ask, sleep
        self.episodes = 0

    def _observe(self, tries=20):
        for _ in range(tries):
            obs = self.tracker.read()
            if obs is not None and (self.task != "follow" or obs.target_xy is not None):
                return obs
            self.sleep(0.05)
        return None

    def _ready(self):
        """Wait until the start conditions hold. Returns the starting observation."""
        while True:
            obs = self._observe()
            if obs is None:
                self.ask("Overhead camera cannot see the robot tag"
                         + (" and target tag." if self.task == "follow" else "."))
                continue
            if self.task == "follow":
                d = float(np.hypot(*(obs.target_xy - obs.robot_xy)))
                if d < self.min_start:
                    self.ask(f"Target is {d:.2f} m from the robot, needs {self.min_start:.2f} m. "
                             "Move one of them.")
                    continue
            elif self.home is not None:
                hx, hy, hr = self.home
                if np.hypot(obs.robot_xy[0] - hx, obs.robot_xy[1] - hy) > hr:
                    self.ask(f"Put the robot back within {hr:.2f} m of ({hx:.2f}, {hy:.2f}).")
                    continue
            return obs

    def episode(self, genome):
        """One episode. Returns (fitness, trace) where trace is the list of observations."""
        self.robot.load(self.spec, genome)
        start = self._ready()
        self.robot.run(self.episode_s, self.period_ms)

        trace, misses = [], 0
        deadline = time.time() + 3.0 * self.episode_s + 5.0
        while self.robot.ping().running:
            obs = self.tracker.read()
            if obs is None or (self.task == "follow" and obs.target_xy is None):
                misses += 1
            else:
                trace.append(obs)
            if time.time() > deadline:
                self.robot.stop()
                raise RuntimeError("robot still reports running long after the episode should have ended")
            self.sleep(1.0 / self.sample_hz)
        self.sleep(self.settle_s)   # let it coast to a stop before the final reading
        end = self._observe()
        self.episodes += 1

        if end is None or misses > len(trace):
            raise TrackingLost(f"tags visible in {len(trace)} of {len(trace) + misses} samples")
        trace.append(end)

        if self.task == "follow":
            d0 = float(np.hypot(*(start.target_xy - start.robot_xy)))
            dists = [max(float(np.hypot(*(o.target_xy - o.robot_xy))), self.touch) for o in trace]
            return follow_fitness(dists, d0), trace
        return locomotion_fitness(start.robot_xy, end.robot_xy), trace

    def __call__(self, genome):
        for attempt in range(3):
            try:
                return self.episode(genome)[0]
            except TrackingLost as e:
                self.ask(f"Tracking lost during the episode ({e}). Check the camera view; "
                         "the episode will be repeated.")
        raise TrackingLost("tracking failed three times in a row")


class ManualEvaluator:
    """fitness(genome) with a person and a ruler in place of the overhead camera.

    follow      you put the robot start_m from the target before each episode and
                type in the distance at the end. Fitness is 1 - d_end / d_start.
                (The camera version averages the distance over the whole episode.
                The two are not comparable; pick one way of measuring and stay with it.)
    locomotion  you type in how far the robot ended from its start mark.
                Fitness is that distance in meters.
    """

    def __init__(self, robot, spec, task, *, episode_s=10.0, period_ms=100, start_m=0.5,
                 ask=None, sleep=time.sleep):
        if task not in ("follow", "locomotion"):
            raise ValueError("task must be 'follow' or 'locomotion'")
        self.robot, self.spec, self.task = robot, spec, task
        self.episode_s, self.period_ms, self.start_m = episode_s, period_ms, start_m
        self.ask = ask or (lambda message: input(message))
        self.sleep = sleep
        self.episodes = 0

    def _measure(self):
        """Ask for a distance in cm. Returns meters, or None to repeat the episode."""
        what = ("Distance from the robot to the target now"
                if self.task == "follow" else "Distance from the start mark to the robot")
        while True:
            text = self.ask(f"{what}, in cm (r = run this one again): ").strip().lower()
            if text == "r":
                return None
            try:
                cm = float(text)
            except ValueError:
                print("Type a number such as 23.5, or r.")
                continue
            if cm < 0:
                print("Distance cannot be negative.")
                continue
            return cm / 100.0

    def __call__(self, genome):
        self.robot.load(self.spec, genome)
        where = (f"{self.start_m * 100:.0f} cm from the target, at the start mark"
                 if self.task == "follow" else "on the start mark")
        while True:
            self.ask(f"Put the robot {where}. Press Enter to run the episode. ")
            self.robot.run(self.episode_s, self.period_ms)
            while self.robot.ping().running:
                self.sleep(0.2)
            d = self._measure()
            if d is None:
                continue
            self.episodes += 1
            if self.task == "follow":
                return float(1.0 - d / self.start_m)
            return float(d)
