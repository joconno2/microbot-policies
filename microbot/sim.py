"""A small arena simulator that renders what the robot's camera would see.

It exists to run the whole pipeline on a laptop and to seed on-robot evolution.
The robot is a differential drive: two outputs, left and right wheel. The
motion model is plain kinematics with placeholder constants. Measure the real
robot (`microbot drive --track`) and set v_max and track before trusting sim
fitness.

World frame: x and y on the floor in meters, z up. The robot pose is (x, y, theta).
The camera sits at the robot center, cam_h above the floor, looking along theta.
"""

from dataclasses import asdict, dataclass

import numpy as np

from .fitness import follow_fitness, locomotion_fitness

TASKS = ("follow", "locomotion")


@dataclass
class SimConfig:
    # arena
    arena_x: float = 1.2
    arena_y: float = 1.2
    wall_h: float = 0.12
    tile: float = 0.10          # floor checker size
    # robot
    robot_r: float = 0.03
    v_max: float = 0.12         # m/s at full command
    track: float = 0.05         # wheel separation, meters
    deadband: float = 0.08      # commands smaller than this do nothing
    motor_noise: float = 0.10   # multiplicative, per step
    dt: float = 0.1             # control period, seconds
    # camera
    frame_w: int = 160
    frame_h: int = 120
    cam_h: float = 0.04
    fov_deg: float = 62.0       # horizontal
    pixel_noise: float = 4.0    # gray levels, per pixel per frame
    # target
    target_r: float = 0.03
    target_speed: float = 0.0   # m/s. Above zero the target wanders and the task is following.
    start_min: float = 0.35     # start distance to target, meters
    start_max: float = 0.80
    start_bearing_deg: float = 180.0   # target starts within this angle of straight ahead
    # Appearance, gray levels before per-episode gain and offset. The target is
    # the brightest thing in the arena by a clear margin. A policy that reads a
    # few pixel intensities needs that, in the simulator and on the real floor.
    floor_a: float = 80.0
    floor_b: float = 105.0
    walls: tuple = (70.0, 90.0, 110.0, 125.0)   # x=0, x=max, y=0, y=max
    sky: float = 50.0
    target_gray: float = 245.0
    randomize: bool = True      # per-episode gain, offset and target brightness

    n_out = 2                   # left wheel, right wheel

    def to_dict(self):
        return asdict(self)


class Sim:
    """One arena. reset(seed) then step(command) repeatedly; frame() is the camera image."""

    def __init__(self, cfg: SimConfig, task: str = "follow"):
        if task not in TASKS:
            raise ValueError(f"task must be one of {TASKS}")
        self.cfg, self.task = cfg, task
        w, h = cfg.frame_w, cfg.frame_h
        f = (w / 2.0) / np.tan(np.radians(cfg.fov_deg) / 2.0)
        px, py = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
        # Ray directions in the camera frame: 1 forward, left positive, up positive.
        self._left = (-(px - w / 2.0) / f).ravel()
        self._up = (-(py - h / 2.0) / f).ravel()
        self.reset(0)

    # ---- episode state -------------------------------------------------

    def reset(self, seed: int):
        c = self.cfg
        self.rng = np.random.default_rng(seed)
        r = self.rng
        m = c.robot_r + 0.02
        for _ in range(200):
            self.pos = np.array([r.uniform(m, c.arena_x - m), r.uniform(m, c.arena_y - m)])
            if self.task != "follow":
                break
            d = r.uniform(c.start_min, c.start_max)
            a = r.uniform(0, 2 * np.pi)
            self.target = self.pos + d * np.array([np.cos(a), np.sin(a)])
            tm = c.target_r + 0.02
            if tm < self.target[0] < c.arena_x - tm and tm < self.target[1] < c.arena_y - tm:
                break
        else:
            raise RuntimeError("could not place the target; start_min is too large for the arena")
        self.theta = r.uniform(-np.pi, np.pi)
        if self.task == "follow":
            to_target = self.target - self.pos
            bearing = np.radians(c.start_bearing_deg)
            self.theta = np.arctan2(to_target[1], to_target[0]) + r.uniform(-bearing, bearing)
        self.has_target = self.task == "follow"
        self.target_heading = r.uniform(0, 2 * np.pi)
        self.gain = r.uniform(0.8, 1.2) if c.randomize else 1.0
        self.offset = r.uniform(-15, 15) if c.randomize else 0.0
        self.target_level = c.target_gray * (r.uniform(0.85, 1.0) if c.randomize else 1.0)
        self.start = self.pos.copy()
        self.d0 = self.distance()
        self.t = 0
        self.dists = []
        return self.frame()

    def distance(self):
        """Robot center to target center, never less than touching distance."""
        if self.task != "follow":
            return 0.0
        c = self.cfg
        return max(float(np.hypot(*(self.target - self.pos))), c.robot_r + c.target_r)

    # ---- camera --------------------------------------------------------

    def frame(self) -> np.ndarray:
        c = self.cfg
        ct, st = np.cos(self.theta), np.sin(self.theta)
        dx = ct - st * self._left
        dy = st + ct * self._left
        dz = self._up
        ox, oy = self.pos

        with np.errstate(divide="ignore", invalid="ignore"):
            tx = np.where(dx > 0, (c.arena_x - ox) / dx, np.where(dx < 0, -ox / dx, np.inf))
            ty = np.where(dy > 0, (c.arena_y - oy) / dy, np.where(dy < 0, -oy / dy, np.inf))
            t_floor = np.where(dz < 0, c.cam_h / -dz, np.inf)
        t_wall = np.minimum(tx, ty)
        wall_id = np.where(tx <= ty, np.where(dx > 0, 1, 0), np.where(dy > 0, 3, 2))
        wall_gray = np.asarray(c.walls)[wall_id]
        wall_z = c.cam_h + t_wall * dz

        img = np.where(wall_z <= c.wall_h, wall_gray, c.sky)
        on_floor = t_floor < t_wall
        tf = np.where(on_floor, t_floor, 0.0)
        fx, fy = ox + tf * dx, oy + tf * dy
        checker = (np.floor(fx / c.tile) + np.floor(fy / c.tile)) % 2
        img = np.where(on_floor, np.where(checker > 0, c.floor_a, c.floor_b), img)
        t_scene = np.minimum(t_floor, t_wall)

        if self.has_target:
            # Sphere resting on the floor.
            cx, cy, cz = self.target[0] - ox, self.target[1] - oy, c.target_r - c.cam_h
            a = dx * dx + dy * dy + dz * dz
            b = dx * cx + dy * cy + dz * cz
            disc = b * b - a * (cx * cx + cy * cy + cz * cz - c.target_r ** 2)
            with np.errstate(invalid="ignore"):
                t_hit = (b - np.sqrt(disc)) / a
            hit = (disc > 0) & (t_hit > 0) & (t_hit < t_scene)
            img = np.where(hit, self.target_level, img)

        img = img * self.gain + self.offset
        if c.pixel_noise > 0:
            img = img + self.rng.normal(0.0, c.pixel_noise, img.shape)
        return np.clip(img, 0, 255).astype(np.uint8).reshape(c.frame_h, c.frame_w)

    # ---- dynamics ------------------------------------------------------

    def _velocity(self, cmd):
        c = self.cfg
        u = np.clip(np.asarray(cmd, dtype=float).ravel(), -1, 1)
        u = np.where(np.abs(u) < c.deadband, 0.0, u)
        left, right = u[0], u[1]
        return c.v_max * (left + right) / 2.0, c.v_max * (right - left) / c.track

    def step(self, cmd):
        """Apply a motor command for one control period. Returns the next frame."""
        c = self.cfg
        v, w = self._velocity(cmd)
        if c.motor_noise > 0:
            v *= 1.0 + self.rng.normal(0, c.motor_noise)
            w *= 1.0 + self.rng.normal(0, c.motor_noise)
        self.theta = (self.theta + w * c.dt + np.pi) % (2 * np.pi) - np.pi
        self.pos = self.pos + v * c.dt * np.array([np.cos(self.theta), np.sin(self.theta)])
        self.pos[0] = np.clip(self.pos[0], c.robot_r, c.arena_x - c.robot_r)
        self.pos[1] = np.clip(self.pos[1], c.robot_r, c.arena_y - c.robot_r)

        if self.has_target:
            if c.target_speed > 0:
                self._move_target()
            # The target is solid: the robot stops at its surface.
            gap = self.pos - self.target
            d = float(np.hypot(*gap))
            touch = c.robot_r + c.target_r
            if 1e-9 < d < touch:
                self.pos = self.target + gap * (touch / d)

        self.t += 1
        self.dists.append(self.distance())
        return self.frame()

    def _move_target(self):
        c = self.cfg
        self.target_heading += self.rng.normal(0, 0.3)
        step = c.target_speed * c.dt * np.array([np.cos(self.target_heading),
                                                 np.sin(self.target_heading)])
        nxt = self.target + step
        m = c.target_r + 0.02
        if not (m < nxt[0] < c.arena_x - m and m < nxt[1] < c.arena_y - m):
            self.target_heading += np.pi
            nxt = self.target - step
        self.target = nxt

    # ---- fitness -------------------------------------------------------

    def fitness(self) -> float:
        if self.task == "follow":
            return follow_fitness(self.dists, self.d0)
        return locomotion_fitness(self.start, self.pos)


def rollout(sim: Sim, policy, seed: int, steps: int) -> float:
    """Run one episode. policy needs reset() and step(frame)."""
    frame = sim.reset(seed)
    policy.reset()
    for _ in range(steps):
        frame = sim.step(policy.step(frame))
    return sim.fitness()


class SimEvaluator:
    """fitness(genome) = mean over fixed training episodes. Picklable, so it works with a process pool."""

    def __init__(self, spec, cfg: SimConfig, task: str, seeds, steps: int):
        if spec.n_out != cfg.n_out:
            raise ValueError(f"spec has {spec.n_out} outputs, the robot has {cfg.n_out} wheels")
        if (spec.frame_w, spec.frame_h) != (cfg.frame_w, cfg.frame_h):
            raise ValueError("spec and sim frame sizes differ")
        self.spec, self.cfg, self.task = spec, cfg, task
        self.seeds, self.steps = list(seeds), steps
        self._sim = None

    def __getstate__(self):
        d = self.__dict__.copy()
        d["_sim"] = None
        return d

    def episodes(self, genome, seeds=None):
        from .policy import Policy
        if self._sim is None:
            self._sim = Sim(self.cfg, self.task)
        policy = Policy(self.spec, genome)
        return [rollout(self._sim, policy, s, self.steps) for s in (seeds or self.seeds)]

    def __call__(self, genome):
        return float(np.mean(self.episodes(genome)))
