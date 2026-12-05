import json

import numpy as np
import pytest

from microbot import Policy, PolicySpec
from microbot.evolve import evolve, load_run
from microbot.fitness import follow_fitness, locomotion_fitness
from microbot.sim import Sim, SimConfig, SimEvaluator, rollout


def sphere(x):
    return -float(np.sum((np.asarray(x) - 0.7) ** 2))


def quiet(_):
    pass


def test_cma_finds_the_optimum(tmp_path):
    run = evolve(sphere, 10, tmp_path / "a", generations=60, popsize=12, log=quiet)
    assert run["best_fitness"] > -1e-3
    np.testing.assert_allclose(run["mean_genome"], 0.7, atol=0.05)
    assert run["evaluations"] == 720 and len(run["history"]) == 60


class Flaky:
    """Fails once after n calls, like a robot whose battery died mid-generation."""

    def __init__(self, n):
        self.n, self.calls = n, 0

    def __call__(self, x):
        self.calls += 1
        if self.calls == self.n:
            raise ConnectionError("battery")
        return sphere(x)


def test_resume_mid_generation_matches_an_uninterrupted_run(tmp_path):
    straight = evolve(sphere, 6, tmp_path / "straight", generations=8, popsize=8, seed=3, log=quiet)

    flaky = Flaky(29)                       # dies on the 5th evaluation of generation 3
    with pytest.raises(ConnectionError):
        evolve(flaky, 6, tmp_path / "resumed", generations=8, popsize=8, seed=3, log=quiet)
    partial = load_run(tmp_path / "resumed")
    assert partial["generations_done"] == 3 and partial["evaluations"] == 28

    counter = Flaky(10 ** 9)
    resumed = evolve(counter, 6, tmp_path / "resumed", generations=8, popsize=8, seed=3, log=quiet)
    assert counter.calls == 64 - 28         # nothing already scored is run again
    np.testing.assert_array_equal(resumed["best_genome"], straight["best_genome"])
    np.testing.assert_array_equal(resumed["mean_genome"], straight["mean_genome"])
    assert resumed["best_fitness"] == straight["best_fitness"]


def test_finished_run_is_not_rerun_and_settings_are_checked(tmp_path):
    evolve(sphere, 4, tmp_path / "r", generations=2, popsize=6, log=quiet)
    counter = Flaky(10 ** 9)
    evolve(counter, 4, tmp_path / "r", generations=2, popsize=6, log=quiet)
    assert counter.calls == 0
    with pytest.raises(ValueError, match="different settings"):
        evolve(sphere, 5, tmp_path / "r", generations=2, popsize=6, log=quiet)
    assert not list((tmp_path / "r").glob("*.tmp"))
    json.loads((tmp_path / "r" / "run.json").read_text())


def test_fitness_formulas():
    assert follow_fitness([1.0, 1.0], 1.0) == 0.0
    assert follow_fitness([0.5, 0.0], 1.0) == 0.75
    assert follow_fitness([2.0], 1.0) == -1.0
    assert follow_fitness([], 1.0) == 0.0
    assert locomotion_fitness((0, 0), (3, 4)) == 5.0


def test_sim_is_deterministic_and_bounded():
    cfg = SimConfig()
    spec = PolicySpec("glimpse", "affine", cfg.n_out, 8, 2)
    genome = np.random.default_rng(0).normal(0, 0.5, spec.n_params)
    a = SimEvaluator(spec, cfg, "follow", range(3), 40).episodes(genome)
    b = SimEvaluator(spec, cfg, "follow", range(3), 40).episodes(genome)
    assert a == b
    sim = Sim(cfg, "follow")
    for seed in range(20):
        frame = sim.reset(seed)
        assert frame.shape == (120, 160) and frame.dtype == np.uint8
        assert cfg.start_min - 1e-9 <= sim.d0 <= cfg.start_max + 1e-9
        for _ in range(30):
            sim.step(np.ones(cfg.n_out))
            assert cfg.robot_r - 1e-9 <= sim.pos[0] <= cfg.arena_x - cfg.robot_r + 1e-9
            assert cfg.robot_r - 1e-9 <= sim.pos[1] <= cfg.arena_y - cfg.robot_r + 1e-9


def test_target_is_the_brightest_thing_in_view():
    cfg = SimConfig(pixel_noise=0.0)
    sim = Sim(cfg, "follow")
    for seed in range(30):
        sim.reset(seed)
        gap = sim.target - sim.pos
        sim.theta = np.arctan2(gap[1], gap[0])          # look straight at it
        with_target = sim.frame()
        sim.has_target = False
        without = sim.frame()
        assert with_target.max() > without.max() + 10
        ys, xs = np.nonzero(with_target != without)
        assert abs(xs.mean() - 80) < 3                  # centered when faced head-on


def test_true_state_controller_beats_standing_still():
    """The follow task is solvable and the fitness rewards solving it."""
    cfg = SimConfig()
    sim = Sim(cfg, "follow")
    scores = []
    for seed in range(20):
        sim.reset(seed)
        for _ in range(100):
            gap = sim.target - sim.pos
            err = (np.arctan2(gap[1], gap[0]) - sim.theta + np.pi) % (2 * np.pi) - np.pi
            turn = np.clip(2.0 * err, -1, 1)
            fwd = 1.0 if abs(err) < 0.5 else 0.0
            sim.step(np.clip([fwd - turn, fwd + turn], -1, 1))
        scores.append(sim.fitness())
    assert np.mean(scores) > 0.5

    class Still:
        def reset(self): pass
        def step(self, frame): return np.zeros(2)
    assert abs(rollout(sim, Still(), 0, 50)) < 1e-12


def test_locomotion_bias_only_policy_covers_ground():
    cfg = SimConfig()
    spec = PolicySpec("glimpse", "affine", 2, 2, 1)
    g = np.zeros(spec.n_params)
    g[-2:] = 3.0
    sim = Sim(cfg, "locomotion")
    assert rollout(sim, Policy(spec, g), 1, 50) > 0.1


def test_evaluator_rejects_mismatched_spec():
    with pytest.raises(ValueError, match="outputs"):
        SimEvaluator(PolicySpec(n_out=1), SimConfig(), "follow", [0], 10)
