"""The laptop client against the fake robot, which runs the real C core behind the real protocol."""

import re
import time
from pathlib import Path

import numpy as np
import pytest

from microbot import Policy, PolicySpec, pack_blob
from microbot.evolve import evolve
from microbot.fakebot import FakeBot
from microbot.onrobot import RobotEvaluator
from microbot.robot import CMD, STATUS, STATUS_FMT, PORT, Robot, RobotError
from microbot.sim import Sim, SimConfig

ROOT = Path(__file__).resolve().parent.parent


def test_protocol_numbers_match_the_c_header():
    text = (ROOT / "core" / "mb_proto.h").read_text()
    defines = {m[0]: int(m[1]) for m in re.findall(r"#define (MB_\w+) (\d+)", text)}
    for name, value in CMD.items():
        assert defines[f"MB_CMD_{name}"] == value
    for value, name in STATUS.items():
        assert defines[f"MB_ST_{name}"] == value
    assert defines["MB_TCP_PORT"] == PORT
    import struct
    assert struct.calcsize(STATUS_FMT) == defines["MB_STATUS_SIZE"]


@pytest.fixture
def bot():
    with FakeBot(SimConfig(), "follow", speed=50.0) as fake:
        with Robot(fake.host, fake.port) as robot:
            yield fake, robot


def wait_idle(robot, timeout=10.0):
    t0 = time.time()
    while robot.ping().running:
        assert time.time() - t0 < timeout
        time.sleep(0.01)


def test_ping_load_and_errors(bot):
    fake, robot = bot
    st = robot.ping()
    assert (st.frame_w, st.frame_h) == (160, 120) and not st.policy_loaded and not st.running
    with pytest.raises(RobotError, match="NO_POLICY"):
        robot.run(1.0)

    spec = PolicySpec("glimpse", "affine", 2, 8, 2)
    robot.load(spec, np.zeros(spec.n_params))
    assert robot.ping().policy_loaded and robot.ping().n_out == 2

    with pytest.raises(RobotError, match="FRAME_SIZE"):
        small = PolicySpec("glimpse", "affine", 2, 8, 2, 0, 96, 96)
        robot.load(small, np.zeros(small.n_params))
    with pytest.raises(RobotError, match="BAD_POLICY.*size"):
        robot._call("LOAD", b"MBP1" + bytes(40))
    corrupt = bytearray(pack_blob(spec, np.zeros(spec.n_params)))
    corrupt[30] ^= 0xFF
    with pytest.raises(RobotError, match="BAD_POLICY.*crc"):
        robot._call("LOAD", bytes(corrupt))
    assert robot.ping().policy_loaded          # a rejected upload leaves the old policy alone
    with pytest.raises(RobotError, match="BAD_ARG"):
        robot._call("RUN", b"\x00")


@pytest.mark.parametrize("spec", [PolicySpec("glimpse", "affine", 2, 8, 2),
                                  PolicySpec("glimpse", "bilinear", 2, 16, 4),
                                  PolicySpec("scope", "bilinear", 2, 8, 1, 50),
                                  PolicySpec("scope", "affine", 2, 16, 1, 0)],
                         ids=lambda s: f"{s.encoder}-{s.head}")
def test_infer_and_snap_match_python(bot, spec):
    fake, robot = bot
    rng = np.random.default_rng(5)
    genome = rng.normal(0, 0.5, spec.n_params)
    robot.load(spec, genome)
    ref = Policy(spec, genome)
    sim = Sim(SimConfig(), "follow")
    for i in range(4):
        frame = sim.reset(i)
        feat, out = robot.infer(frame)
        ref.reset()
        want = ref.step(frame)
        np.testing.assert_allclose(feat, ref.features, atol=2e-4)
        np.testing.assert_allclose(out, want, atol=2e-4)
    frame, feat, out = robot.snap()
    ref.reset()
    np.testing.assert_allclose(out, ref.step(frame), atol=2e-4)
    np.testing.assert_array_equal(robot.frame().shape, (120, 160))


def test_run_moves_the_robot_and_logs(bot):
    fake, robot = bot
    spec = PolicySpec("glimpse", "affine", 2, 2, 1)
    g = np.zeros(spec.n_params)
    g[-2:] = 3.0                      # both biases high: drive straight ahead
    robot.load(spec, g)
    start = fake.sim.pos.copy()
    robot.run(2.0, 100)
    with pytest.raises(RobotError, match="BUSY"):
        robot.load(spec, g)
    wait_idle(robot)
    assert robot.ping().steps == 20
    log = robot.log()
    assert log.shape == (20, 2) and np.all(log > 0.98)
    assert np.hypot(*(fake.sim.pos - start)) > 0.05
    robot.save()
    assert fake.saved_blob is not None


def test_stop_ends_an_open_ended_run(bot):
    fake, robot = bot
    spec = PolicySpec("glimpse", "affine", 2, 2, 1)
    robot.load(spec, np.zeros(spec.n_params))
    robot.run(0)
    time.sleep(0.05)
    assert robot.ping().running
    robot.stop()
    wait_idle(robot)


def test_drive_bypasses_the_policy(bot):
    fake, robot = bot
    start = fake.sim.pos.copy()
    robot.drive([1.0, 1.0], 1.0)
    time.sleep(0.2)
    robot.stop()
    assert np.hypot(*(fake.sim.pos - start)) > 0.03


def test_client_reconnects_after_the_robot_drops_it(bot):
    fake, robot = bot
    robot.sock.close()
    robot.sock = None
    assert robot.ping().frame_w == 160


@pytest.mark.parametrize("task", ["follow", "locomotion"])
def test_on_robot_evolution_end_to_end(tmp_path, task):
    """CMA-ES -> blob -> TCP -> C core -> motors -> tracker -> fitness, a few generations."""
    cfg = SimConfig()
    spec = PolicySpec("glimpse", "affine", 2, 4, 1)
    asked = []
    with FakeBot(cfg, task, speed=200.0) as fake, Robot(fake.host, fake.port) as robot:

        def ask(message):
            asked.append(message)
            fake.new_episode()        # the "person" resets the arena

        home = (0.6, 0.6, 10.0) if task == "locomotion" else None
        ev = RobotEvaluator(robot, fake.tracker(), spec, task, episode_s=3.0, sample_hz=400,
                            settle_s=0.0, home=home, ask=ask, sleep=time.sleep)
        run = evolve(ev, spec.n_params, tmp_path / "run", generations=3, popsize=6,
                     meta={"spec": {}, "task": task}, log=lambda s: None)
    assert run["evaluations"] == 18 and ev.episodes == 18
    assert np.isfinite(run["best_fitness"])
    if task == "locomotion":
        assert run["best_fitness"] > 0.02     # something moved, and the tracker saw it


def test_evaluator_asks_when_the_target_starts_too_close():
    cfg = SimConfig()
    spec = PolicySpec("glimpse", "affine", 2, 2, 1)
    asked = []
    with FakeBot(cfg, "follow", speed=200.0) as fake, Robot(fake.host, fake.port) as robot:
        fake.sim.target = fake.sim.pos + np.array([0.1, 0.0])

        def ask(message):
            asked.append(message)
            fake.new_episode()

        ev = RobotEvaluator(robot, fake.tracker(), spec, "follow", episode_s=1.0, sample_hz=400,
                            settle_s=0.0, min_start=0.3, ask=ask)
        ev(np.zeros(spec.n_params))
    assert len(asked) == 1 and "Move one of them" in asked[0]
