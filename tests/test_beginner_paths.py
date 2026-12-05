"""The parts a first-time user meets: checkup, plain error messages, measuring by hand."""

import numpy as np
import pytest

from microbot import PolicySpec
from microbot.checkup import frame_advice, motor_advice, run_checkup
from microbot.cli import main
from microbot.evolve import load_run
from microbot.fakebot import FakeBot
from microbot.onrobot import ManualEvaluator
from microbot.robot import Robot
from microbot.sim import SimConfig

SMALL = ["--gens", "2", "--pop", "4", "--episodes", "1", "--steps", "10", "--heldout", "2",
         "--workers", "1"]


def test_motor_advice_covers_every_wiring_mistake():
    assert motor_advice("lf", "rf") == []
    assert "MOTOR_SIGN to { -1, 1 }" in motor_advice("lb", "rf")[0]
    assert "MOTOR_SIGN to { 1, -1 }" in motor_advice("lf", "rb")[0]
    assert "MOTOR_SIGN to { -1, -1 }" in motor_advice("lb", "rb")[0]
    swapped = motor_advice("rf", "lf")
    assert len(swapped) == 1 and "Swap the two entries of MOTOR_PINS" in swapped[0]
    both = motor_advice("rb", "lf")       # swapped, and the wheel motor 0 drives runs backward
    assert "Swap" in both[0] and "MOTOR_SIGN to { 1, -1 } after swapping" in both[1]
    assert "Neither wheel moved" in motor_advice("n", "n")[0]
    assert "The right wheel did not move" in motor_advice("lf", "n")[0]
    assert "same wheel" in motor_advice("lf", "lf")[0]


def test_frame_advice():
    rng = np.random.default_rng(0)
    assert frame_advice(rng.integers(40, 200, (120, 160)).astype(np.uint8)) == []
    assert "very dark" in frame_advice(np.full((120, 160), 5, np.uint8))[0]
    assert "washed out" in frame_advice(np.full((120, 160), 250, np.uint8))[0]
    assert "flat gray" in frame_advice(np.full((120, 160), 128, np.uint8))[0]


def test_checkup_passes_on_a_healthy_robot(tmp_path, capsys):
    answers = iter(["", "lf", "rf"])
    with FakeBot(SimConfig(), "follow", speed=20.0) as fake, Robot(fake.host, fake.port) as bot:
        problems = run_checkup(bot, ask=lambda m: next(answers), frame_path=tmp_path / "f.png",
                               sleep=lambda s: __import__("time").sleep(s / 20))
        assert problems == []
        assert (tmp_path / "f.png").exists()
        st = bot.ping()
        assert st.policy_loaded and not st.running
    out = capsys.readouterr().out
    assert "All checks passed" in out and "compute the same outputs" in out


def test_checkup_reports_what_to_fix(tmp_path, capsys):
    answers = iter(["", "x", "rb", "lf"])           # one typo, then swapped and one reversed
    with FakeBot(SimConfig(), "follow", speed=20.0) as fake, Robot(fake.host, fake.port) as bot:
        problems = run_checkup(bot, ask=lambda m: next(answers), frame_path=tmp_path / "f.png",
                               sleep=lambda s: None)
    assert len(problems) == 2
    out = capsys.readouterr().out
    assert "Type one of" in out and "2 thing(s) to fix" in out


def test_checkup_command_exits_nonzero_when_something_is_wrong(tmp_path, monkeypatch):
    with FakeBot(SimConfig(), "follow", speed=50.0) as fake:
        main(["checkup", "--no-motors", "--out", str(tmp_path / "f.png"),
              "--robot", f"{fake.host}:{fake.port}"])


def test_errors_are_sentences_not_tracebacks(tmp_path, capsys):
    with pytest.raises(SystemExit) as e:
        main(["ping", "--robot", "127.0.0.1:1", "--timeout", "0.5"])
    msg = str(e.value)
    assert msg.startswith("error: Cannot reach the robot") and "fakebot" in msg

    with pytest.raises(SystemExit) as e:
        main(["show", str(tmp_path / "nope")])
    assert "There is no run in" in str(e.value) and "evolve --out" in str(e.value)

    with FakeBot(SimConfig(), "follow") as fake:
        with pytest.raises(SystemExit) as e:
            main(["run", "--robot", f"{fake.host}:{fake.port}"])
        assert "No policy is loaded on the robot. Run `deploy` first." in str(e.value)

    cfg = tmp_path / "bad.json"
    cfg.write_text('{"arena": 2}')
    with pytest.raises(SystemExit) as e:
        main(["evolve", "--out", str(tmp_path / "r"), "--sim-config", str(cfg)] + SMALL)
    assert "Unknown sim settings: ['arena']" in str(e.value)

    with pytest.raises(SystemExit) as e:
        main(["evolve", "--out", str(tmp_path / "r2"), "--robot", "127.0.0.1:1", "--timeout", "0.5"])
    assert "Cannot reach the robot" in str(e.value)

    from microbot.cli import UserError
    with pytest.raises(UserError):          # --debug keeps the Python traceback
        main(["--debug", "ping", "--robot", "127.0.0.1:1", "--timeout", "0.5"])


def test_manual_evaluator_follow_and_locomotion():
    spec = PolicySpec("glimpse", "affine", 2, 2, 1)
    with FakeBot(SimConfig(), "follow", speed=200.0) as fake, Robot(fake.host, fake.port) as bot:
        said = iter(["", "abc", "-3", "r", "", "12.5"])     # bad input twice, a redo, then 12.5 cm
        ev = ManualEvaluator(bot, spec, "follow", episode_s=1.0, start_m=0.5,
                             ask=lambda m: next(said))
        assert ev(np.zeros(spec.n_params)) == pytest.approx(1 - 0.125 / 0.5)
        assert ev.episodes == 1

        said = iter(["", "80"])
        ev = ManualEvaluator(bot, spec, "locomotion", episode_s=1.0, ask=lambda m: next(said))
        assert ev(np.zeros(spec.n_params)) == pytest.approx(0.8)


def test_evolve_on_the_robot_measured_by_hand(tmp_path, monkeypatch):
    typed = []

    def fake_input(message=""):
        typed.append(message)
        return "" if "Press Enter" in message else "25"

    monkeypatch.setattr("builtins.input", fake_input)
    with FakeBot(SimConfig(), "follow", speed=300.0) as fake:
        out = tmp_path / "hand"
        main(["evolve", "--task", "follow", "--out", str(out), "--measure", "manual",
              "--start-cm", "50", "--robot", f"{fake.host}:{fake.port}", "--gens", "1",
              "--pop", "4", "--episode-s", "1", "--k", "2", "--stack", "1"])
        run = load_run(out)
        assert run["measure"] == "manual" and run["evaluations"] == 4
        assert run["best_fitness"] == pytest.approx(0.5)
        assert sum("50 cm from the target" in m for m in typed) == 4

        main(["score", str(out), "--measure", "manual", "--episodes", "2", "--episode-s", "1",
              "--robot", f"{fake.host}:{fake.port}"])


def test_fakebot_runs_without_the_c_core(monkeypatch):
    """No C compiler (a stock Windows machine): the fake robot falls back to the Python reference."""
    import microbot.ccore as ccore
    monkeypatch.setattr(ccore, "lib", lambda: (_ for _ in ()).throw(OSError("no compiler")))
    spec = PolicySpec("scope", "bilinear", 2, 8, 1, 50)
    genome = np.random.default_rng(1).normal(size=spec.n_params)
    with FakeBot(SimConfig(), "follow", speed=100.0) as fake, Robot(fake.host, fake.port) as bot:
        bot.load(spec, genome)
        frame, feat, out = bot.snap()
        assert out.shape == (2,) and feat.shape == (64,)
        from microbot.robot import RobotError
        with pytest.raises(RobotError, match="BAD_POLICY.*crc"):
            from microbot import pack_blob
            blob = bytearray(pack_blob(spec, genome))
            blob[40] ^= 0xFF
            bot._call("LOAD", bytes(blob))
