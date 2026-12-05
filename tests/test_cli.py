"""Every command, start to finish, against the simulator and a fake robot."""

import json

import cv2
import numpy as np
import pytest

from microbot.cli import main
from microbot.evolve import load_run
from microbot.fakebot import FakeBot
from microbot.sim import SimConfig

SMALL = ["--gens", "2", "--pop", "4", "--episodes", "1", "--steps", "10", "--heldout", "2",
         "--workers", "1"]


@pytest.fixture(scope="module")
def run_dir(tmp_path_factory):
    out = tmp_path_factory.mktemp("runs") / "follow"
    main(["evolve", "--task", "follow", "--out", str(out)] + SMALL)
    return out


def test_evolve_writes_a_run(run_dir, capsys):
    run = load_run(run_dir)
    assert run["generations_done"] == 2 and run["evaluations"] == 8
    assert run["spec"]["encoder"] == "glimpse" and run["where"] == "sim"
    assert len(run["best_genome"]) == 50
    held = json.loads((run_dir / "heldout.json").read_text())
    assert set(held) == {"best", "mean"} and held["mean"]["n"] == 2

    main(["evolve", "--out", str(run_dir)] + SMALL)       # finished: resumes and does nothing
    assert load_run(run_dir)["evaluations"] == 8
    main(["evolve", "--out", str(run_dir), "--gens", "3", "--workers", "1"])   # extend by one
    assert load_run(run_dir)["evaluations"] == 12


@pytest.mark.parametrize("extra", [["--encoder", "scope", "--head", "bilinear", "--sparsity", "50"],
                                   ["--head", "bilinear", "--k", "16", "--stack", "4"],
                                   ["--task", "locomotion", "--k", "4", "--stack", "1"]])
def test_evolve_variants(tmp_path, extra):
    out = tmp_path / "r"
    main(["evolve", "--out", str(out)] + extra + SMALL)
    assert load_run(out)["generations_done"] == 2


def test_show_and_replay(run_dir, tmp_path, capsys):
    main(["show", str(run_dir)])
    text = capsys.readouterr().out
    assert "glimpse locations" in text and "motor 1" in text
    png = tmp_path / "replay.png"
    main(["replay", str(run_dir), "--out", str(png), "--episodes", "2", "--steps", "10"])
    assert cv2.imread(str(png)).shape[0] > 100


def test_init_inherits_the_policy_and_starts_at_its_genome(run_dir, tmp_path):
    out = tmp_path / "refined"
    main(["evolve", "--out", str(out), "--init", str(run_dir), "--encoder", "scope"] + SMALL)
    new, old = load_run(out), load_run(run_dir)
    assert new["spec"] == old["spec"] and new["sigma0"] == 0.15
    assert np.linalg.norm(new["mean_genome"] - old["mean_genome"]) < 2.0


def test_robot_commands(run_dir, tmp_path, capsys):
    with FakeBot(SimConfig(), "follow", speed=100.0) as fake:
        bot = ["--robot", f"{fake.host}:{fake.port}"]
        main(["ping"] + bot)
        assert "policy none" in capsys.readouterr().out
        main(["deploy", str(run_dir), "--save"] + bot)
        assert fake.saved_blob is not None
        main(["parity", str(run_dir), "--frames", "4", "--camera-frames", "2"] + bot)
        assert "MATCH" in capsys.readouterr().out
        main(["run", "--seconds", "2"] + bot)
        assert "20 steps" in capsys.readouterr().out
        main(["frame", "--out", str(tmp_path / "f.png")] + bot)
        assert cv2.imread(str(tmp_path / "f.png"), cv2.IMREAD_GRAYSCALE).shape == (120, 160)
        main(["drive", "--cmd", "0.5", "0.5", "--seconds", "0.1"] + bot)
        main(["stop"] + bot)


def test_tags(tmp_path):
    main(["tags", "--out", str(tmp_path / "tags.png")])
    assert cv2.imread(str(tmp_path / "tags.png")) is not None


def test_evolve_on_the_robot_seeded_from_a_sim_run(run_dir, tmp_path, monkeypatch, capsys):
    """The `evolve --robot --init` path, with a fake robot and its tracker in place of the webcam."""
    import microbot.overhead as overhead
    with FakeBot(SimConfig(), "follow", speed=300.0) as fake:
        monkeypatch.setattr(overhead, "ArucoTracker", lambda camera, arena: fake.tracker())
        prompts = []

        def fake_input(message=""):
            prompts.append(message)
            fake.new_episode()
            return ""

        monkeypatch.setattr("builtins.input", fake_input)
        out = tmp_path / "real"
        args = ["evolve", "--task", "follow", "--out", str(out), "--init", str(run_dir),
                "--robot", f"{fake.host}:{fake.port}", "--gens", "2", "--pop", "4",
                "--episode-s", "2"]
        main(args)
        run = load_run(out)
        assert run["where"] == "robot" and run["evaluations"] == 8
        assert run["spec"] == load_run(run_dir)["spec"] and run["init"] == str(run_dir)
        assert "episodes" in capsys.readouterr().out
        assert not fake.running                       # left stopped

        main(args)                                    # rerun: already finished, nothing to do
        assert load_run(out)["evaluations"] == 8


def test_score_in_sim_and_on_the_robot(run_dir, monkeypatch, capsys):
    main(["score", str(run_dir), "--episodes", "3", "--steps", "10"])
    assert "in the simulator, held-out episodes" in capsys.readouterr().out

    import microbot.overhead as overhead
    with FakeBot(SimConfig(), "follow", speed=300.0) as fake:
        monkeypatch.setattr(overhead, "ArucoTracker", lambda camera, arena: fake.tracker())
        monkeypatch.setattr("builtins.input", lambda m="": fake.new_episode() or "")
        main(["score", str(run_dir), "--which", "mean", "--episodes", "3", "--episode-s", "2",
              "--robot", f"{fake.host}:{fake.port}"])
    out = capsys.readouterr().out
    assert "episode 3:" in out and "on the robot" in out and "over 3 episodes" in out
