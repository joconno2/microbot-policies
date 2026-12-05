"""The two real sketches, compiled for the laptop against stub hardware (tests/native).

This runs the firmware's own logic: the TCP command handler, the control loop,
the motor packets it emits, and the Nano's packet parser, PWM mapping and
watchdog. It does not prove the sketches build for the real boards or that the
camera, Wi-Fi and pins behave; that takes the Arduino toolchain and the robot.
"""

import os
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

from microbot import Policy, PolicySpec, pack_blob
from microbot import ccore
from microbot.robot import Robot, RobotError
from microbot.sim import Sim, SimConfig

ROOT = Path(__file__).resolve().parent.parent
NATIVE = ROOT / "tests" / "native"
BUILD = ROOT / "build"
CXX = ["g++", "-O1", "-std=gnu++17", "-Wall", "-Wextra", "-Werror", "-Wno-error=cpp",
       f"-I{NATIVE / 'stubs'}"]

pytestmark = pytest.mark.skipif(shutil.which("g++") is None or sys.platform == "win32",
                                reason="needs g++ on Linux or macOS")


def test_sketch_copies_of_the_core_are_in_sync():
    r = subprocess.run([sys.executable, str(ROOT / "tools" / "sync_core.py"), "--check"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + "\nrun: python tools/sync_core.py"


# ---- ESP32-CAM sketch ---------------------------------------------------------

@pytest.fixture(scope="session")
def esp32_binary():
    BUILD.mkdir(exist_ok=True)
    sketch = ROOT / "firmware" / "esp32cam"
    obj = BUILD / "fw_mb_policy.o"
    subprocess.run(["gcc", "-O1", "-std=c99", "-Wall", "-Wextra", "-Werror", "-c",
                    str(sketch / "mb_policy.c"), "-o", str(obj)], check=True)
    out = BUILD / "esp32_host"
    subprocess.run(CXX + [f"-I{sketch}", str(NATIVE / "esp32_host.cpp"), str(obj), "-o", str(out)],
                   check=True)
    return out


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Board:
    """One running copy of the ESP32 sketch."""

    def __init__(self, binary, tmp):
        self.tmp = Path(tmp)
        self.frame_path = self.tmp / "frame.raw"
        self.motor_path = self.tmp / "motors.bin"
        self.nvs = self.tmp / "nvs"
        self.nvs.mkdir(exist_ok=True)
        self.binary = binary
        self.proc = None
        self.set_frame(np.full((120, 160), 90, np.uint8))

    def set_frame(self, frame):
        tmp = self.frame_path.with_suffix(".tmp")
        tmp.write_bytes(np.ascontiguousarray(frame, dtype=np.uint8).tobytes())
        os.replace(tmp, self.frame_path)

    def start(self):
        self.port = free_port()
        env = dict(os.environ, MB_PORT=str(self.port), MB_FRAME=str(self.frame_path),
                   MB_MOTOR_LOG=str(self.motor_path), MB_NVS=str(self.nvs))
        self.proc = subprocess.Popen([str(self.binary)], env=env, stderr=subprocess.PIPE, text=True)
        for _ in range(200):
            try:
                robot = Robot("127.0.0.1", self.port)
                robot.connect()
                return robot
            except OSError:
                time.sleep(0.02)
        raise RuntimeError("sketch did not open its port")

    def stop(self):
        if self.proc:
            self.proc.kill()
            self.proc.wait()
            self.proc = None

    def motor_packets(self):
        data = self.motor_path.read_bytes() if self.motor_path.exists() else b""
        return ccore.link_decode(data)


@pytest.fixture
def board(esp32_binary, tmp_path):
    b = Board(esp32_binary, tmp_path)
    robot = b.start()
    yield b, robot
    robot.close()
    b.stop()


def wait_idle(robot, timeout=10.0):
    t0 = time.time()
    while robot.ping().running:
        assert time.time() - t0 < timeout
        time.sleep(0.01)


def test_esp32_status_and_error_codes(board):
    b, robot = board
    st = robot.ping()
    assert (st.fw_major, st.frame_w, st.frame_h) == (1, 160, 120)
    assert not st.policy_loaded and not st.running

    for call, code in [(lambda: robot.run(1.0), "NO_POLICY"), (lambda: robot.save(), "NO_POLICY"),
                       (lambda: robot._call("INFER", bytes(19200)), "NO_POLICY"),
                       (lambda: robot._call("SNAP"), "NO_POLICY")]:
        with pytest.raises(RobotError, match=code):
            call()
    with pytest.raises(RobotError, match="UNKNOWN"):
        robot.sock.sendall(b"\x63\x00\x00\x00\x00")
        import struct
        status, n = struct.unpack("<BI", robot._recv(5))
        raise RobotError("UNKNOWN" if status == 1 else str(status))

    spec = PolicySpec("glimpse", "affine", 2, 8, 2)
    blob = pack_blob(spec, np.zeros(spec.n_params))
    with pytest.raises(RobotError, match="BAD_POLICY.*crc"):
        robot._call("LOAD", blob[:-1] + bytes([blob[-1] ^ 1]))
    with pytest.raises(RobotError, match="FRAME_SIZE"):
        small = PolicySpec("glimpse", "affine", 2, 8, 2, 0, 96, 96)
        robot.load(small, np.zeros(small.n_params))
    assert not robot.ping().policy_loaded

    robot.load(spec, np.zeros(spec.n_params))
    with pytest.raises(RobotError, match="FRAME_SIZE"):
        robot.load(small, np.zeros(small.n_params))
    assert robot.ping().policy_loaded            # the rejected upload did not unload it
    with pytest.raises(RobotError, match="BAD_ARG"):
        robot._call("RUN", b"\x00\x00")
    with pytest.raises(RobotError, match="BAD_ARG"):
        robot._call("RUN", b"\xe8\x03\x00\x00\x05\x00")   # 5 ms period
    with pytest.raises(RobotError, match="BAD_ARG"):
        robot._call("INFER", bytes(100))
    with pytest.raises(RobotError, match="TOO_BIG"):
        robot._call("LOAD", bytes(30000))
    assert robot.ping().policy_loaded            # and the link still works after that


@pytest.mark.parametrize("spec", [PolicySpec("glimpse", "affine", 2, 8, 2),
                                  PolicySpec("glimpse", "bilinear", 1, 16, 4),
                                  PolicySpec("scope", "bilinear", 2, 8, 1, 50),
                                  PolicySpec("scope", "affine", 4, 16, 1, 0)],
                         ids=lambda s: f"{s.encoder}-{s.head}")
def test_esp32_inference_matches_python(board, spec):
    b, robot = board
    rng = np.random.default_rng(11)
    genome = rng.normal(0, 0.5, spec.n_params)
    robot.load(spec, genome)
    ref = Policy(spec, genome)
    sim = Sim(SimConfig(), "follow")
    for i in range(3):
        frame = sim.reset(i)
        feat, out = robot.infer(frame)
        ref.reset()
        want = ref.step(frame)
        np.testing.assert_allclose(feat, ref.features, atol=2e-4)
        np.testing.assert_allclose(out, want, atol=2e-4)

    cam = sim.reset(7)
    b.set_frame(cam)
    np.testing.assert_array_equal(robot.frame(), cam)
    frame, feat, out = robot.snap()
    np.testing.assert_array_equal(frame, cam)
    ref.reset()
    np.testing.assert_allclose(out, ref.step(cam), atol=2e-4)


def test_esp32_episode_drives_motors_from_the_camera(board):
    b, robot = board
    spec = PolicySpec("glimpse", "affine", 2, 8, 2)
    rng = np.random.default_rng(12)
    genome = rng.normal(0, 1.0, spec.n_params)
    robot.load(spec, genome)
    sim = Sim(SimConfig(), "follow")
    cam = sim.reset(3)
    b.set_frame(cam)

    ref = Policy(spec, genome)
    want = np.round(ref.step(cam) * 127)        # constant frame, so constant command

    time.sleep(0.25)
    assert b.motor_packets()[-1] == [0, 0]      # idle: zeros keep the Nano's watchdog fed
    b.motor_path.unlink()

    robot.run(1.0, 50)
    with pytest.raises(RobotError, match="BUSY"):
        robot.load(spec, genome)
    with pytest.raises(RobotError, match="BUSY"):
        robot.infer(cam)
    assert robot.frame().shape == (120, 160)    # frames can still be pulled mid-run
    wait_idle(robot)

    st = robot.ping()
    assert 17 <= st.steps <= 21                 # 1 s at 50 ms
    log = robot.log()
    assert log.shape == (st.steps, 2)
    np.testing.assert_allclose(log * 127, np.tile(want, (st.steps, 1)), atol=1.01)

    packets = b.motor_packets()
    run_packets = [p for p in packets if p != [0, 0]]
    assert len(run_packets) == st.steps
    assert all(abs(p[0] - want[0]) <= 1 and abs(p[1] - want[1]) <= 1 for p in run_packets)
    assert packets[-1] == [0, 0]                # motors are stopped when the episode ends


def test_esp32_camera_failure_sends_zeros(board):
    b, robot = board
    spec = PolicySpec("glimpse", "affine", 2, 2, 1)
    g = np.zeros(spec.n_params)
    g[-2:] = 3.0
    robot.load(spec, g)
    b.frame_path.write_bytes(bytes(1000))       # wrong size: a bad capture
    robot.run(0.3, 50)
    wait_idle(robot)
    assert np.all(robot.log() == 0)
    assert robot.ping().camera_failures >= 5
    with pytest.raises(RobotError, match="CAMERA"):
        robot.frame()


def test_esp32_stop_and_drive(board):
    b, robot = board
    spec = PolicySpec("glimpse", "affine", 2, 2, 1)
    g = np.zeros(spec.n_params)
    g[-2:] = 3.0
    robot.load(spec, g)
    robot.run(0)                                # until stopped
    time.sleep(0.3)
    assert robot.ping().running
    robot.stop()
    assert not robot.ping().running
    time.sleep(0.15)
    assert b.motor_packets()[-1] == [0, 0]

    b.motor_path.unlink()
    robot.drive([0.5, -1.0], 0.3)
    time.sleep(0.6)
    packets = b.motor_packets()
    driven = [p for p in packets if p != [0, 0]]
    assert len(driven) >= 4 and all(p == [64, -127] for p in driven)
    assert packets[-1] == [0, 0]                # and it stops by itself after the duration


def test_esp32_slow_control_period_keeps_the_nano_watchdog_fed(board):
    """At a 500 ms period the Nano would time out (300 ms) between steps without resends."""
    b, robot = board
    spec = PolicySpec("glimpse", "affine", 2, 2, 1)
    g = np.zeros(spec.n_params)
    g[-2:] = 3.0
    robot.load(spec, g)
    time.sleep(0.15)
    b.motor_path.unlink()
    robot.run(1.5, 500)
    with pytest.raises(RobotError, match="BUSY"):
        robot.save()
    wait_idle(robot)
    assert robot.ping().steps == 3
    driven = [p for p in b.motor_packets() if p != [0, 0]]
    assert len(driven) >= 10 and all(p == [126, 126] or p == [127, 127] for p in driven)


def test_esp32_save_reports_a_flash_failure(board):
    b, robot = board
    spec = PolicySpec("glimpse", "affine", 2, 2, 1)
    robot.load(spec, np.zeros(spec.n_params))
    shutil.rmtree(b.nvs)
    with pytest.raises(RobotError, match="FLASH"):
        robot.save()


def test_esp32_saved_policy_survives_a_restart(board):
    b, robot = board
    spec = PolicySpec("scope", "bilinear", 2, 8, 1, 50)
    genome = np.random.default_rng(13).normal(size=spec.n_params)
    robot.load(spec, genome)
    robot.save()
    assert (b.nvs / "policy").read_bytes() == pack_blob(spec, genome)
    robot.close()
    b.stop()

    robot = b.start()
    st = robot.ping()
    assert st.policy_loaded and st.n_out == 2
    robot.spec = spec
    frame = Sim(SimConfig(), "follow").reset(1)
    ref = Policy(spec, genome)
    np.testing.assert_allclose(robot.infer(frame)[1], ref.step(frame), atol=2e-4)
    robot.close()


# ---- Nano sketch ----------------------------------------------------------------

def nano(tmp_path, driver="DRIVER_IN_IN", script=""):
    """Compile the Nano sketch with the given driver style, feed it a script, return pin states."""
    sketch = tmp_path / "nano"
    shutil.copytree(ROOT / "firmware" / "nano", sketch, dirs_exist_ok=True)
    cfg = (sketch / "config.h").read_text()
    assert "#define MOTOR_DRIVER DRIVER_IN_IN" in cfg
    cfg = cfg.replace("#define MOTOR_DRIVER DRIVER_IN_IN", f"#define MOTOR_DRIVER {driver}")
    if driver == "DRIVER_PWM_DIR":
        assert "#define MOTOR_PINS { {9, 10, 0}, {3, 11, 0} }" in cfg
        cfg = cfg.replace("#define MOTOR_PINS { {9, 10, 0}, {3, 11, 0} }",
                          "#define MOTOR_PINS { {9, 7, 8}, {3, 5, 6} }")
    (sketch / "config.h").write_text(cfg)
    out = tmp_path / "nano_host"
    subprocess.run(CXX + [f"-I{sketch}", str(NATIVE / "nano_host.cpp"), "-o", str(out)], check=True)
    r = subprocess.run([str(out)], input=script, capture_output=True, text=True, check=True)
    states = []
    for line in r.stdout.splitlines():
        v = [int(x) for x in line.replace("pwm", "").replace("level", "").split()]
        states.append((v[:14], v[14:]))
    return states


def packet(*cmd):
    return "rx " + ccore.link_encode(list(cmd)).hex() + "\n"


def duty(mag):
    """config.h defaults: DEADBAND 10, MIN_PWM 60."""
    return 0 if mag < 10 else (mag - 10) * (255 - 60) // (127 - 10) + 60


def motors(pwm):
    """Default IN/IN wiring: left wheel on pins 9 and 10, right wheel on 3 and 11."""
    return (pwm[9], pwm[10], pwm[3], pwm[11])


def test_nano_in_in_driver_watchdog_and_bad_packets(tmp_path):
    bad = bytearray(ccore.link_encode([50, 50]))
    bad[-1] ^= 0xFF
    script = ("pins\n"
              + packet(100, -100) + "pins\n"
              + "wait 250\npins\n"                       # still inside the watchdog window
              + "wait 100\npins\n"                       # 350 ms without a packet: stopped
              + packet(127, 5) + "pins\n"                # full speed, and inside the deadband
              + "rx " + bytes(bad).hex() + "\npins\n"    # corrupt packet changes nothing
              + packet(-10, 0) + "pins\n")
    s = nano(tmp_path, script=script)
    pwm = [p for p, _ in s]
    assert motors(pwm[0]) == (0, 0, 0, 0)
    assert motors(pwm[1]) == (duty(100), 0, 0, duty(100))
    assert pwm[2] == pwm[1]
    assert motors(pwm[3]) == (0, 0, 0, 0)
    assert motors(pwm[4]) == (255, 0, 0, 0)
    assert pwm[5] == pwm[4]
    assert motors(pwm[6])[:2] == (0, duty(10)) and duty(10) == 60
    assert pwm[1][5] == pwm[1][6] == 0             # the 976 Hz pins are not used


def test_nano_keeps_running_while_packets_keep_coming(tmp_path):
    script = "".join(packet(60, 60) + "wait 100\n" for _ in range(10)) + "pins\n"
    s = nano(tmp_path, script=script)
    assert motors(s[0][0]) == (duty(60), 0, duty(60), 0)


def test_nano_pwm_dir_driver(tmp_path):
    s = nano(tmp_path, "DRIVER_PWM_DIR", packet(80, -80) + "pins\n" + "wait 400\npins\n")
    pwm, level = s[0]
    assert pwm[9] == duty(80) and (level[7], level[8]) == (1, 0)
    assert pwm[3] == duty(80) and (level[5], level[6]) == (0, 1)
    assert s[1][0][9] == 0 and s[1][0][3] == 0


def test_nano_pwm_only_driver_ignores_reverse(tmp_path):
    s = nano(tmp_path, "DRIVER_PWM_ONLY", packet(80, -80) + "pins\n")
    assert s[0][0][9] == duty(80) and s[0][0][3] == 0


def test_nano_short_packet_stops_the_missing_motor(tmp_path):
    s = nano(tmp_path, script=packet(90, 90) + packet(90) + "pins\n")
    assert s[0][0][9] == duty(90) and s[0][0][3] == 0
