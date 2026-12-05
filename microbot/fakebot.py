"""A stand-in robot for working without hardware.

It speaks the same TCP protocol as the ESP32 firmware and moves a simulated
robot. Policies run through the firmware's C core when a C compiler is
installed, and through the Python reference otherwise. Its tracker() plays the part of
the overhead camera. Point any robot command at it:

    python -m microbot fakebot              # terminal 1
    python -m microbot ping --robot 127.0.0.1

Episodes run `speed` times faster than real time.
"""

import socket
import struct
import threading
import time

import numpy as np

from .overhead import Observation
from .policy import Policy
from .robot import CMD, STATUS_FMT
from .sim import Sim, SimConfig
from .spec import unpack_blob

ST = {"OK": 0, "UNKNOWN": 1, "BAD_ARG": 2, "BAD_POLICY": 3, "NO_POLICY": 4, "BUSY": 5,
      "CAMERA": 6, "FRAME_SIZE": 7, "TOO_BIG": 8, "FLASH": 9}
LOG_MAX = 1024


class _PyPolicy:
    """The Python reference behind the interface of ccore.CPolicy."""

    def __init__(self, blob):
        self._p = Policy(*unpack_blob(blob))

    def reset(self):
        self._p.reset()

    def step(self, frame):
        return self._p.step(frame)

    @property
    def features(self):
        return self._p.features


def _load(blob):
    """Returns (code, policy). code follows mb_load: 0 ok, 1 size, 2 magic, 3 crc, 4 field."""
    try:
        from . import ccore
        ccore.lib()
    except Exception:
        try:
            return 0, _PyPolicy(blob)
        except ValueError as e:
            text = str(e)
            code = 2 if "magic" in text else 3 if "crc" in text else 1 if ("short" in text or "length" in text) else 4
            return code, None
    rc = ccore.load_code(blob)
    return rc, (ccore.CPolicy(blob) if rc == 0 else None)


class FakeBot:
    def __init__(self, cfg: SimConfig = None, task="follow", host="127.0.0.1", port=0,
                 speed=1.0, seed=0):
        self.cfg = cfg or SimConfig()
        self.sim = Sim(self.cfg, task)
        self.speed = speed
        self.episode_seed = seed
        self.lock = threading.RLock()
        self.policy = None
        self.n_out = 0
        self.n_feat = 0
        self.running = False
        self.driving = False
        self.blob = None
        self.log = []
        self.steps = 0
        self.saved_blob = None
        self._stop = threading.Event()
        self._run_thread = None
        self._srv = socket.socket()
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind((host, port))
        self._srv.listen(1)
        self.host, self.port = self._srv.getsockname()
        self._thread = threading.Thread(target=self._serve, daemon=True)

    # ---- lifecycle -----------------------------------------------------

    def start(self):
        self._thread.start()
        return self

    def close(self):
        self._stop.set()
        self.running = False
        try:
            self._srv.close()
        except OSError:
            pass

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.close()

    def new_episode(self):
        """Put the simulated robot and target somewhere new, as a person would between episodes."""
        with self.lock:
            self.episode_seed += 1
            self.sim.reset(self.episode_seed)

    def tracker(self):
        return _FakeTracker(self)

    # ---- episodes ------------------------------------------------------

    def _episode(self, duration_ms, period_ms):
        steps = None if duration_ms == 0 else max(1, duration_ms // period_ms)
        done = 0
        while self.running and (steps is None or done < steps):
            t0 = time.time()
            with self.lock:
                out = self.policy.step(self.sim.frame())
                cmd = np.round(out * 127).astype(np.int8)
                self.sim.step(cmd / 127.0)
                if len(self.log) < LOG_MAX:
                    self.log.append(cmd)
                self.steps += 1
            done += 1
            time.sleep(max(0.0, period_ms / 1000.0 / self.speed - (time.time() - t0)))
        self.running = False

    def _drive(self, duration_ms, cmd):
        steps = max(1, int(duration_ms / (self.cfg.dt * 1000)))
        for _ in range(steps):
            if not self.driving:
                break
            with self.lock:
                self.sim.step(cmd)
            time.sleep(self.cfg.dt / self.speed)
        self.driving = False

    # ---- protocol ------------------------------------------------------

    def _handle(self, cmd, payload):
        ok = ST["OK"]
        frame_bytes = self.cfg.frame_w * self.cfg.frame_h

        if cmd == CMD["PING"]:
            return ok, struct.pack(STATUS_FMT, 1, 0, self.cfg.frame_w, self.cfg.frame_h,
                                   self.policy is not None, self.running, self.n_out, 0,
                                   self.steps, 2000, 4000, 100000, 0)
        if cmd == CMD["LOAD"]:
            if self.running:
                return ST["BUSY"], b""
            rc, policy = _load(payload)
            if rc != 0:
                return ST["BAD_POLICY"], bytes([rc])
            spec, _ = unpack_blob(payload)
            if (spec.frame_w, spec.frame_h) != (self.cfg.frame_w, self.cfg.frame_h):
                return ST["FRAME_SIZE"], b""
            with self.lock:
                self.policy = policy
                self.blob = payload
                self.n_out, self.n_feat = spec.n_out, spec.n_features
            return ok, b""
        if cmd == CMD["RUN"]:
            if self.policy is None:
                return ST["NO_POLICY"], b""
            if len(payload) != 6:
                return ST["BAD_ARG"], b""
            duration, period = struct.unpack("<IH", payload)
            if not 20 <= period <= 1000:
                return ST["BAD_ARG"], b""
            if self.n_out != self.cfg.n_out:
                return ST["BAD_ARG"], b""
            with self.lock:
                self.policy.reset()
                self.log, self.steps = [], 0
                self.driving = False
                self.running = True
            self._run_thread = threading.Thread(target=self._episode, args=(duration, period),
                                                daemon=True)
            self._run_thread.start()
            return ok, b""
        if cmd == CMD["STOP"]:
            self.running = False
            self.driving = False
            return ok, b""
        if cmd == CMD["FRAME"]:
            with self.lock:
                return ok, self.sim.frame().tobytes()
        if cmd in (CMD["SNAP"], CMD["INFER"]):
            if self.running:
                return ST["BUSY"], b""
            if self.policy is None:
                return ST["NO_POLICY"], b""
            with self.lock:
                if cmd == CMD["SNAP"]:
                    frame = self.sim.frame().tobytes()
                elif len(payload) != frame_bytes:
                    return ST["BAD_ARG"], b""
                else:
                    frame = payload
                self.policy.reset()
                out = self.policy.step(np.frombuffer(frame, dtype=np.uint8))
                feat = self.policy.features
                self.policy.reset()
            reply = feat.astype("<f4").tobytes() + out.astype("<f4").tobytes()
            return ok, (frame + reply if cmd == CMD["SNAP"] else reply)
        if cmd == CMD["DRIVE"]:
            if self.running:
                return ST["BUSY"], b""
            if not 3 <= len(payload) <= 6:
                return ST["BAD_ARG"], b""
            (ms,) = struct.unpack_from("<H", payload)
            c = np.frombuffer(payload, dtype=np.int8, offset=2) / 127.0
            if c.size != self.cfg.n_out:
                return ST["BAD_ARG"], b""
            self.driving = True
            threading.Thread(target=self._drive, args=(ms, c), daemon=True).start()
            return ok, b""
        if cmd == CMD["LOG"]:
            if self.running:
                return ST["BUSY"], b""
            data = np.array(self.log, dtype=np.int8).tobytes() if self.log else b""
            return ok, struct.pack("<HB", len(self.log), self.n_out) + data
        if cmd == CMD["SAVE"]:
            if self.running:
                return ST["BUSY"], b""
            if self.policy is None:
                return ST["NO_POLICY"], b""
            self.saved_blob = self.blob
            return ok, b""
        return ST["UNKNOWN"], b""

    def _serve(self):
        self._srv.settimeout(0.2)
        while not self._stop.is_set():
            try:
                conn, _ = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with conn:
                conn.settimeout(0.2)
                while not self._stop.is_set():
                    try:
                        head = self._read(conn, 5)
                        if head is None:
                            break
                        cmd, n = struct.unpack("<BI", head)
                        if n > self.cfg.frame_w * self.cfg.frame_h + 64:
                            conn.sendall(struct.pack("<BI", ST["TOO_BIG"], 0))
                            break
                        payload = self._read(conn, n) if n else b""
                        if payload is None:
                            break
                        status, body = self._handle(cmd, payload)
                        conn.sendall(struct.pack("<BI", status, len(body)) + body)
                    except OSError:
                        break

    def _read(self, conn, n):
        buf = bytearray()
        while len(buf) < n:
            if self._stop.is_set():
                return None
            try:
                chunk = conn.recv(n - len(buf))
            except socket.timeout:
                continue
            if not chunk:
                return None
            buf += chunk
        return bytes(buf)


class _FakeTracker:
    """Reads the simulated pose the way ArucoTracker reads the real one."""

    def __init__(self, bot):
        self.bot = bot

    def read(self):
        with self.bot.lock:
            s = self.bot.sim
            target = s.target.copy() if s.has_target else None
            return Observation(s.pos.copy(), float(s.theta), target)

    def close(self):
        pass
