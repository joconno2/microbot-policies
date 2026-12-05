"""Laptop side of the robot link. Mirrors core/mb_proto.h."""

import socket
import struct
from dataclasses import dataclass

import numpy as np

from .spec import PolicySpec, pack_blob

PORT = 3333
CMD = {"PING": 1, "LOAD": 2, "RUN": 3, "STOP": 4, "FRAME": 5, "SNAP": 6, "INFER": 7,
       "DRIVE": 8, "LOG": 9, "SAVE": 10}
STATUS = {0: "OK", 1: "UNKNOWN", 2: "BAD_ARG", 3: "BAD_POLICY", 4: "NO_POLICY", 5: "BUSY",
          6: "CAMERA", 7: "FRAME_SIZE", 8: "TOO_BIG", 9: "FLASH"}
STATUS_FMT = "<BBHHBBBBIIIII"
LOAD_ERRORS = {1: "size", 2: "magic", 3: "crc", 4: "header field out of range",
               5: "parameter count does not match header"}


class RobotError(RuntimeError):
    pass


@dataclass
class Status:
    fw_major: int
    fw_minor: int
    frame_w: int
    frame_h: int
    policy_loaded: bool
    running: bool
    n_out: int
    steps: int           # control steps in the current or last run
    mean_step_us: int    # frame grab + policy + motor packet
    max_step_us: int
    free_heap: int
    camera_failures: int


class Robot:
    """with Robot("192.168.4.1") as bot: bot.load(spec, genome); bot.run(10)"""

    def __init__(self, host="192.168.4.1", port=PORT, timeout=5.0):
        self.host, self.port, self.timeout = host, port, timeout
        self.sock = None
        self.spec = None

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *exc):
        self.close()

    def connect(self):
        self.close()
        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            finally:
                self.sock = None

    def _recv(self, n):
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("robot closed the connection")
            buf += chunk
        return bytes(buf)

    def _call(self, name, payload=b""):
        if self.sock is None:
            self.connect()
        msg = struct.pack("<BI", CMD[name], len(payload)) + payload
        try:
            self.sock.sendall(msg)
            status, n = struct.unpack("<BI", self._recv(5))
        except (ConnectionError, socket.timeout, OSError):
            # The robot drops the connection after some errors. One retry on a fresh one.
            self.connect()
            self.sock.sendall(msg)
            status, n = struct.unpack("<BI", self._recv(5))
        body = self._recv(n) if n else b""
        if status != 0:
            detail = STATUS.get(status, str(status))
            if status == 3 and body:
                detail += f" ({LOAD_ERRORS.get(body[0], body[0])})"
            raise RobotError(f"{name} failed: {detail}")
        return body

    # ---- commands ------------------------------------------------------

    def ping(self) -> Status:
        f = struct.unpack(STATUS_FMT, self._call("PING"))
        return Status(f[0], f[1], f[2], f[3], bool(f[4]), bool(f[5]), f[6], *f[8:])

    def load(self, spec: PolicySpec, genome):
        self._call("LOAD", pack_blob(spec, genome))
        self.spec = spec

    def run(self, seconds: float, period_ms: int = 100):
        """Start an episode. Returns at once. seconds = 0 runs until stop()."""
        self._call("RUN", struct.pack("<IH", int(round(seconds * 1000)), period_ms))

    def stop(self):
        self._call("STOP")

    def frame(self) -> np.ndarray:
        st = self.ping()
        raw = self._call("FRAME")
        return np.frombuffer(raw, dtype=np.uint8).reshape(st.frame_h, st.frame_w).copy()

    def _split(self, raw):
        spec = self._need_spec()
        nf, no = spec.n_features, spec.n_out
        vals = np.frombuffer(raw, dtype="<f4")
        if vals.size != nf + no:
            raise RobotError("unexpected reply size; was a different policy loaded?")
        return vals[:nf].copy(), vals[nf:].copy()

    def _need_spec(self):
        if self.spec is None:
            raise RobotError("load a policy through this connection first")
        return self.spec

    def snap(self):
        """Grab a camera frame and run the loaded policy on it. Returns (frame, features, outputs)."""
        spec = self._need_spec()
        raw = self._call("SNAP")
        n = spec.frame_w * spec.frame_h
        frame = np.frombuffer(raw[:n], dtype=np.uint8).reshape(spec.frame_h, spec.frame_w).copy()
        return (frame,) + self._split(raw[n:])

    def infer(self, frame):
        """Run the loaded policy on a frame sent from the laptop. Returns (features, outputs)."""
        return self._split(self._call("INFER", np.ascontiguousarray(frame, dtype=np.uint8).tobytes()))

    def drive(self, cmd, seconds: float):
        """Raw motor command in [-1, 1] per motor, for up to 65 seconds. Bypasses the policy."""
        c = np.clip(np.round(np.asarray(cmd, dtype=float).ravel() * 127), -127, 127).astype(np.int8)
        self._call("DRIVE", struct.pack("<H", int(round(min(seconds, 65.0) * 1000))) + c.tobytes())

    def log(self) -> np.ndarray:
        """Motor commands of the last run, shape (steps, n_out), in [-1, 1]."""
        raw = self._call("LOG")
        n, n_out = struct.unpack_from("<HB", raw)
        data = np.frombuffer(raw, dtype=np.int8, offset=3)
        return data.reshape(n, n_out).astype(np.float32) / 127.0 if n_out else np.zeros((0, 0), np.float32)

    def save(self):
        """Store the loaded policy in flash, so the robot can run it without a laptop."""
        self._call("SAVE")
