"""The C core, compiled for the laptop and called through ctypes.

Used by the parity test and by the fake robot, so both run the exact code the
ESP32 runs. Needs a C compiler (cc). Nothing else in the package depends on it.
"""

import ctypes
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

from .spec import MAX_H, MAX_K, MAX_OUT, MAX_STACK, MAX_W

ROOT = Path(__file__).resolve().parent.parent
CORE = ROOT / "core"
BUILD = ROOT / "build"

MAX_FEAT = MAX_K * MAX_K
MAX_PARAMS = 2 * MAX_K + MAX_OUT * MAX_FEAT + MAX_OUT


class _PolicyStruct(ctypes.Structure):
    """Mirror of mb_policy_t. tests/test_parity.py checks sizeof against the C side."""

    _fields_ = [
        ("encoder", ctypes.c_uint8), ("head", ctypes.c_uint8), ("n_out", ctypes.c_uint8),
        ("k", ctypes.c_uint8), ("stack", ctypes.c_uint8), ("sparsity", ctypes.c_uint8),
        ("w", ctypes.c_uint16), ("h", ctypes.c_uint16),
        ("n_params", ctypes.c_uint16),
        ("loaded", ctypes.c_uint8),
        ("rows", ctypes.c_uint16), ("cols", ctypes.c_uint16), ("n_feat", ctypes.c_uint16),
        ("params", ctypes.c_float * MAX_PARAMS),
        ("head_params", ctypes.POINTER(ctypes.c_float)),
        ("gx0", ctypes.c_uint16 * MAX_K), ("gy0", ctypes.c_uint16 * MAX_K),
        ("gwx", ctypes.c_float * MAX_K), ("gwy", ctypes.c_float * MAX_K),
        ("hist", (ctypes.c_float * MAX_K) * MAX_STACK),
        ("hist_head", ctypes.c_uint8), ("primed", ctypes.c_uint8),
        ("cw", (ctypes.c_float * MAX_W) * MAX_K),
        ("ch", (ctypes.c_float * MAX_H) * MAX_K),
        ("tmp", (ctypes.c_float * MAX_K) * MAX_H),
        ("feat", ctypes.c_float * MAX_FEAT),
    ]


def build(force=False) -> Path:
    """Compile core/ into build/libmbcore.so if it is missing or stale."""
    ext = {"darwin": "dylib", "win32": "dll"}.get(sys.platform, "so")
    lib = BUILD / f"libmbcore.{ext}"
    sources = [CORE / "mb_policy.c", CORE / "mb_shim.c"]
    deps = sources + [CORE / "mb_policy.h", CORE / "mb_link.h"]
    if not force and lib.exists() and all(lib.stat().st_mtime >= s.stat().st_mtime for s in deps):
        return lib
    BUILD.mkdir(exist_ok=True)
    cc = os.environ.get("CC", "cc")
    cmd = [cc, "-O2", "-std=c99", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
           "-o", str(lib)] + [str(s) for s in sources] + ["-lm"]
    subprocess.run(cmd, check=True)
    return lib


_lib = None


def lib():
    global _lib
    if _lib is None:
        L = ctypes.CDLL(str(build()))
        L.mb_load.argtypes = [ctypes.POINTER(_PolicyStruct), ctypes.c_char_p, ctypes.c_size_t]
        L.mb_load.restype = ctypes.c_int
        L.mb_reset.argtypes = [ctypes.POINTER(_PolicyStruct)]
        L.mb_step.argtypes = [ctypes.POINTER(_PolicyStruct), ctypes.c_char_p,
                              ctypes.POINTER(ctypes.c_float)]
        L.mb_crc32.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        L.mb_crc32.restype = ctypes.c_uint32
        L.mb_sizeof_policy.restype = ctypes.c_size_t
        L.mb_shim_encode.argtypes = [ctypes.c_char_p, ctypes.c_uint8, ctypes.c_char_p]
        L.mb_shim_encode.restype = ctypes.c_uint8
        L.mb_shim_decode.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p,
                                     ctypes.c_size_t]
        L.mb_shim_decode.restype = ctypes.c_size_t
        if L.mb_sizeof_policy() != ctypes.sizeof(_PolicyStruct):
            raise RuntimeError("mb_policy_t layout in ccore.py is out of date with core/mb_policy.h")
        _lib = L
    return _lib


class CPolicy:
    """Same interface as microbot.policy.Policy, backed by the C core."""

    def __init__(self, blob: bytes):
        self._p = _PolicyStruct()
        rc = self.load(blob)
        if rc != 0:
            raise ValueError(f"mb_load failed with code {rc}")
        self._out = (ctypes.c_float * MAX_OUT)()

    def load(self, blob: bytes) -> int:
        """Load another blob into the same struct. Returns mb_load's code."""
        return lib().mb_load(ctypes.byref(self._p), blob, len(blob))

    def reset(self):
        lib().mb_reset(ctypes.byref(self._p))

    def step(self, frame) -> np.ndarray:
        buf = np.ascontiguousarray(frame, dtype=np.uint8).tobytes()
        if len(buf) != self._p.w * self._p.h:
            raise ValueError("frame size does not match the policy")
        lib().mb_step(ctypes.byref(self._p), buf, self._out)
        return np.array(self._out[: self._p.n_out], dtype=np.float32)

    @property
    def features(self) -> np.ndarray:
        return np.array(self._p.feat[: self._p.n_feat], dtype=np.float32)


def load_code(blob: bytes) -> int:
    """Return code of mb_load for a blob, without raising."""
    p = _PolicyStruct()
    return lib().mb_load(ctypes.byref(p), blob, len(blob))


def link_encode(cmd) -> bytes:
    """Motor packet for a list of int8 commands, as the ESP32 sends it."""
    arr = np.asarray(cmd, dtype=np.int8).tobytes()
    out = ctypes.create_string_buffer(16)
    n = lib().mb_shim_encode(arr, len(arr), out)
    return out.raw[:n]


def link_decode(stream: bytes):
    """Run a byte stream through the Nano's parser. Returns the list of decoded packets."""
    out = ctypes.create_string_buffer(max(8, 5 * len(stream)))
    n = lib().mb_shim_decode(stream, len(stream), out, len(out))
    raw, packets, i = out.raw[:n], [], 0
    while i < n:
        k = raw[i]
        packets.append(list(np.frombuffer(raw[i + 1: i + 1 + k], dtype=np.int8)))
        i += 1 + k
    return packets
