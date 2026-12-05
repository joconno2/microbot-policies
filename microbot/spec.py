"""Policy spec and the binary blob the robot loads.

The spec fixes the architecture. The genome is the flat float vector CMA-ES
evolves. `pack_blob` turns the pair into the bytes core/mb_policy.c parses.
"""

import json
import struct
import zlib
from dataclasses import asdict, dataclass

import numpy as np

ENCODERS = {"glimpse": 1, "scope": 2}
HEADS = {"affine": 1, "bilinear": 2}
_ENC_NAMES = {v: k for k, v in ENCODERS.items()}
_HEAD_NAMES = {v: k for k, v in HEADS.items()}

MAX_W, MAX_H, MAX_K, MAX_STACK, MAX_OUT = 160, 120, 16, 4, 4
MAGIC = b"MBP1"
HEADER = "<4sBBBBBBHHH"
HEADER_SIZE = struct.calcsize(HEADER)


@dataclass(frozen=True)
class PolicySpec:
    """Architecture of one policy.

    encoder   "glimpse": k evolved pixel locations, last `stack` frames kept.
              "scope": DCT, top-left k x k block, `sparsity` percentile zeroed.
    head      "affine" or "bilinear".
    n_out     motor channels. 2 for differential drive: left wheel, right wheel.
    """

    encoder: str = "glimpse"
    head: str = "affine"
    n_out: int = 2
    k: int = 8
    stack: int = 2
    sparsity: int = 0
    frame_w: int = 160
    frame_h: int = 120

    def __post_init__(self):
        if self.encoder not in ENCODERS:
            raise ValueError(f"encoder must be one of {sorted(ENCODERS)}")
        if self.head not in HEADS:
            raise ValueError(f"head must be one of {sorted(HEADS)}")
        if not 1 <= self.n_out <= MAX_OUT:
            raise ValueError(f"n_out must be 1..{MAX_OUT}")
        if not 1 <= self.k <= MAX_K:
            raise ValueError(f"k must be 1..{MAX_K}")
        if not 1 <= self.stack <= MAX_STACK:
            raise ValueError(f"stack must be 1..{MAX_STACK}")
        if not 0 <= self.sparsity <= 99:
            raise ValueError("sparsity is a percentile, 0..99")
        if not (2 <= self.frame_w <= MAX_W and 2 <= self.frame_h <= MAX_H):
            raise ValueError(f"frame must fit in {MAX_W}x{MAX_H}")

    @property
    def rows(self):
        return self.stack if self.encoder == "glimpse" else self.k

    @property
    def cols(self):
        return self.k

    @property
    def n_features(self):
        return self.rows * self.cols

    @property
    def n_loc(self):
        """Genome entries spent on glimpse locations."""
        return 2 * self.k if self.encoder == "glimpse" else 0

    @property
    def n_head(self):
        if self.head == "affine":
            return self.n_out * self.n_features + self.n_out
        return self.rows + self.cols * self.n_out + self.n_out

    @property
    def n_params(self):
        return self.n_loc + self.n_head

    def to_json(self):
        return json.dumps(asdict(self))

    @classmethod
    def from_dict(cls, d):
        return cls(**d)


def pack_blob(spec: PolicySpec, genome) -> bytes:
    g = np.asarray(genome, dtype="<f4").ravel()
    if g.size != spec.n_params:
        raise ValueError(f"genome has {g.size} values, spec needs {spec.n_params}")
    if not np.all(np.isfinite(g)):
        raise ValueError("genome has non-finite values")
    stack = spec.stack if spec.encoder == "glimpse" else 1
    body = struct.pack(HEADER, MAGIC, ENCODERS[spec.encoder], HEADS[spec.head], spec.n_out,
                       spec.k, stack, spec.sparsity, spec.frame_w, spec.frame_h, spec.n_params)
    body += g.tobytes()
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)


def unpack_blob(blob: bytes):
    """Inverse of pack_blob. Returns (spec, genome)."""
    if len(blob) < HEADER_SIZE + 4:
        raise ValueError("blob too short")
    magic, enc, head, n_out, k, stack, sparsity, w, h, n = struct.unpack_from(HEADER, blob)
    if magic != MAGIC:
        raise ValueError("bad magic")
    if len(blob) != HEADER_SIZE + 4 * n + 4:
        raise ValueError("blob length does not match its header")
    (crc,) = struct.unpack_from("<I", blob, len(blob) - 4)
    if crc != (zlib.crc32(blob[:-4]) & 0xFFFFFFFF):
        raise ValueError("bad crc")
    if enc not in _ENC_NAMES or head not in _HEAD_NAMES:
        raise ValueError("unknown encoder or head id")
    spec = PolicySpec(_ENC_NAMES[enc], _HEAD_NAMES[head], n_out, k, stack, sparsity, w, h)
    genome = np.frombuffer(blob, dtype="<f4", count=n, offset=HEADER_SIZE).astype(np.float64)
    return spec, genome
