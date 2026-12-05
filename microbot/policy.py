"""Reference implementation of the policies, in numpy.

This is the spec. core/mb_policy.c has to match it, and tests/test_parity.py
checks that it does. Everything is float32 so the two agree to rounding.

    glimpse + affine    K evolved pixel locations, one linear layer (the glimpse policy).
    scope + bilinear    DCT, k x k block, percentile sparsification, w1 M W2 + b (SCOPE).

The other two encoder/head pairings also work.
"""

import numpy as np

from .spec import PolicySpec

F = np.float32


def dct_basis(k: int, n: int) -> np.ndarray:
    """First k rows of the orthonormal DCT-II basis for length n. Shape (k, n), float64."""
    u = np.arange(k)[:, None]
    i = np.arange(n)[None, :]
    basis = np.cos(np.pi * (2 * i + 1) * u / (2 * n))
    alpha = np.full((k, 1), np.sqrt(2.0 / n))
    alpha[0, 0] = np.sqrt(1.0 / n)
    return alpha * basis


def percentile_threshold(abs_values: np.ndarray, p: int) -> np.float32:
    """p-th percentile with linear interpolation, in float32, as the C core does it."""
    s = np.sort(abs_values.astype(F).ravel())
    n = s.size
    pos = F(p) * F(n - 1) / F(100.0)
    lo = int(np.floor(pos))
    frac = F(pos - F(lo))
    thr = s[lo]
    if lo + 1 < n:
        thr = F(thr + frac * (s[lo + 1] - s[lo]))
    return thr


class Policy:
    """policy = Policy(spec, genome); policy.reset(); out = policy.step(frame)."""

    def __init__(self, spec: PolicySpec, genome):
        g = np.asarray(genome, dtype=F).ravel()
        if g.size != spec.n_params:
            raise ValueError(f"genome has {g.size} values, spec needs {spec.n_params}")
        self.spec = spec
        self.genome = g
        w, h, k = spec.frame_w, spec.frame_h, spec.k

        if spec.encoder == "glimpse":
            loc = np.tanh(g[: 2 * k].reshape(k, 2))
            fx = (loc[:, 0] + F(1)) * F(0.5) * F(w - 1)
            fy = (loc[:, 1] + F(1)) * F(0.5) * F(h - 1)
            self.x0 = np.clip(np.floor(fx).astype(int), 0, w - 2)
            self.y0 = np.clip(np.floor(fy).astype(int), 0, h - 2)
            self.wx = (fx - self.x0).astype(F)
            self.wy = (fy - self.y0).astype(F)
        else:
            self.cw = (dct_basis(k, w) / (255.0 * np.sqrt(w))).astype(F)
            self.ch = (dct_basis(k, h) / np.sqrt(h)).astype(F)

        hp = g[spec.n_loc:]
        n_out, d, rows, cols = spec.n_out, spec.n_features, spec.rows, spec.cols
        if spec.head == "affine":
            self.W = hp[: n_out * d].reshape(n_out, d)
            self.b = hp[n_out * d:]
        else:
            self.w1 = hp[:rows]
            self.W2 = hp[rows: rows + cols * n_out].reshape(cols, n_out)
            self.b = hp[rows + cols * n_out:]
        self.reset()

    def reset(self):
        """Forget frame history. Call at the start of every episode."""
        self.hist = None
        self.features = np.zeros(self.spec.n_features, dtype=F)

    @property
    def locations(self):
        """Glimpse locations in pixel coordinates, shape (k, 2) as (x, y)."""
        if self.spec.encoder != "glimpse":
            return None
        return np.stack([self.x0 + self.wx, self.y0 + self.wy], axis=1)

    def _glimpse(self, img):
        x0, y0, wx, wy = self.x0, self.y0, self.wx, self.wy
        inv = F(1.0 / 255.0)
        a = img[y0, x0].astype(F) * inv
        b = img[y0, x0 + 1].astype(F) * inv
        c = img[y0 + 1, x0].astype(F) * inv
        d = img[y0 + 1, x0 + 1].astype(F) * inv
        one = F(1)
        s = a * (one - wx) * (one - wy) + b * wx * (one - wy) + c * (one - wx) * wy + d * wx * wy
        if self.hist is None:
            # First frame of an episode fills the whole history.
            self.hist = [s] * self.spec.stack
        else:
            self.hist = self.hist[1:] + [s]
        return np.concatenate(self.hist).astype(F)

    def _scope(self, img):
        m = (self.ch @ (img.astype(F) @ self.cw.T)).astype(F)
        if self.spec.sparsity > 0:
            thr = percentile_threshold(np.abs(m), self.spec.sparsity)
            m = np.where(np.abs(m) < thr, F(0), m)
        return m.ravel().astype(F)

    def step(self, frame) -> np.ndarray:
        """frame: gray uint8, shape (h, w) or flat. Returns n_out motor commands in [-1, 1]."""
        spec = self.spec
        img = np.asarray(frame).reshape(spec.frame_h, spec.frame_w)
        z = self._glimpse(img) if spec.encoder == "glimpse" else self._scope(img)
        self.features = z
        if spec.head == "affine":
            y = self.W @ z + self.b
        else:
            y = self.w1 @ z.reshape(spec.rows, spec.cols) @ self.W2 + self.b
        return np.tanh(y.astype(F))


def describe(spec: PolicySpec, genome) -> str:
    """The whole policy as text: where it looks and how it maps that to motors."""
    p = Policy(spec, genome)
    np.set_printoptions(precision=3, suppress=True, linewidth=120)
    lines = [f"{spec.encoder} + {spec.head}, {spec.n_params} parameters, "
             f"{spec.n_features} inputs, {spec.n_out} outputs, frame {spec.frame_w}x{spec.frame_h}"]
    if spec.encoder == "glimpse":
        lines.append(f"glimpse locations (x, y) in pixels, stack {spec.stack}:")
        for i, (x, y) in enumerate(p.locations):
            lines.append(f"  g{i}: ({x:6.1f}, {y:6.1f})")
    else:
        lines.append(f"DCT block {spec.k}x{spec.k}, sparsity percentile {spec.sparsity}")
    if spec.head == "affine":
        for j in range(spec.n_out):
            lines.append(f"motor {j}: tanh(W . z + {p.b[j]:+.3f}), W as rows x cols =")
            lines.append(str(p.W[j].reshape(spec.rows, spec.cols)))
    else:
        lines.append(f"w1 (per row): {p.w1}")
        for j in range(spec.n_out):
            lines.append(f"motor {j}: W2 column {p.W2[:, j]}, bias {p.b[j]:+.3f}")
    return "\n".join(lines)
