"""The C core the robot runs has to match the Python reference."""

import itertools
import struct
import zlib

import numpy as np
import pytest

from microbot import Policy, PolicySpec, pack_blob, unpack_blob
from microbot import ccore
from microbot.policy import dct_basis, percentile_threshold

TOL = 2e-4

try:
    ccore.lib()
except Exception:
    pytest.skip("needs a C compiler (cc) to build the robot's C core", allow_module_level=True)


def specs():
    out = []
    for head, n_out in itertools.product(["affine", "bilinear"], [1, 2, 4]):
        for k, stack in [(1, 1), (2, 1), (8, 2), (8, 4), (16, 4)]:
            out.append(PolicySpec("glimpse", head, n_out, k, stack))
        for k, sp in [(1, 0), (4, 0), (8, 50), (8, 90), (11, 25), (16, 75)]:
            out.append(PolicySpec("scope", head, n_out, k, 1, sp))
    out.append(PolicySpec("glimpse", "affine", 2, 8, 2, 0, 96, 96))
    out.append(PolicySpec("scope", "bilinear", 2, 6, 1, 60, 80, 60))
    return out


def frames(rng, spec, n):
    """A mix of noise and smooth images, so both encoders see structure."""
    h, w = spec.frame_h, spec.frame_w
    yy, xx = np.mgrid[0:h, 0:w]
    out = []
    for i in range(n):
        if i % 2 == 0:
            f = rng.integers(0, 256, (h, w))
        else:
            cx, cy, r = rng.uniform(0, w), rng.uniform(0, h), rng.uniform(5, 40)
            f = 40 + 180 * (np.hypot(xx - cx, yy - cy) < r) + rng.normal(0, 6, (h, w))
        out.append(np.clip(f, 0, 255).astype(np.uint8))
    return out


@pytest.mark.parametrize("spec", specs(), ids=lambda s: f"{s.encoder}-{s.head}-o{s.n_out}-k{s.k}-s{s.stack}-p{s.sparsity}-{s.frame_w}")
def test_c_matches_python(spec):
    rng = np.random.default_rng(zlib.crc32(spec.to_json().encode()))
    for trial in range(3):
        genome = rng.normal(0, 0.5, spec.n_params)
        py = Policy(spec, genome)
        c = ccore.CPolicy(pack_blob(spec, genome))
        for episode in range(2):
            py.reset()
            c.reset()
            for f in frames(rng, spec, 7):
                a, b = py.step(f), c.step(f)
                np.testing.assert_allclose(c.features, py.features, atol=TOL, rtol=0)
                np.testing.assert_allclose(b, a, atol=TOL, rtol=0)
                assert np.all(np.abs(b) <= 1.0)


def test_struct_layout_matches():
    assert ccore.lib().mb_sizeof_policy() > 0  # lib() raises if ctypes and C disagree


def test_blob_roundtrip_and_crc():
    spec = PolicySpec("scope", "bilinear", 2, 8, 1, 50)
    genome = np.random.default_rng(0).normal(size=spec.n_params)
    blob = pack_blob(spec, genome)
    spec2, genome2 = unpack_blob(blob)
    assert spec2 == spec
    np.testing.assert_allclose(genome2, genome.astype(np.float32))
    assert ccore.lib().mb_crc32(blob[:-4], len(blob) - 4) == struct.unpack("<I", blob[-4:])[0]


def test_c_rejects_bad_blobs():
    spec = PolicySpec("glimpse", "affine", 2, 8, 2)
    blob = pack_blob(spec, np.zeros(spec.n_params))
    assert ccore.load_code(blob) == 0
    assert ccore.load_code(blob[:-1]) == 1                      # truncated
    assert ccore.load_code(b"XXXX" + blob[4:]) == 2             # magic
    flipped = bytearray(blob)
    flipped[20] ^= 0x01
    assert ccore.load_code(bytes(flipped)) == 3                 # crc
    assert ccore.load_code(b"") == 1

    def reheader(**kw):
        """Rebuild the blob with header fields overridden and a valid crc."""
        f = dict(enc=1, head=1, n_out=2, k=8, stack=2, sp=0, w=160, h=120, n=spec.n_params)
        f.update(kw)
        body = struct.pack("<4sBBBBBBHHH", b"MBP1", f["enc"], f["head"], f["n_out"], f["k"],
                           f["stack"], f["sp"], f["w"], f["h"], f["n"]) + blob[16:-4]
        return body + struct.pack("<I", zlib.crc32(body))

    assert ccore.load_code(reheader()) == 0
    assert ccore.load_code(reheader(k=17)) == 4
    assert ccore.load_code(reheader(n_out=5)) == 4
    assert ccore.load_code(reheader(stack=5)) == 4
    assert ccore.load_code(reheader(w=161)) == 4
    assert ccore.load_code(reheader(enc=3)) == 4
    assert ccore.load_code(reheader(sp=100)) == 4
    assert ccore.load_code(reheader(k=4)) == 5                  # fields valid, count wrong


def test_rejected_blob_keeps_the_loaded_policy():
    spec = PolicySpec("scope", "bilinear", 2, 8, 1, 50)
    rng = np.random.default_rng(4)
    genome = rng.normal(size=spec.n_params)
    blob = pack_blob(spec, genome)
    c = ccore.CPolicy(blob)
    frame = rng.integers(0, 256, (120, 160), dtype=np.uint8)
    before = c.step(frame)
    assert c.load(blob[:-2]) == 1
    assert c.load(b"MBP1" + blob[4:-4] + b"\0\0\0\0") == 3
    np.testing.assert_array_equal(c.step(frame), before)


def test_glimpse_first_frame_fills_history():
    spec = PolicySpec("glimpse", "affine", 1, 4, 3)
    rng = np.random.default_rng(1)
    p = Policy(spec, rng.normal(size=spec.n_params))
    f = frames(rng, spec, 2)
    p.step(f[0])
    z = p.features.reshape(3, 4)
    np.testing.assert_array_equal(z[0], z[2])
    p.step(f[1])
    z2 = p.features.reshape(3, 4)
    np.testing.assert_array_equal(z2[0], z[0])   # oldest row is still frame 0
    assert not np.array_equal(z2[2], z[2])       # newest row is frame 1


def test_glimpse_reads_the_pixel_it_points_at():
    spec = PolicySpec("glimpse", "affine", 1, 1, 1)
    g = np.zeros(spec.n_params)
    g[0], g[1] = np.arctanh(0.5), np.arctanh(-0.5)   # x = 0.75*(w-1), y = 0.25*(h-1)
    p = Policy(spec, g)
    x, y = p.locations[0]
    assert abs(x - 0.75 * 159) < 1e-3 and abs(y - 0.25 * 119) < 1e-3
    img = np.zeros((120, 160), np.uint8)
    img[int(y):int(y) + 2, int(x):int(x) + 2] = 255
    p.step(img)
    assert abs(p.features[0] - 1.0) < 1e-5


def test_dct_matches_scipy_and_the_published_scope_forward_pass():
    """DCT, top-left block, percentile sparsification, w1 M W2 + b, written out with scipy."""
    dct = pytest.importorskip("scipy.fftpack").dct
    rng = np.random.default_rng(2)
    frame = rng.integers(0, 256, (120, 160)).astype(np.float64)
    full = dct(dct(frame.T, norm="ortho").T, norm="ortho")
    k = 8
    mine = dct_basis(k, 120) @ frame @ dct_basis(k, 160).T
    np.testing.assert_allclose(mine, full[:k, :k], atol=1e-8)

    spec = PolicySpec("scope", "bilinear", 3, k, 1, 60)
    genome = rng.normal(size=spec.n_params)
    p = Policy(spec, genome)
    out = p.step(frame.astype(np.uint8))

    m = full[:k, :k] / (255.0 * np.sqrt(160 * 120))
    thr = np.percentile(np.abs(m), 60)
    m[np.abs(m) < thr] = 0.0
    w1 = genome[:k].reshape(1, k)
    w2 = genome[k:k + k * 3].reshape(k, 3)
    b = genome[k + k * 3:]
    np.testing.assert_allclose(out, np.tanh((w1 @ m @ w2 + b).ravel()), atol=1e-4)


def test_percentile_matches_numpy():
    rng = np.random.default_rng(3)
    for n in [1, 4, 64, 121, 256]:
        a = np.abs(rng.normal(size=n)).astype(np.float32)
        for p in [0, 1, 25, 50, 90, 99]:
            assert abs(float(percentile_threshold(a, p)) - np.percentile(a, p)) < 1e-5


def test_link_roundtrip_and_resync():
    pkt = ccore.link_encode([100, -100])
    assert pkt[0] == 0xA5 and pkt[1] == 2 and len(pkt) == 5
    assert ccore.link_decode(pkt) == [[100, -100]]
    assert ccore.link_decode(ccore.link_encode([-127, 0, 127, 5])) == [[-127, 0, 127, 5]]

    bad = bytearray(pkt)
    bad[3] ^= 0x10
    assert ccore.link_decode(bytes(bad)) == []

    # garbage, a corrupt packet, then two good ones
    stream = b"\x00\xa5\x09\xff" + bytes(bad) + pkt + ccore.link_encode([7])
    assert ccore.link_decode(stream) == [[100, -100], [7]]

    # a payload byte equal to the start byte must not break framing
    tricky = ccore.link_encode([-91, -91])       # -91 == 0xA5
    assert ccore.link_decode(tricky + tricky) == [[-91, -91], [-91, -91]]
