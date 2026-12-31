"""The models and the arithmetic the RTL relies on, without any simulation:

- mlkem_ref.py (FIPS 203 written out) against all 240 of NIST's ACVP vectors, and a tampered copy
  failing them (the check can fail)
- model/mk_hw.py (the microprograms run in Python) against the same vectors
- the hardware's shortcuts over every input: Barrett reduction (mk_red), compress by multiply-shift
  and decompress by add-shift (mk_poly)
- the generated RTL tables are up to date (gen.py --check)
- the TRNG health test cutoffs from SP 800-90B's formulas
- the screen model's tables fit the RTL (field widths, string lengths)

    python3 -m pytest -q mlkem/dv/test_model.py          (make -C mlkem model)
"""
import math
import os
import subprocess

import numpy as np

import mkdv as V
import acvp
import mk_hw
import mk_isa as I
import mk_screen as SC
import mlkem_ref as R

Q = 3329


def test_ref_acvp():
    assert acvp.check(acvp.RefKem()) == 240


def test_ref_tampered_fails():
    """the vectors notice a one-constant change in the reference (the inverse NTT's scale)"""
    src = open(os.path.join(V.ROOT, "model", "mlkem_ref.py")).read()
    assert src.count("x * 3303 % Q") == 1
    ns = {}
    exec(compile(src.replace("x * 3303 % Q", "x * 3302 % Q"), "mlkem_ref_bad", "exec"), ns)

    class Bad(acvp.RefKem):
        def __init__(self):
            self.R = type("R", (), ns)
    try:
        n = acvp.check(Bad())
    except AssertionError:
        n = 0
    assert n < 240


def test_hw_model_acvp():
    assert acvp.check(mk_hw.Engine()) == 240


def test_barrett_every_input():
    """mk_red: t = (x * 10079) >> 25, r = x - t q, one conditional subtract == x mod q, x < 2^25"""
    for lo in range(0, 1 << 25, 1 << 22):
        x = np.arange(lo, lo + (1 << 22), dtype=np.int64)
        t = (x * 10079) >> 25
        r = x - t * Q
        assert r.min() >= 0 and r.max() < 2 * Q
        assert (t < (1 << 14)).all()
        r = np.where(r >= Q, r - Q, r)
        assert (r == x % Q).all()


def test_compress_decompress_every_input():
    """mk_poly: Compress_d(a) = ((a << (d+1)) + q) * 20642679 >> 37 (mod 2^d), and
    Decompress_d(y) = (2 q y + 2^d) >> (d + 1), for every a < q, y < 2^d, d in 1, 4, 5, 10, 11, 12-1"""
    a = np.arange(Q, dtype=np.int64)
    for d in range(1, 12):
        hw = ((((a << (d + 1)) + Q) * 20642679) >> 37) & ((1 << d) - 1)
        assert all(int(hw[i]) == R.compress(d, i) for i in range(Q)), d
        y = np.arange(1 << d, dtype=np.int64)
        hw = (2 * Q * y + (1 << d)) >> (d + 1)
        assert all(int(hw[i]) == R.decompress(d, i) for i in range(1 << d)), d
    # the multiply-shift is exact while the numerator stays below 2^24 (2^12 a + q < 2^24 for a < q)
    n = np.arange(1 << 24, dtype=np.int64)
    assert (((n * 20642679) >> 37) == n // (2 * Q)).all()


def test_generated_tables_current():
    r = subprocess.run(["python3", "gen.py", "--check"], cwd=os.path.join(V.ROOT, "model"),
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_microcode_sizes():
    """the ROM and its fields: every value fits its field, every program ends"""
    rom, entry = I.assemble()
    widths = dict((f, w) for f, _, w in I.FIELDS)
    for i in rom:
        for f, v in i.items():
            assert 0 <= v < (1 << widths[f]), (f, v)
    assert len(rom) < 1024
    for row in entry:
        for e in row:
            pc = e
            while rom[pc]["op"] != I.END:
                pc += 1
            assert pc < len(rom)


def test_trng_cutoffs():
    """SP 800-90B 4.4: repetition count cutoff C = 1 + ceil(-log2(alpha) / H) and adaptive proportion
    cutoff = the smallest C with P(B(W, 2^-H) >= C) <= alpha, alpha = 2^-20, for the claimed
    H = 0.5 bit a raw bit and W = 1024 (binary samples) - the parameters in rtl/mk_trng.sv"""
    from scipy.stats import binom
    H, alpha, W = 0.5, 2.0 ** -20, 1024
    rct = 1 + math.ceil(20 / H)
    apt = int(binom.isf(alpha, W, 2 ** -H)) + 1
    assert binom.sf(apt - 1, W, 2 ** -H) <= alpha < binom.sf(apt - 2, W, 2 ** -H)
    src = open(os.path.join(V.RTL, "mk_trng.sv")).read()
    assert "RCT_C = %d" % rct in src and "APT_W = %d" % W in src and "APT_C = %d" % apt in src, (rct, apt)


def test_screen_tables():
    """every field fits the 80 x 30 screen, strings fit their fields, and the font has every
    character the screen uses"""
    for row, col, w, kind, vi, cl, extra in SC.FIELDS:
        assert row < 30 and col + w <= 80
        if kind == "str":
            assert all(len(t) <= w for t, _ in SC.STRS[extra][1]), SC.STRS[extra][0]
    for row, col, t, cl in SC.STATIC:
        assert col + len(t) <= 80
        for ch in t:
            SC._code(ch)
    g = SC.screen([0] * SC.NV)
    assert g.shape == (480, 640)
    assert SC.us(50) == 1 and SC.us(49) == 0 and SC.us(5000) == 100
