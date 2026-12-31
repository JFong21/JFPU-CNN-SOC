"""The bit-exact model (ldpc/model/ld_model.py) and its helpers on their own: the code tables, the
encoder, the generated RTL tables, the decoder's rotated schedule as the RTL runs it, the C copy
used for the error-rate curves, the test payload, the datagram and the screen. (make -C ldpc model)"""
import os
import struct
import subprocess
import sys

import numpy as np
import pytest

import lddv as V

C, M = V.C, V.M
sys.path.insert(0, os.path.join(V.ROOT, "host"))
sys.path.insert(0, os.path.join(V.ROOT, "model"))
import gen          # noqa: E402
import ld_send as H  # noqa: E402

Z = C.Z


def test_tables_structure():
    """every rate: 24 block columns, the dual-diagonal parity part, the row weights of 802.11n"""
    for rate in C.RATES:
        C.check_structure(rate)
    weights = {r: sorted({len(c) for c, _ in C.rows(r)}) for r in C.RATES}
    assert weights == {"1/2": [7, 8], "2/3": [11], "3/4": [14, 15], "5/6": [19, 20]}
    # spot check against the standard's printed table (IEEE 802.11-2020 Table 19-15, rate 1/2, Z = 81)
    assert C.rows("1/2")[0] == ([0, 4, 6, 8, 10, 12, 13], [57, 50, 11, 50, 79, 1, 0])


@pytest.mark.parametrize("rate", C.RATES)
def test_encoder(rate):
    """systematic, and H c = 0 (against the full matrix built separately from the shifts)"""
    rng = np.random.default_rng(1)
    u = rng.integers(0, 2, (8, C.k(rate))).astype(np.uint8)
    cw = C.encode(u, rate)
    assert (cw[:, :C.k(rate)] == u).all()
    Hm = C.H(rate)
    assert not ((Hm.astype(np.int64) @ cw.T.astype(np.int64)) % 2).any()
    assert C.syndrome_ok(cw, rate).all()
    bad = cw.copy()
    bad[:, 5] ^= 1
    assert not C.syndrome_ok(bad, rate).any()


def test_generated_tables_current():
    """rtl/ld_tables.svh is what gen.py writes now"""
    assert subprocess.run([sys.executable, "gen.py", "--check"], cwd=os.path.join(V.ROOT, "model")).returncode == 0


def rotated_decode(q, rate, maxit):
    """the decoder as the RTL runs it: blocks stored rotated, one rotation by the tables' relative
    shifts per read, compressed messages (min1, min2, index, signs) per layer, the same stop rule"""
    edges, layers, unload = gen.tables()
    ri, mbv = C.RATES.index(rate), C.mb(rate)
    app = [np.array(q[c * Z:(c + 1) * Z], np.int64) << M.SH for c in range(C.NB)]
    st, conv, it = {}, False, 0
    for t in range(maxit):
        changed = odd = False
        for l in range(mbv):
            f, d = layers[(ri, l)]
            Q, olds = [], []
            for k in range(d):
                c, relf, rel = edges[f + k]
                v = np.roll(app[c], -(relf if t == 0 else rel))
                ro = 0
                if l in st:
                    m1, m2, ix, sg, prod = st[l]
                    mag = np.where(ix == k, m2, m1)
                    ro = np.where(sg[k] ^ prod, -mag, mag)
                Q.append(M.sat(v - ro, M.QB))
                olds.append(v < 0)
            mag = [np.minimum(np.abs(x), M.RM) for x in Q]
            m1, ix, m2 = mag[0].copy(), np.zeros(Z, int), np.full(Z, M.RM)
            for k in range(1, d):
                lt = mag[k] < m1
                lt2 = ~lt & (mag[k] < m2)
                m2 = np.where(lt, m1, np.where(lt2, mag[k], m2))
                m1 = np.where(lt, mag[k], m1)
                ix = np.where(lt, k, ix)
            m1, m2 = np.maximum(m1 - M.OFF, 0), np.maximum(m2 - M.OFF, 0)
            sg = [x < 0 for x in Q]
            prod = np.bitwise_xor.reduce(sg)
            par = np.zeros(Z, bool)
            for k in range(d):
                c = edges[f + k][0]
                mag = np.where(ix == k, m2, m1)
                an = M.sat(Q[k] + np.where(sg[k] ^ prod, -mag, mag), M.AB)
                changed |= bool(((an < 0) != olds[k]).any())
                par ^= an < 0
                app[c] = an
            odd |= bool(par.any())
            st[l] = (m1, m2, ix, sg, prod)
        it += 1
        if not changed and not odd:
            conv = True
            break
    info = np.concatenate([np.roll(app[c], -unload[(ri, c)]) < 0 for c in range(C.kb(rate))]).astype(np.uint8)
    return info, it, conv


@pytest.mark.parametrize("rate", C.RATES)
def test_rotated_schedule_equals_model(rate):
    rng = np.random.default_rng(3)
    u = rng.integers(0, 2, (4, C.k(rate)))
    cw = C.encode(u, rate)
    for eb in (1.0, 2.5, 4.0):
        _, llr = M.channel_llr(rng, cw, eb, rate)
        q = M.quantize(llr)
        r = M.decode(q, rate, 12)
        for b in range(4):
            info, it, conv = rotated_decode(q[b], rate, 12)
            assert (info == r["info"][b]).all() and it == r["iters"][b] and conv == r["conv"][b], (eb, b)


def test_decoder_basics():
    """clean input: one iteration, converged; channel errors at a good Eb/N0 are all repaired; the
    stop rule only says converged when H x = 0"""
    rng = np.random.default_rng(5)
    for rate in C.RATES:
        u = rng.integers(0, 2, (16, C.k(rate)))
        cw = C.encode(u, rate)
        q = np.where(cw == 1, -7, 7)
        r = M.decode(q, rate)
        assert (r["iters"] == 1).all() and r["conv"].all() and (r["info"] == u).all()
        _, llr = M.channel_llr(rng, cw, 4.5, rate)
        q = M.quantize(llr)
        assert ((q[:, :C.k(rate)] < 0) != u).any()          # the channel did flip bits
        r = M.decode(q, rate, 20)
        assert (r["info"] == u).all() and r["conv"].all()
    for rate in C.RATES:
        _, llr = M.channel_llr(rng, C.encode(rng.integers(0, 2, (64, C.k(rate))), rate), -1.0, rate)
        r = M.decode(M.quantize(llr), rate, 5)
        assert C.syndrome_ok(r["bits"][r["conv"]], rate).all()


def test_c_decoder_equals_model():
    """ber.py's C copy of the fixed-point decoder gives the same bits and iteration counts"""
    import ber
    rng = np.random.default_rng(7)
    for rate in C.RATES:
        f = ber.Fast(rate)
        cw = C.encode(rng.integers(0, 2, (6, C.k(rate))), rate)
        for eb in (1.0, 2.5):
            _, llr = M.channel_llr(rng, cw, eb, rate)
            q = M.quantize(llr)
            for mi in (3, 20):
                r = M.decode(q, rate, mi)
                for b in range(6):
                    bits, it, conv = f.fixed(q[b], mi)
                    assert (bits == r["bits"][b]).all() and it == r["iters"][b] and conv == r["conv"][b]


def test_quantize_and_channel():
    assert list(M.quantize(np.array([-100.0, -3.4, -0.6, -0.4, 0.4, 0.6, 3.6, 100.0]))) == [-7, -3, -1, 0, 0, 1, 4, 7]
    rng = np.random.default_rng(2)
    cw = np.zeros((1, C.N), np.uint8)
    y, llr = M.channel_llr(rng, cw, 20.0, "1/2")
    assert (llr > 0).all()                                  # 0 -> +1, positive LLR means 0


def test_prbs():
    """x^31 + x^28 + 1: every bit is the XOR of the bits 31 and 28 before it; the seed rule"""
    b = M.prbs_bits(M.prbs_seed(3, 9), 400).astype(int)
    assert all(b[n] == b[n - 31] ^ b[n - 28] for n in range(31, 400))
    assert M.prbs_seed(0, 0) == 0x5A5A5A5A & 0x7FFFFFFF
    assert M.prbs_seed(0x8000, 0) == M.prbs_seed(0, 0)      # seq's top bit is not used
    assert M.prbs_seed(0x5A5A & 0x7FFF, 0x5A5A) == 1         # an all-zero state becomes 1


def test_datagram():
    rng = np.random.default_rng(4)
    q = rng.integers(-8, 8, C.N)
    q[q == -8] = -7
    dg = M.datagram(q, "3/4", 0x1234, 0xBEEF, maxit=20, test=True)
    assert len(dg) == M.DLEN == 980
    assert dg[:3] == b"LD\x02" and dg[3] == 2 | (20 << 2) and dg[4:8] == b"\x12\x34\xbe\xef"
    back = np.array([(v ^ 8) - 8 for byte in dg[M.HDR:] for v in (byte >> 4, byte & 15)])
    assert (back == q).all()
    assert M.maxit_of(M.datagram(q, "1/2", 0, maxit=64)[3]) == 64
    assert M.maxit_of(1 | (7 << 2)) == 7


def test_pictures():
    rng = np.random.default_rng(6)
    pic = rng.integers(0, 4096, (M.PH, M.PW))
    assert (M.bits_to_picture(M.picture_bits(pic)) == pic).all()
    for rate in C.RATES:
        info = M.picture_info(pic, rate)
        assert info.shape == (M.n_cw(rate), C.k(rate))
        assert (info.reshape(-1)[:M.PIC_BITS] == M.picture_bits(pic)).all()
        assert C.k(rate) % 6 == 0                            # whole half-pixels (the frame buffer)
    b = M.Board()
    cw = C.encode(M.picture_info(pic, "5/6")[:1], "5/6")[0]
    b.apply(np.where(cw == 1, -7, 7), "5/6", 0)
    assert (b.dec[:C.k("5/6")] == M.picture_bits(pic)[:C.k("5/6")]).all() and b.cnt["cw"] == 1


def test_screen():
    assert M.text_row(3, "1/2", {"cw": 1234567}) == " CODEWORDS" + " " * 22 + "1234567 "
    assert M.text_row(5, "1/2", {"avg": 57}).rstrip().endswith("5.7")
    assert M.text_row(2, "5/6", {}).strip() == "LDPC 1944 RATE 5/6"
    raw = np.full((M.PH, M.PW), 0x123)
    dec = np.full((M.PH, M.PW), 0x456)
    s = M.screen(raw, dec, "1/2", {"cw": 1})
    assert s.shape == (480, 640) and s[0, 0] == 0x123 and s[239, 639] == 0x456
    assert set(np.unique(s[240:])) <= {0, 0xCCC, 0xEE2}


def test_host_helpers():
    pl = b"LDR" + struct.pack(">18I", *range(18))
    d = H.parse_stats(pl)
    assert d["datagrams"] == 0 and d["switches"] == 15 and d["test_bits"] == 7 | (8 << 32)
    rng = np.random.default_rng(8)
    info = rng.integers(0, 2, (3, C.k("2/3"))).astype(np.uint8)
    dgs = H.codeword_datagrams(info, "2/3", 10.0, rng, first_cw=5, seq=7, maxit=9)
    assert [dg[4] << 8 | dg[5] for dg in dgs] == [5, 6, 7] and all(dg[6:8] == b"\x00\x07" for dg in dgs)
    for i, dg in enumerate(dgs):
        q = np.array([(v ^ 8) - 8 for byte in dg[M.HDR:] for v in (byte >> 4, byte & 15)])
        assert (M.decode(q[None], "2/3")["info"][0] == info[i]).all()
