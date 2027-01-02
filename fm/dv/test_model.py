"""The model's own checks (no simulator): RDS coding, the burst table, the generated tables, a clean
receive, the protocol, the screen's number formats.

    python3 -m pytest -q fm/dv/test_model.py            (make -C fm model)
"""
import subprocess
import sys

import numpy as np

import fmdv as V
from fmdv import M, P, S, T


def test_rds_code():
    """every encoded block has the syndrome of its offset word; the (26, 16) code corrects every burst of
    up to 5 bits, and the table holds exactly those (all distinct)"""
    rng = np.random.default_rng(1)
    for _ in range(300):
        m = int(rng.integers(0, 1 << 16))
        for k, off in enumerate(("A", "B", "C", "Cp", "D")):
            assert M.syndrome(T.block(m, off)) == M.OFF_T[k]
    seen = {}
    for ln in range(1, 6):
        for inner in range(1 << max(ln - 2, 0)):
            pat = 1 if ln == 1 else (1 << (ln - 1)) | (inner << 1) | 1
            for pos in range(27 - ln):
                s = M.syndrome(pat << pos)
                assert s not in seen, "two bursts share a syndrome"
                seen[s] = (ln, pat << pos)
    assert {s: e for s, e in enumerate(M.CORR) if e} == seen


def test_rds_encoder_decoder():
    """group -> bits -> blocks -> groups (no channel), PS/RT/CT/PI/PTY back"""
    enc = T.RdsEncoder(pi=0xC0DE, ps="ABCDEFGH", rt="Hello", pty=7, ct=(60000, 7, 5, -3), ct_every=5)
    dec = M.RdsDecoder()
    for _ in range(40):
        a, b, c, d = enc.next_group()
        dec.group((a, b, c, d, (0, 0, 0, 0), 0))
    assert dec.pi == 0xC0DE and dec.pty == 7 and dec.ps_text() == "ABCDEFGH" and dec.rt_text() == "Hello"
    assert dec.ct == (60000, 7, 5, -3)


def test_rds_decoder_one_bad_reception():
    """a single wrong but accepted (corrected) block must not reach the screen: PI and PTY/TP need
    two agreeing receptions, a radiotext A/B change and clock time need uncorrected blocks"""
    enc = T.RdsEncoder(pi=0xC0DE, ps="ABCDEFGH", rt="Hello", pty=7, ct=None)
    dec = M.RdsDecoder()
    gs = [enc.next_group()[:4] for _ in range(40)]
    for a, b, c, d in gs:
        dec.group((a, b, c, d, (0, 0, 0, 0), 0))
    assert dec.pi == 0xC0DE and dec.pty == 7 and dec.rt_text() == "Hello"
    a, b, c, d = next(g for g in gs if g[1] >> 12 == 2)
    dec.group((0x1234, b ^ (1 << 4) ^ (3 << 5), c, d, (1, 1, 0, 0), 0))   # wrong PI, PTY, A/B flag
    assert dec.pi == 0xC0DE and dec.pty == 7 and dec.rt_text() == "Hello"
    dec.group((a, (4 << 12) | (b & 0x7E0), 0x1111, 0x2222, (0, 1, 0, 0), 0))   # clock time on a corrected B
    assert dec.ct is None
    for _ in range(2):                                                  # the same new PI twice: shown
        dec.group((0x1234, b, c, d, (0, 0, 0, 0), 0))
    assert dec.pi == 0x1234

def test_receive_clean():
    """a clean stereo station: audio there, separation and RDS working (the model end to end)"""
    secs = 1.0
    n = int(secs * T.FS_MPX) + 64
    L, R = T.tone(n, 1000, 0.5), np.zeros(n)
    st = T.Station(-400e3, 0, (L, R), rds=T.RdsEncoder(ps="CLEAN   "))
    _, u, _ = T.band([st], secs, cnr_db=50, seed=3)
    x = M.receive(u, dict(tune_khz=-400))
    l, r = x["L"][len(x["L"]) // 2:], x["R"][len(x["R"]) // 2:]
    assert np.std(l) > 3000 and 20 * np.log10(np.std(l) / max(np.std(r), 1)) > 40
    assert x["pll"]["stereo"][-1] == 1 and len(x["rds"].groups) >= 8
    assert sum(1 for _, _, s in x["rds"].blocks if s == 2) == 0


def test_tables_current():
    r = subprocess.run([sys.executable, "gen.py", "--check"], cwd=V.os.path.join(V.ROOT, "model"),
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout


def test_protocol():
    cfg = dict(M.CFG_DEF, tune_khz=-700, mode=2, deemph=0, vol=13, maxb=4, centre_khz=101_300, rds_clear=1)
    b = P.cfg_bytes(cfg)
    assert len(b) == 12 and b[:2] == (-700 & 0xFFFF).to_bytes(2, "big") and b[2:7] == bytes([2, 0, 13, 4, 1])
    assert int.from_bytes(b[7:10], "big") == 101_300
    dg = P.sample_datagrams(np.arange(1500) % 256, 5)
    assert len(dg) == 2 and all(len(d) == P.DGRAM_LEN for d in dg) and dg[1][4:8] == (6).to_bytes(4, "big")
    assert dg[1][8 + 1500 - 1024:].count(128) >= 1024 - (1500 - 1024)
    assert [P.key_bytes(k)[:2] for k in ("left", "m")] == [bytes([0xE0, 0x6B]), bytes([0x3A, 0xF0])]


def test_screen_formats():
    f = S.FBY
    assert bytes(S.field_chars(f["freq"], 98100, 1)) == b" 98100"
    assert bytes(S.field_chars(f["tune"], -100, 1)) == b"  -100"
    assert bytes(S.field_chars(f["tune"], 0, 1)) == b"    +0"
    assert bytes(S.field_chars(f["ctoff"], -155, 1)) == b"-155"
    assert bytes(S.field_chars(f["ctoff"], 5, 1)) == b" +05"           # shown as "+0.5"
    assert bytes(S.field_chars(f["cth"], 7, 1)) == b"07"
    assert bytes(S.field_chars(f["pi"], 0xC0DE, 1)) == b"C0DE"
    assert bytes(S.field_chars(f["pi"], 0xC0DE, 0)) == b"----"
    assert bytes(S.field_chars(f["ptyn"], 10, 1)) == b"Pop Music       "
    assert bytes(S.field_chars(f["de"], 2, 1)) == b"75us"
    assert S.log2q(1) == 0 and S.log2q(3) == 16 + 8 and S.log2q(0) == 0
