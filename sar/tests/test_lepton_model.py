"""The Lepton model against the datasheet's rules (run: python3 -m pytest sar/tests)."""
import numpy as np
from sar import lepton as L


def test_crc_known_vector():
    # CRC-16/XMODEM (same polynomial, init 0) of "123456789" is 0x31C3
    assert L.crc16(b'123456789') == 0x31C3


def test_packet_layout():
    f = np.arange(L.W * L.H, dtype=np.uint16).reshape(L.H, L.W)
    pk = L.segment_packets(f, 3)
    assert len(pk) == 60 and all(len(p) == 164 for p in pk)
    assert pk[20][0] >> 4 == 3 and pk[19][0] >> 4 == 0
    # packet 5 of segment 3 = row 62, right half
    px = np.frombuffer(pk[5][4:], dtype='>u2')
    assert (px == f[62, 80:]).all()
    for p in pk:                    # CRC check as a host would do it
        c = bytearray(p)
        c[0] &= 0x0F
        crc = c[2] << 8 | c[3]
        c[2] = c[3] = 0
        assert L.crc16(c) == crc


def test_tile_stats_hand():
    f = np.full((L.H, L.W), 29315, dtype=np.uint16)
    f[16, 21] = 31000                       # tile 9 (row 1, col 1), at (1, 1) in it
    f[17, 22] = 31000                       # same value later: the first one wins
    f[119, 159] = 40000                     # tile 63, at (19, 14)
    w = L.tile_stats(f, 30000, 31315, 37315)
    assert w[18] == 31000 | 1 << 16 | 1 << 21 and w[19] == 2
    assert w[126] == 40000 | 19 << 16 | 14 << 21 and w[127] == 1 << 16
    assert w[0] == 29315 and w[1] == 0


def test_scene_hot_and_warm():
    rng = np.random.default_rng(1)
    f = L.scene(rng, people=[(40, 30, 3)], fires=[(120, 90, 5)])
    assert L.tl_to_c(f[30, 40]) > 30 and L.tl_to_c(f[90, 120]) > 350
