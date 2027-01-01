"""The board's UDP protocol (fm/rtl/fm_udp.sv, fm_ctl.sv; fm/README.md "Protocol").

  samples  PC -> board port 29200: 'F' 'M' 0 0, seq (32, big-endian), 512 I/Q byte pairs (uc8, I first)
  audio    board -> PC, from 29200 to whoever sent the last samples: 'F' 'M' 'A' ng, seq (16), 0 0,
           2 group slots of 12 bytes (A B C D big-endian, statuses (A in bits 7:6, 0 good, 1 fixed,
           2 bad), C' flag, 0 0; the first ng are real), 256 stereo frames (L, R: 16-bit big-endian)
  control  port 29201: 'Q' -> 'F' 'M' 'S' + 24 32-bit counters (STATS); 'C' + 12 bytes (cfg_bytes): set,
           answered the same way
"""
import struct

import numpy as np

PORT, CPORT = 29200, 29201
DG = 512                                  # samples a datagram
DGRAM_LEN = 8 + 2 * DG
AUDIO_LEN = 8 + 24 + 4 * 256
STATS = ("dgrams", "bad", "lost", "resync", "wait", "asent", "adrop", "gdrop", "samples", "q_m1", "q_var", "q_pw",
         "p_snr", "p_li4", "flags", "pi", "sync_loss", "blk_ok", "blk_bad", "groups", "as_step", "as_fill_under",
         "as_resync_run", "cfg")


def sample_datagram(seq, iq):
    iq = np.asarray(iq, np.uint8)
    assert len(iq) == 2 * DG
    return b"FM\x00\x00" + struct.pack(">I", seq & 0xFFFFFFFF) + iq.tobytes()


def sample_datagrams(iq, seq0=0):
    """uc8 I/Q bytes -> datagrams (the last one padded with mid-scale samples)"""
    iq = np.asarray(iq, np.uint8)
    n = -(-len(iq) // (2 * DG)) * 2 * DG
    if n > len(iq):
        iq = np.concatenate([iq, np.full(n - len(iq), 128, np.uint8)])
    return [sample_datagram(seq0 + k, iq[2 * DG * k:2 * DG * (k + 1)]) for k in range(n // (2 * DG))]


def cfg_bytes(cfg):
    import fm_model as M
    c = dict(M.CFG_DEF, **(cfg or {}))
    return (struct.pack(">h", c["tune_khz"]) + bytes([c["mode"], c["deemph"], c["vol"], c["maxb"],
                                                      1 if c.get("rds_clear") else 0])
            + c["centre_khz"].to_bytes(3, "big") + b"\x00\x00")


def cfg_datagram(cfg):
    return b"C" + cfg_bytes(cfg)


def s32(v):
    return v - (1 << 32) if v >> 31 else v


def parse_stats(pl):
    assert pl[:3] == b"FMS" and len(pl) == 3 + 4 * len(STATS), pl[:8]
    v = struct.unpack(">%dI" % len(STATS), pl[3:])
    s = dict(zip(STATS, v))
    for k in ("p_snr", "p_li4", "as_step"):
        s[k] = s32(s[k])
    f = s["flags"]
    s.update(stereo=(f >> 15) & 1, blend=(f >> 10) & 31, rds_sync=(f >> 9) & 1, pi_v=(f >> 8) & 1, tp=(f >> 7) & 1,
             ta=(f >> 6) & 1, pty=(f >> 1) & 31, seeking=f & 1)
    s.update(n_sync=s["sync_loss"] >> 16, n_loss=s["sync_loss"] & 0xFFFF, as_fill=s["as_fill_under"] >> 16,
             as_under=s["as_fill_under"] & 0xFFFF, as_resync=s["as_resync_run"] >> 16, as_run=s["as_resync_run"] & 1)
    c = s["cfg"]
    t = c >> 16
    s.update(tune_khz=t - 65536 if t >> 15 else t, vol=(c >> 10) & 31, mode=(c >> 8) & 3, deemph=(c >> 6) & 3,
             maxb=c & 7)
    return s


def parse_audio(pl):
    """-> (seq, [(a, b, c, d, (s0, s1, s2, s3), cp)], L array, R array)"""
    assert pl[:3] == b"FMA" and len(pl) == AUDIO_LEN, (pl[:4], len(pl))
    ng, seq = pl[3], struct.unpack(">H", pl[4:6])[0]
    groups = []
    for k in range(ng):
        g = pl[8 + 12 * k:20 + 12 * k]
        a, b, c, d = struct.unpack(">4H", g[:8])
        st = g[8]
        groups.append((a, b, c, d, ((st >> 6) & 3, (st >> 4) & 3, (st >> 2) & 3, st & 3), g[9] & 1))
    fr = np.frombuffer(pl[32:], ">i2").astype(np.int64).reshape(-1, 2)
    return seq, groups, fr[:, 0], fr[:, 1]


def key_bytes(name):
    """PS/2 scan set 2 make + break codes for the receiver's keys"""
    ext = {"left": 0x6B, "right": 0x74, "up": 0x75, "down": 0x72}
    plain = {"m": 0x3A, "d": 0x23, "r": 0x2D, "+": 0x55, "-": 0x4E}
    if name in ext:
        return bytes([0xE0, ext[name], 0xE0, 0xF0, ext[name]])
    return bytes([plain[name], 0xF0, plain[name]])
