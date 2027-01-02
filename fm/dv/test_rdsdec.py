"""fm_rdsdec against fm_model.RdsDecoder, group by group, on encoder groups with random damage: wrong
blocks marked corrected or bad, C' groups, radiotext A/B changes, clock time (FM-02)."""
import os
import random

from fmdv import M, T, build, rtl, run, TB


def groups(n, seed):
    rnd = random.Random(seed)
    enc = T.RdsEncoder(pi=0xC0DE, ps="ABCDEFGH", rt="Hello, this is the radiotext", pty=7,
                       ct=(60000, 7, 5, -3), ct_every=7)
    out = []
    for k in range(n):
        if k % 97 == 50:
            enc.set_rt("Another text %d" % k)
        g = list(enc.next_group()[:4])
        st = [0, 0, 0, 0]
        for j in range(4):
            r = rnd.random()
            if r < 0.15:
                st[j] = 2
                g[j] = rnd.getrandbits(16)
            elif r < 0.30:
                st[j] = 1
                if rnd.random() < 0.5:
                    g[j] ^= 1 << rnd.randrange(16)         # a wrong correction
        cp = int(rnd.random() < 0.1)
        out.append((g[0], g[1], g[2], g[3], st, cp))
    return out


def test_rdsdec_vs_model():
    gg = groups(3000, 93)
    exe = build("fm_rdsdec_tb", rtl("fm_rdsdec.sv") + [os.path.join(TB, "fm_rdsdec_tb.sv")])
    d = os.path.join(os.path.dirname(exe), "..", "rdsdec")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "groups.txt"), "w") as f:
        for a, b, c, dd, st, cp in gg:
            f.write("%04x %04x %04x %04x %02x %x\n" % (a, b, c, dd, (st[0] << 6) | (st[1] << 4) | (st[2] << 2) | st[3], cp))
    run(exe, "rdsdec", [])
    dec = M.RdsDecoder()
    lines = open(os.path.join(d, "dec.txt")).read().split("\n")
    assert len([l for l in lines if l]) == len(gg)
    for k, (g, l) in enumerate(zip(gg, lines)):
        dec.group(g)
        ct = dec.ct or (0, 0, 0, 0)
        want = ([int(dec.pi is not None), dec.pi or 0, dec.pty, dec.tp, dec.ta, int(dec.ct is not None)] +
                list(ct) + list(dec.ps) + list(dec.rt))
        assert [int(x) for x in l.split()] == want, "group %d" % k
