"""What the RDS part of the screen would show wrong on a weak station (the bit-exact model): the
decoder is stepped group by group and, after each group, PI, PTY, PS, radiotext and clock time are
compared with what the station sends. Counts are groups during which something wrong was shown.
    python3 rds_screen.py [seconds per run] [CNRs, comma separated] [runs per CNR]
(default 30 s, 10..14 dB, 4 runs: ~15 min). The station sends no clock time, so any is wrong."""
import sys

import fm_model as M
import fm_tx as T

PS = "BLER FM "
RT = "Block error rate test text for the receiver, sixty-four c"


def run(secs, cnr, seed):
    enc = T.RdsEncoder(ps=PS, rt=RT, ct=None)
    n = int(secs * T.FS_MPX) + 64
    L, R = T.music(n, cnr + 37 * seed)
    _, u, _ = T.band([T.Station(0, 0.0, (L, R), stereo=True, rds=enc)], secs, cnr_db=cnr, seed=900 + 10 * cnr + seed)
    x = M.receive(u)
    ps, rt = T.rds_text(PS, 8), T.rds_text(RT, 64)
    c = dict(groups=0, pi=0, pty=0, ps=0, rt=0, rt_clear=0, ct=0)
    d = M.RdsDecoder()
    for g in x["rds"].groups:
        was = bytes(d.rt)
        d.group(g)
        c["groups"] += 1
        c["pi"] += d.pi is not None and d.pi != enc.pi
        c["pty"] += d.pty not in (0, enc.pty) or (d.pty == 0 and d.tp)
        c["ps"] += any(ch != 32 and ch != ps[i] for i, ch in enumerate(d.ps))
        c["rt"] += any(ch != 32 and ch != rt[i] for i, ch in enumerate(d.rt))
        c["rt_clear"] += bytes(d.rt) == b" " * 64 and was != b" " * 64
        c["ct"] += d.ct is not None
    return c


if __name__ == "__main__":
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    cnrs = [int(v) for v in sys.argv[2].split(",")] if len(sys.argv) > 2 else [10, 11, 12, 13, 14]
    runs = int(sys.argv[3]) if len(sys.argv) > 3 else 4
    print("| CNR dB | groups | wrong PI | wrong PTY/TP | wrong PS char | wrong RT char | RT cleared | clock time (none sent) |")
    print("|---|---|---|---|---|---|---|---|")
    for cnr in cnrs:
        t = None
        for k in range(runs):
            c = run(secs, cnr, k)
            t = c if t is None else {q: t[q] + c[q] for q in t}
        print("| %d | %d | %d | %d | %d | %d | %d | %d |" % (cnr, t["groups"], t["pi"], t["pty"], t["ps"], t["rt"],
                                                          t["rt_clear"], t["ct"]), flush=True)
