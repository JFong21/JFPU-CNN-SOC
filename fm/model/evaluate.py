"""How well the receiver works, against GNU Radio's stereo FM receiver fed the same band bytes.
Writes results.md and results.png here. FM_QUICK=1: shorter runs (a smoke test).

  1  audio SINAD (1 kHz, L = R, 25 % deviation each) and stereo separation (1 kHz in L only) against
     carrier-to-noise in 200 kHz: this receiver (auto blend, forced mono, forced stereo) vs GNU Radio
  2  RDS block error rate against CNR: the bit-exact receiver, and the same RDS decoder fed GNU Radio's
     demodulated multiplex
  3  neighbouring stations: a stereo music station 200 / 400 kHz away, 0..40 dB stronger
  4  multipath: one echo (1..10 us, -6 / -3 dB, static and moving)
  5  the clock mismatch: the ASRC with the stream 0 / +-100 / +-300 ppm off, with arrival jitter
GNU Radio: gr_ref.py under GR_PY (default /usr/bin/python3.12); skipped if it can't import gnuradio.
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fm_model as M      # noqa: E402
import fm_tx as T         # noqa: E402

QUICK = os.environ.get("FM_QUICK") == "1"
GR_PY = os.environ.get("GR_PY", "/usr/bin/python3.12")
TMP = tempfile.mkdtemp(prefix="fm_eval_")


def have_gr():
    try:
        return subprocess.run([GR_PY, "-c", "from gnuradio import analog"], capture_output=True).returncode == 0
    except OSError:
        return False


GR = have_gr()


def tone_pow(x, f, fs=32_000):
    x = np.asarray(x, float)[len(x) // 4:]
    X = np.abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2
    fr = np.fft.rfftfreq(len(x), 1 / fs)
    k = int(np.argmin(np.abs(fr - f)))
    pk = X[k - 4:k + 5].sum()
    rest = X[(fr > 200) & (fr < 15_000)].sum() - pk
    return pk, max(rest, 1e-30)


def sinad(x):
    p, n = tone_pow(x, 1000)
    return 10 * np.log10(p / n)


def sep(L, R):
    return 10 * np.log10(tone_pow(L, 1000)[0] / max(tone_pow(R, 1000)[0], 1e-30))


def gr_run(u, off):
    f = os.path.join(TMP, "b.u8")
    o = os.path.join(TMP, "g.npz")
    u.tofile(f)
    subprocess.run([GR_PY, os.path.join(HERE, "gr_ref.py"), f, str(off), o], check=True, capture_output=True)
    d = np.load(o)
    return d["L"], d["R"], d["mpx"]


def rds_from_mpx(mpx):
    ri, rq = M.rds_mix(mpx)
    zi = M.fir(M.fir(ri, "R8", 8, M.R8_SH), "R2", 2, M.R2_SH)
    zq = M.fir(M.fir(rq, "R8", 8, M.R8_SH), "R2", 2, M.R2_SH)
    rd = M.Rds()
    for a, b in zip(zi.tolist(), zq.tolist()):
        rd.step(a, b)
    return rd


def bler(rd, enc, secs, t0=0.4):
    """1 - (blocks received good and correct) / (blocks sent after t0); and accepted-but-wrong blocks"""
    sent = {k: set() for k in range(4)}
    for g in enc.groups:
        for k in range(4):
            sent[k].add(g[k])
    good = bad_acc = 0
    for (t, d, s), kc in zip(rd.blocks, rd.btime):
        if kc < t0 * 2375:
            continue
        slot = (0, 1, 2, 2, 3)[t]
        if s != 2:
            if d in sent[slot]:
                good += 1
            else:
                bad_acc += 1
    expect = (secs - t0) * T.RDS_RATE / 26
    return max(0.0, 1 - good / expect), bad_acc


def station(audio, off=0, lv=0.0, rds=None, mp=(), stereo=True):
    return T.Station(off, lv, audio, stereo=stereo, rds=rds, multipath=mp)


def tones(n, lonly):
    t = T.tone(n, 1000, 0.5)
    return (t, np.zeros(n)) if lonly else (t, t.copy())


# ---- 1 ---------------------------------------------------------------------------------------------
def sweep_cnr():
    secs = 1.5 if QUICK else 3.0
    n = int(secs * T.FS_MPX) + 64
    rows = []
    for cnr in ((10, 20, 30, 45) if QUICK else (6, 9, 12, 15, 18, 21, 24, 27, 30, 35, 40, 45, 50)):
        r = dict(cnr=cnr)
        _, u, _ = T.band([station(tones(n, False), rds=T.RdsEncoder())], secs, cnr_db=cnr, seed=cnr)
        for mode, nm in ((0, "auto"), (1, "mono"), (2, "stereo")):
            x = M.receive(u, dict(mode=mode))
            r["sinad_" + nm] = sinad(x["L"])
        if GR:
            gl, _, _ = gr_run(u, 0)
            r["sinad_gr"] = sinad(gl)
        _, u, _ = T.band([station(tones(n, True), rds=T.RdsEncoder())], secs, cnr_db=cnr, seed=100 + cnr)
        for mode, nm in ((0, "auto"), (2, "stereo")):
            x = M.receive(u, dict(mode=mode))
            r["sep_" + nm] = sep(x["L"], x["R"])
            if mode == 0:
                r["blend"] = float(np.mean(x["blend"][len(x["blend"]) // 2:]))
                r["pilot_snr_db"] = float(np.median(x["pll"]["snr"][-20000:]) * 3 / 16)
                r["cnr_est_db"] = M.cnr_db16(int(x["qm"][-1]), int(x["qv"][-1])) * 3 / 16
        if GR:
            gl, gr_, _ = gr_run(u, 0)
            r["sep_gr"] = sep(gl, gr_)
        rows.append(r)
        print("cnr", r, flush=True)
    return rows


# ---- 2 ---------------------------------------------------------------------------------------------
def sweep_rds():
    secs = 4.0 if QUICK else 12.0
    n = int(secs * T.FS_MPX) + 64
    rows = []
    for cnr in ((8, 11, 14) if QUICK else (6, 7, 8, 9, 10, 11, 12, 13, 14, 16, 20)):
        enc = T.RdsEncoder(ps="BLER FM ", rt="Block error rate test text for the receiver, sixty-four c", ct=None)
        L, R = T.music(n, cnr)
        _, u, _ = T.band([station((L, R), rds=enc)], secs, cnr_db=cnr, seed=200 + cnr)
        x = M.receive(u)
        b, wrong = bler(x["rds"], enc, secs)
        r = dict(cnr=cnr, bler=b, wrong=wrong, losses=x["rds"].n_loss)
        if GR:
            _, _, gm = gr_run(u, 0)
            mq = np.clip(np.round(gm / M.HZ_PER_LSB), -32768, 32767).astype(np.int64)
            bg, wg = bler(rds_from_mpx(mq), enc, secs)
            r.update(bler_grmpx=bg, wrong_grmpx=wg)
        rows.append(r)
        print("rds", r, flush=True)
    return rows


# ---- 3 ---------------------------------------------------------------------------------------------
def sweep_adjacent():
    secs = 1.5 if QUICK else 3.0
    n = int(secs * T.FS_MPX) + 64
    rows = []
    for off in (200_000, -200_000, 400_000):
        for lv in ((0, 20) if QUICK else (0, 6, 10, 20, 30, 40)):
            Li, Ri = T.music(n, 77)
            st = [station(tones(n, False), rds=T.RdsEncoder(ps="WANTED  ")),
                  station((Li, Ri), off=off, lv=lv, rds=T.RdsEncoder(pi=0x1234, ps="NEIGHBR "))]
            _, u, _ = T.band(st, secs, cnr_db=40, ref=0, seed=lv + 7)
            x = M.receive(u)
            gd = sum(1 for (_, _, s), kc in zip(x["rds"].blocks, x["rds"].btime) if s != 2 and kc >= 0.4 * 2375)
            r = dict(off=off, lv=lv, sinad=sinad(x["L"]), rds_ok=gd / ((secs - 0.4) * T.RDS_RATE / 26),
                     ps=x["dec"].ps_text())
            if GR:
                gl, _, _ = gr_run(u, 0)
                r["sinad_gr"] = sinad(gl)
            rows.append(r)
            print("adj", r, flush=True)
    return rows


# ---- 4 ---------------------------------------------------------------------------------------------
def sweep_multipath():
    secs = 1.5 if QUICK else 4.0
    n = int(secs * T.FS_MPX) + 64
    rows = []
    cases = [(0, 0, 0)] + ([(3, -6, 0)] if QUICK else
                           [(1, -6, 0), (3, -6, 0), (6, -6, 0), (10, -6, 0), (3, -3, 0), (10, -3, 0),
                            (3, -6, 2.0), (10, -6, 2.0), (10, -3, 5.0)])
    for dly, g, fd in cases:
        mp = [(dly, g, 0.7, fd)] if dly else []
        enc = T.RdsEncoder(ps="ECHO FM ")
        _, u, _ = T.band([station(tones(n, True), rds=enc, mp=mp)], secs, cnr_db=40, seed=dly + 31)
        x = M.receive(u)
        b, _ = bler(x["rds"], enc, secs)
        _, u2, _ = T.band([station(tones(n, False), mp=mp)], secs, cnr_db=40, seed=dly + 32)
        x2 = M.receive(u2)
        r = dict(delay_us=dly, echo_db=g, doppler=fd, sep=sep(x["L"], x["R"]), blend=float(np.mean(x["blend"])),
                 sinad=sinad(x2["L"]), bler=b)
        if GR:
            gl, gr_, _ = gr_run(u, 0)
            gl2, _, _ = gr_run(u2, 0)
            r.update(sep_gr=sep(gl, gr_), sinad_gr=sinad(gl2))
        rows.append(r)
        print("mp", r, flush=True)
    return rows


# ---- 5 ---------------------------------------------------------------------------------------------
def sweep_asrc():
    """THD+N the way an audio analyzer's notch sees it (1 kHz +-20 Hz removed, 20 Hz..20 kHz), and
    separately what hides inside the notch: the rate loop's slow wander (rms of the step, ppm) and the
    power within +-20 Hz but outside +-1 Hz (close-in), over the second half of the run"""
    secs = 4.0 if QUICK else 20.0
    rows = []
    t = np.arange(int(secs * 32_000 * 1.01))
    x = np.round(20_000 * np.sin(2 * np.pi * 1000 * t / 32_000)).astype(np.int64)
    for ppm, jit in ((0, 0), (100, 8), (-100, 8), (300, 64), (-300, 64)):
        r_in = 32_000 * (1 + ppm * 1e-6)
        out, steps, fills, a = M.asrc_run(x, r_in, secs=secs, jitter=jit)
        k0 = len(out) // 2
        y = out[k0:].astype(float)
        X = np.abs(np.fft.rfft(y * np.hanning(len(y)))) ** 2
        fr = np.fft.rfftfreq(len(y), 1 / M.FS_OUT)
        f0 = 1000 * (1 + ppm * 1e-6)
        pk = X[np.abs(fr - f0) <= 1].sum()
        notch = X[np.abs(fr - f0) <= 20].sum()
        rest = X[(fr > 20) & (fr < 20_000)].sum() - notch
        sp = steps[k0:] / M.AS_STEP0 - 1
        rows.append(dict(ppm=ppm, jitter=jit, thdn_db=10 * np.log10(rest / pk),
                         close_db=10 * np.log10(max(notch - pk, 1e-30) / pk),
                         wander_ppm=float(sp.std() * 1e6), ratio_err_ppm=float(sp.mean() * 1e6 - ppm),
                         fill_min=int(fills[k0:].min()), fill_max=int(fills[k0:].max()), resync=a.n_resync,
                         under=a.n_under))
        print("asrc", rows[-1], flush=True)
    return rows


def main():
    res = dict(cnr=sweep_cnr(), rds=sweep_rds(), adj=sweep_adjacent(), mp=sweep_multipath(), asrc=sweep_asrc())
    write_md(res)
    plot(res)


def f1(v):
    return "-" if v is None else "%.1f" % v


def write_md(res):
    L = ["# FM receiver: measured (fm/model/evaluate.py)", "",
         "All numbers from the bit-exact model (fm_model.receive == the RTL sample for sample) on bands made by",
         "fm_tx.py, 8-bit I/Q at 2.048 Msps. GNU Radio = gr_ref.py (GNU Radio %s, analog.wfm_rcv_pll behind a"
         % ("3.10" if GR else "(not run)"),
         "frequency-translating channel filter of about the same width). CNR = carrier to noise in 200 kHz.",
         "",
         "How far the GNU Radio numbers go: they are one configuration of GNU Radio's stock blocks, not the best",
         "software receiver. wfm_rcv_pll's separation stops near 35 dB whatever the signal (its 38 kHz path, not",
         "the noise), and gr_ref.py's channel filter (firdes Hamming, 155 taps: about -58 dB at 150 kHz, -64 dB at 200 kHz)",
         "rejects less than the board's CH filter (-76 dB from 128 kHz): the neighbour table mostly measures that",
         "choice. The forced-stereo SINAD column is the like-for-like comparison. No real recording was used.", ""]
    L += ["## 1. Audio and stereo against signal", "",
          "| CNR dB | SINAD auto | mono | stereo | GNU Radio | separation auto | stereo | GNU Radio | blend /16 | pilot SNR dB | CNR est dB |",
          "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in res["cnr"]:
        L.append("| %d | %s | %s | %s | %s | %s | %s | %s | %.1f | %.1f | %.1f |" % (
            r["cnr"], f1(r["sinad_auto"]), f1(r["sinad_mono"]), f1(r["sinad_stereo"]), f1(r.get("sinad_gr")),
            f1(r["sep_auto"]), f1(r["sep_stereo"]), f1(r.get("sep_gr")), r["blend"], r["pilot_snr_db"], r["cnr_est_db"]))
    L += ["", "## 2. RDS block error rate", "",
          "The comparison receiver for RDS was to be redsea (github.com/windytan/redsea); building it in the",
          "container was refused by the session's safety checks, so the comparison here is this RDS decoder",
          "fed GNU Radio's demodulated multiplex instead (it isolates the FM front end, not the RDS decoder).", "",
          "| CNR dB | BLER | accepted but wrong | sync losses | same decoder on GNU Radio's multiplex | wrong |", "|---|---|---|---|---|---|"]
    for r in res["rds"]:
        L.append("| %d | %.3f | %d | %d | %s | %s |" % (r["cnr"], r["bler"], r["wrong"], r["losses"],
                                                     "%.3f" % r["bler_grmpx"] if "bler_grmpx" in r else "-",
                                                     r.get("wrong_grmpx", "-")))
    L += ["", "## 3. A neighbouring station (wanted at 40 dB CNR, 1 kHz mono tone)", "",
          "| offset kHz | neighbour dB stronger | SINAD | GNU Radio | RDS blocks ok | PS shown |", "|---|---|---|---|---|---|"]
    for r in res["adj"]:
        L.append("| %+d | %d | %s | %s | %.0f %% | `%s` |" % (r["off"] // 1000, r["lv"], f1(r["sinad"]), f1(r.get("sinad_gr")),
                                                           100 * min(r["rds_ok"], 1), r["ps"]))
    L += ["", "## 4. Multipath (one echo, 40 dB CNR)", "",
          "| delay us | echo dB | Doppler Hz | SINAD | GNU Radio | separation | GNU Radio | blend /16 | BLER |", "|---|---|---|---|---|---|---|---|---|"]
    for r in res["mp"]:
        L.append("| %d | %d | %.0f | %s | %s | %s | %s | %.1f | %.3f |" % (r["delay_us"], r["echo_db"], r["doppler"], f1(r["sinad"]),
                                                                    f1(r.get("sinad_gr")), f1(r["sep"]), f1(r.get("sep_gr")), r["blend"], r["bler"]))
    L += ["", "## 5. Clock mismatch (ASRC, stream 32 kHz x (1 + ppm) -> jack 48.828 kHz)", "",
          "Second half of a %d s run, 1 kHz tone at -4.3 dBFS, the stream arriving in blocks of 8 samples, each"
          % (4 if QUICK else 20),
          "block late by up to `jitter` samples. THD+N as an analyzer's notch sees it (1 kHz +-20 Hz removed,",
          "20 Hz..20 kHz). Inside the notch: the rate loop's slow wander (rms of the step) and the power within",
          "+-20 Hz but outside +-1 Hz (close-in, below 1 Hz modulation: not audible, but a +-1 Hz window would",
          "count it). starts counts the ASRC (re)starting: 1 is the start after reset only.", "",
          "| stream ppm | jitter (samples) | THD+N dB | close-in dB | wander ppm rms | ratio error ppm | fill min..max | starts | underruns |",
          "|---|---|---|---|---|---|---|---|---|"]
    for r in res["asrc"]:
        L.append("| %+d | %d | %.1f | %.1f | %.1f | %+.1f | %d..%d | %d | %d |" % (
            r["ppm"], r["jitter"], r["thdn_db"], r["close_db"], r["wander_ppm"], r["ratio_err_ppm"],
            r["fill_min"], r["fill_max"], r["resync"], r["under"]))
    open(os.path.join(HERE, "results.md"), "w").write("\n".join(L) + "\n")


def plot(res):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    c = res["cnr"]
    x = [r["cnr"] for r in c]
    for k, lab, st in (("sinad_auto", "this receiver (auto blend)", "-o"), ("sinad_mono", "forced mono", "--"),
                       ("sinad_stereo", "forced stereo", ":"), ("sinad_gr", "GNU Radio", "-s")):
        if k in c[0]:
            ax[0].plot(x, [r[k] for r in c], st, label=lab)
    ax[0].set(xlabel="CNR in 200 kHz (dB)", ylabel="SINAD, 1 kHz (dB)", title="Audio quality")
    ax[0].legend(fontsize=8)
    ax[0].grid(alpha=0.3)
    for k, lab, st in (("sep_auto", "auto blend", "-o"), ("sep_stereo", "forced stereo", ":"), ("sep_gr", "GNU Radio", "-s")):
        if k in c[0]:
            ax[1].plot(x, [r[k] for r in c], st, label=lab)
    ax[1].set(xlabel="CNR in 200 kHz (dB)", ylabel="separation (dB)", title="Stereo separation")
    ax[1].legend(fontsize=8)
    ax[1].grid(alpha=0.3)
    rr = res["rds"]
    ax[2].semilogy([r["cnr"] for r in rr], [max(r["bler"], 1e-3) for r in rr], "-o", label="this receiver")
    if "bler_grmpx" in rr[0]:
        ax[2].semilogy([r["cnr"] for r in rr], [max(r["bler_grmpx"], 1e-3) for r in rr], "-s",
                       label="same decoder, GNU Radio demod")
    ax[2].set(xlabel="CNR in 200 kHz (dB)", ylabel="block error rate", title="RDS")
    ax[2].legend(fontsize=8)
    ax[2].grid(alpha=0.3, which="both")
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "results.png"), dpi=90)


if __name__ == "__main__":
    main()
