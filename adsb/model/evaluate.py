#!/usr/bin/env python3
"""How well the receiver decodes, against dump1090-fa on the same samples (make -C adsb eval).

All traffic is made here by ab_traffic.py (written apart from the receiver: its own CRC, CPR
encoder, pulse shapes, a 1.1 MHz front-end filter, carrier offsets up to +-150 kHz, 8-bit I/Q at
2.4 Msps) and is decoded by the bit-exact model (== the RTL, adsb/dv) and by dump1090-fa
(--ifile --iformat UC8 --raw, its defaults: 1-bit CRC fix) if it is built
(DUMP1090=path or /tmp/ext/dump1090/dump1090; see the guide for the build).
  1. sensitivity: DF17 messages alone, at each SNR (A^2 / 2 sigma^2 per I/Q sample)
  2. overlap: message A, then message B a delay later at +-dB: A and B decoded
  3. false messages: noise plus 3000 Mode A/C fruit a second, nothing real sent
  4. airspace: 60 aircraft out to 200 NM for 30 s: messages, aircraft, position error
  5. a real recording: dump1090's own test file (testfiles/modes1.bin from github.com/antirez/dump1090,
     BSD-3-Clause, Copyright (c) 2012 Salvatore Sanfilippo; fetched, never committed), recorded at
     2 Msps and resampled here to 2.4 Msps (x6/5, polyphase): both decoders get the same resampled
     file, so the comparison is fair, though neither sees the original
Writes results.md and results.png next to this file.
"""
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ab_model as M          # noqa: E402
import ab_traffic as G        # noqa: E402
import ab_eval_lib as L       # noqa: E402

QUICK = bool(os.environ.get("AB_QUICK"))
SNRS = [8, 9, 10, 11, 12, 13, 14, 16, 18, 20]
N_SNR = 300 if QUICK else 800
DELAYS = [0, 10, 20, 40, 60, 80, 100, 120]
RATIOS = [-6, 0, 6]
N_PAIR = 80 if QUICK else 200
NOISE_S = 5 if QUICK else 20
AIR_S = 10 if QUICK else 30


def df17_only(truth):
    return [t for t in truth if t["bits"] is not None and len(t["bits"]) == 112 and not t.get("warm")]


def rate(found, idx):
    return sum(found[i] for i in idx) / max(1, len(idx))


def job_snr(snr):
    air = G.single(snr, n=N_SNR, seed=100 + snr)
    iq = air.iq()
    tr = air.truth
    idx = [i for i, t in enumerate(tr) if not t.get("warm")]
    rx, o = L.ours(iq)
    so = L.score(tr, o)
    out = dict(snr=snr, ours=rate(so["found"], idx), ours_false=so["false"], n=len(idx),
               fix=(rx.eng.n["acc1"], rx.eng.n["acc2"]))
    if L.have_dump1090():
        sd = L.score_seq(tr, L.run_dump1090(iq))
        out.update(d1090=rate(sd["found"], idx), d1090_false=sd["false"])
    return out


def job_pair(args):
    delay, ratio = args
    air = G.pairs(delay, ratio, n=N_PAIR, seed=200 + delay * 7 + ratio)
    iq = air.iq()
    tr = air.truth
    ia = [i for i, t in enumerate(tr) if t["which"] == "A"]
    ib = [i for i, t in enumerate(tr) if t["which"] == "B"]
    rx, o = L.ours(iq)
    so = L.score(tr, o)
    out = dict(delay=delay, ratio=ratio, oA=rate(so["found"], ia), oB=rate(so["found"], ib), ofalse=so["false"])
    if L.have_dump1090():
        sd = L.score_seq(tr, L.run_dump1090(iq))
        out.update(dA=rate(sd["found"], ia), dB=rate(sd["found"], ib), dfalse=sd["false"])
    return out


def job_noise(seed):
    air = G.noise(NOISE_S / 4, seed=300 + seed, fruit_rate=3000)
    iq = air.iq()
    rx, o = L.ours(iq)
    out = dict(seconds=NOISE_S / 4, ours=len(o), cand=rx.eng.n["cand"], tries=rx.eng.n["tries"],
               bad=[(x["hex"], x["corrected"]) for x in o])
    if L.have_dump1090():
        out["d1090"] = len(L.run_dump1090(iq))
    return out


NM_M = 1852.0


def classify_false(bad, truth):
    """unmatched messages -> (DF11 whose only differences from one its aircraft sent are in the
    last 7 parity bits: an interrogator's code may ride there, so a DF11 with residual < 128 from a
    known aircraft is accepted, and its address is still right; address/parity replies DF0/4/5/16/
    20/21, whose check is only "the residual is a known aircraft's address", so made-up bits pass
    when the residual happens to hit one; anything else)"""
    by = {}
    for t in truth:
        by.setdefault(t["icao"], []).append(t["bits"])
    iid = ap = 0
    for b in bad:
        bits = M.bytes_to_bits(bytes.fromhex(b["hex"]), 4 * len(b["hex"]))
        df = M.field(bits, 0, 5)
        if df == 11 and any(len(x) == 56 and x[:49] == bits[:49] for x in by.get(M.field(bits, 8, 24), [])):
            iid += 1
        elif df in M.AP:
            ap += 1
    return iid, ap, len(bad) - iid - ap


def job_air():
    air, acs = G.airspace(AIR_S, n_ac=60, seed=7, ref_snr=38.0)
    lat0, lon0 = 47.45, -122.31
    kx, ky = M.map_scale(lat0, 200)
    cfg = dict(lat0=M.deg2ang(lat0) & 0xFFFFFFFF, lon0=M.deg2ang(lon0) & 0xFFFFFFFF, kx=kx, ky=ky)
    rx = M.Receiver(cfg)
    iqs = []
    prev = None
    for c in air.chunks():
        if prev is not None:
            rx.feed(M.magnitude(prev))
        prev = c
        iqs.append(c)
    rx.feed(M.magnitude(prev), final=True)
    tr = air.truth
    o = [dict(tick=r["tick"], hex=M.bits_to_bytes(r["bits"]).hex()) for r in rx.msgs]
    so = L.score(tr, o)
    snr = np.array([t["snr"] for t in tr])
    found = np.array(so["found"])
    bins = [(-99, 6), (6, 9), (9, 12), (12, 15), (15, 20), (20, 99)]
    out = dict(n=len(tr), ours=found.mean(), ours_false=so["false"], ours_cls=classify_false(so["bad"], tr),
               bins=[(a, b, int(((snr >= a) & (snr < b)).sum()), float(found[(snr >= a) & (snr < b)].mean())
                      if ((snr >= a) & (snr < b)).any() else 0.0) for a, b in bins])
    # aircraft: those that sent something above 12 dB, and how many the table has; the position
    # error against the truth at the time of the position
    now = rx.total >> M.TSH
    byicao = {a["icao"]: a for a in acs}
    heard = {t["icao"] for t in tr if t["snr"] >= 12}
    live = [rx.trk.ac[i] for i in rx.trk.live_list(now)]
    errs = []
    for a in live:
        if not a["has_pos"] or a["icao"] not in byicao:
            continue
        t = a["pt"] * (1 << M.TSH) / M.FS
        tl, tn, _ = byicao[a["icao"]]["state"](byicao[a["icao"]], t)
        la, lo = M.ang2deg(M.s32(a["lat"])), M.ang2deg(M.s32(a["lon"]))
        d = math.hypot((la - tl) * 60 * NM_M, (lo - tn) * 60 * NM_M * math.cos(math.radians(tl)))
        errs.append(d)
    out.update(aircraft=len(acs), heard=len(heard), live=len(live), with_pos=len(errs),
               fake=sum(a["icao"] not in byicao for a in live),
               err_med=float(np.median(errs)) if errs else 0.0, err_max=float(np.max(errs)) if errs else 0.0,
               err95=float(np.percentile(errs, 95)) if errs else 0.0, cprfail=rx.trk.n["cprfail"],
               counts=dict(rx.eng.n), msgs=len(rx.msgs))
    if L.have_dump1090():
        sd = L.score_seq(tr, L.run_dump1090(np.concatenate(iqs)))
        fd = np.array(sd["found"])
        out.update(d1090=fd.mean(), d1090_false=sd["false"], d1090_cls=classify_false(sd["bad"], tr),
                   dbins=[float(fd[(snr >= a) & (snr < b)].mean()) if ((snr >= a) & (snr < b)).any() else 0.0
                          for a, b in bins])
    return out


REC_URL = "https://raw.githubusercontent.com/antirez/dump1090/master/testfiles/modes1.bin"
REC = os.environ.get("AB_REC", "/tmp/ab_rec/modes1.bin")


def job_rec():
    """-> None if the recording can't be had"""
    if not os.path.exists(REC):
        try:
            import urllib.request
            os.makedirs(os.path.dirname(REC), exist_ok=True)
            urllib.request.urlretrieve(REC_URL, REC)
        except Exception:
            return None
    from scipy.signal import resample_poly
    a = np.fromfile(REC, np.uint8).astype(np.float64)
    y = resample_poly((a[0::2] - 127.5) + 1j * (a[1::2] - 127.5), 6, 5)
    iq = np.empty(2 * len(y), np.uint8)
    iq[0::2] = np.clip(np.round(127.5 + y.real), 0, 255)
    iq[1::2] = np.clip(np.round(127.5 + y.imag), 0, 255)
    rx, o = L.ours(iq)
    out = dict(seconds=len(y) / M.FS, ours=len(o), ours_u=len({m["hex"] for m in o}),
               fixed=sum(m["corrected"] != 0 for m in o), counts=dict(rx.eng.n),
               aircraft=len(rx.trk.live_list(rx.total >> M.TSH)))
    if L.have_dump1090():
        d = L.run_dump1090(iq)
        so, sd = {m["hex"] for m in o}, {m["hex"] for m in d}
        out.update(d1090=len(d), d1090_u=len(sd), both=len(so & sd), ours_only=len(so - sd), d_only=len(sd - so),
                   ours_only_fixed=sum(1 for m in o if m["hex"] in so - sd and m["corrected"]))
    return out


def main():
    t0 = time.time()
    have = L.have_dump1090()
    with ProcessPoolExecutor(max(1, min(8, os.cpu_count() or 1))) as ex:
        f_air = ex.submit(job_air)
        f_rec = ex.submit(job_rec)
        f_noise = [ex.submit(job_noise, s) for s in range(4)]
        snr = list(ex.map(job_snr, SNRS))
        pairs = list(ex.map(job_pair, [(d, r) for r in RATIOS for d in DELAYS]))
        noise = [f.result() for f in f_noise]
        air = f_air.result()
        rec = f_rec.result()
    L_ = []
    w = L_.append
    w("# ADS-B receiver: results (model == RTL; generated traffic%s)\n" % (", quick run" if QUICK else ""))
    w("dump1090-fa: %s\n" % ("`%s`, default options (1-bit fix)" % L.DUMP1090 if have else "not built: its columns are empty"))
    w("## 1. Sensitivity: DF17 messages alone (%d per SNR)\n" % N_SNR)
    w("| SNR dB | ours | dump1090 | ours: 1-bit / 2-bit fixes | false |")
    w("|---|---|---|---|---|")
    for r in snr:
        w("| %d | %.1f%% | %s | %d / %d | %d |" % (r["snr"], 100 * r["ours"], "%.1f%%" % (100 * r["d1090"]) if have else "-",
                                               r["fix"][0], r["fix"][1], r["ours_false"]))
    w("\n## 2. Two messages overlapping (%d pairs each; A at 20 dB, B a delay later at 20 + ratio dB)\n" % N_PAIR)
    w("| B vs A | delay us | ours A | ours B | dump1090 A | dump1090 B |")
    w("|---|---|---|---|---|---|")
    for r in pairs:
        w("| %+d dB | %d | %.0f%% | %.0f%% | %s | %s |" % (r["ratio"], r["delay"], 100 * r["oA"], 100 * r["oB"],
                                                      "%.0f%%" % (100 * r["dA"]) if have else "-",
                                                      "%.0f%%" % (100 * r["dB"]) if have else "-"))
    tn = sum(n["seconds"] for n in noise)
    w("\n## 3. False messages: noise + 3000 Mode A/C fruit/s, nothing real (%.0f s)\n" % tn)
    w("ours: %d messages (%.2f/s) from %d candidates and %d tries; dump1090: %s\n" % (
        sum(n["ours"] for n in noise), sum(n["ours"] for n in noise) / tn, sum(n["cand"] for n in noise),
        sum(n["tries"] for n in noise), "%d" % sum(n["d1090"] for n in noise) if have else "-"))
    for n in noise:
        for h, c in n["bad"]:
            w("- false: `%s` (%d bits fixed)" % (h, c))
    w("\n## 4. Airspace: %d aircraft out to 200 NM, %d s, fruit 3000/s, interrogation replies\n" % (air["aircraft"], AIR_S))
    w("messages: ours %.1f%% of %d (%d false), dump1090 %s\n" % (
        100 * air["ours"], air["n"], air["ours_false"],
        "%.1f%% (%d false)" % (100 * air["d1090"], air["d1090_false"]) if have else "-"))
    w("unmatched messages: DF11 from a real aircraft differing only in the last 7 parity bits (an "
      "interrogator's code may ride there; the address is right) / address-parity replies made up from "
      "other bits whose residual hit a known address / other: ours %d / %d / %d%s\n" % (
          air["ours_cls"] + (", dump1090 %d / %d / %d" % air["d1090_cls"] if have else "",)))
    w("| SNR dB | messages | ours | dump1090 |")
    w("|---|---|---|---|")
    for k, (a, b, n, f) in enumerate(air["bins"]):
        w("| %s..%s | %d | %.1f%% | %s |" % (a if a > -99 else "", b if b < 99 else "", n, 100 * f,
                                           "%.1f%%" % (100 * air["dbins"][k]) if have else "-"))
    w("\naircraft heard above 12 dB: %d; in the table at the end: %d (%d not real); with a position: %d" % (
        air["heard"], air["live"], air["fake"], air["with_pos"]))
    w("position error vs truth at the position's time: median %.0f m, 95%% %.0f m, max %.0f m; CPR failures %d" % (
        air["err_med"], air["err95"], air["err_max"], air["cprfail"]))
    w("\n## 5. A real recording: dump1090's testfiles/modes1.bin, resampled 2 -> 2.4 Msps\n")
    if rec is None:
        w("not available (no network): set AB_REC to a copy of modes1.bin\n")
    else:
        w("%.2f s; ours %d messages (%d different, %d with bits fixed), aircraft in the table %d; dump1090 %s\n" % (
            rec["seconds"], rec["ours"], rec["ours_u"], rec["fixed"], rec["aircraft"],
            "%d messages (%d different)" % (rec["d1090"], rec["d1090_u"]) if have else "-"))
        if have:
            w("different messages decoded by both: %d; only ours: %d (%d of them with bits fixed); only dump1090: %d\n" % (
                rec["both"], rec["ours_only"], rec["ours_only_fixed"], rec["d_only"]))
        w("(the file is BSD-3-Clause, Copyright (c) 2012 Salvatore Sanfilippo; fetched from github.com/antirez/dump1090, not committed)\n")
    w("\n(%.0f s)" % (time.time() - t0))
    txt = "\n".join(L_) + "\n"
    open(os.path.join(HERE, "results.md"), "w").write(txt)
    print(txt)
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(11, 4))
        ax[0].plot(SNRS, [100 * r["ours"] for r in snr], "o-", label="this receiver (model == RTL)")
        if have:
            ax[0].plot(SNRS, [100 * r["d1090"] for r in snr], "s--", label="dump1090-fa")
        ax[0].set_xlabel("SNR (dB)")
        ax[0].set_ylabel("DF17 messages decoded (%)")
        ax[0].grid(alpha=0.3)
        ax[0].legend()
        for r0 in RATIOS:
            rr = [p for p in pairs if p["ratio"] == r0]
            ax[1].plot(DELAYS, [100 * p["oB"] for p in rr], "o-", label="ours B, %+d dB" % r0)
            if have:
                ax[1].plot(DELAYS, [100 * p["dB"] for p in rr], "s--", label="dump1090 B, %+d dB" % r0)
        ax[1].set_xlabel("B's delay after A (us)")
        ax[1].set_ylabel("second message decoded (%)")
        ax[1].grid(alpha=0.3)
        ax[1].legend(fontsize=7)
        fig.tight_layout()
        fig.savefig(os.path.join(HERE, "results.png"), dpi=110)
    except ImportError:
        pass


if __name__ == "__main__":
    main()
