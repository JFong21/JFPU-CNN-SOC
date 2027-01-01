"""PC side of the song recognizer (songid/README.md "Protocol").

    python3 si_host.py library --songs 24 --out lib.npz          fingerprint synthesized songs
    python3 si_host.py library --wav a.wav --wav b.wav --out lib.npz     ... or your own WAV files
    python3 si_host.py load --board 192.168.7.10 --lib lib.npz   load a library into the board
    python3 si_host.py recognize --board IP --lib lib.npz --seed 3 --at 40 --secs 5 [--snr 5]
    python3 si_host.py recognize --board IP --lib lib.npz --wav clip.wav   a clip from a WAV file
    python3 si_host.py demo --board IP --lib lib.npz --clips 20  random clips: board == model, right?
    python3 si_host.py stats --board IP
    python3 si_host.py wav --seed 3 --out song3.wav              a song to play to the microphone (8,138 Hz)
    python3 si_host.py demo --model --lib lib.npz                the demo on the model alone

Every request is answered; a lost 'W', 'S' or 'Q' is sent again after a timeout, and a clip whose
'A' or 'E' gets no answer starts again from its 'S'. A clip is cut at 257 s (MAX_CLIP). The library's songs are
numbered in the order given; WAV files are mixed to mono and resampled to the board's 8138.02 Hz.
A song is laid out over its length (sections, fills), so a WAV for the microphone must be made
with the same --seconds as the library (120 by default).
"""
import argparse
import os
import socket
import sys
import wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import si_model as M   # noqa: E402
import si_music as S   # noqa: E402


# ---- files ------------------------------------------------------------------------------------------
def read_wav(path):
    """-> int16 samples at M.FS (mono, linear resampling)"""
    w = wave.open(path, "rb")
    n, ch, sw, fs = w.getnframes(), w.getnchannels(), w.getsampwidth(), w.getframerate()
    raw = w.readframes(n)
    w.close()
    dt = {1: np.uint8, 2: np.int16, 4: np.int32}[sw]
    x = np.frombuffer(raw, dt).astype(np.float64)
    if sw == 1:
        x = (x - 128) * 256
    elif sw == 4:
        x = x / 65536
    x = x.reshape(-1, ch).mean(axis=1)
    # resample in the frequency domain: everything above the new Nyquist (4,069 Hz) is dropped,
    # not folded back (plain interpolation would alias a 48 kHz file's hi-hats onto the notes)
    n = int(round(len(x) * M.FS / fs))
    X = np.fft.rfft(x)
    k = min(len(X), n // 2 + 1)
    y = np.fft.irfft(X[:k], n) * (n / len(x))
    return np.clip(np.round(y), -32768, 32767).astype(np.int64)


def write_wav(path, x, fs):
    w = wave.open(path, "wb")
    w.setnchannels(1)
    w.setsampwidth(2)
    w.setframerate(int(round(fs)))
    w.writeframes(np.asarray(x, np.int64).astype("<i2").tobytes())
    w.close()


def make_library(seeds=(), wavs=(), seconds=120.0):
    lib = M.Library()
    s = 0
    for seed in seeds:
        lib.add_song(s, S.to_int16(S.song(seed, seconds)), S.title(seed))
        s += 1
    for p in wavs:
        lib.add_song(s, read_wav(p), os.path.splitext(os.path.basename(p))[0][:16])
        s += 1
    return lib.build()


def save_library(lib, path, seeds=(), wavs=()):
    np.savez(path, end=lib.end, words=lib.words, seeds=np.array(list(seeds), np.int64),
             titles=np.array([lib.titles.get(s, "") for s in range(max(lib.titles) + 1)]),
             wavs=np.array(list(wavs)))


def load_library(path):
    """-> a Library with the memories (and the titles, seeds) from a file made by save_library"""
    z = np.load(path)
    lib = M.Library()
    lib.end = z["end"]
    lib.start = np.concatenate([[0], lib.end[:-1]])
    lib.words = z["words"]
    tb = M.keybits() - M.P["HB"]
    lib.e_song = lib.words >> (M.P["TB"] + tb)
    lib.e_t = (lib.words >> tb) & ((1 << M.P["TB"]) - 1)
    lib.e_tag = lib.words & ((1 << tb) - 1)
    lib.titles = {i: str(t) for i, t in enumerate(z["titles"])}
    lib.seeds = [int(v) for v in z["seeds"]]
    return lib


# ---- the board ----------------------------------------------------------------------------------------
MAX_CLIP = 1 << 21     # samples: 8191 frames (257 s), the most si_engine's 13-bit frame count t holds


class Board:
    def __init__(self, ip, port=M.PORT, timeout=2.0, tries=5):
        self.addr = (ip, port)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.settimeout(timeout)
        self.tries = tries
        self.seq = 0

    def request(self, make, timeout=None, tries=None):
        """send make(seq), wait for the answer with that number (sent again on a timeout)"""
        self.seq = (self.seq + 1) & 0xFFFF
        pl = make(self.seq)
        for _ in range(self.tries if tries is None else tries):
            self.s.sendto(pl, self.addr)
            try:
                while True:
                    d, _a = self.s.recvfrom(2048)
                    r = M.parse_reply(d)
                    if r["seq"] == self.seq:
                        return r
            except socket.timeout:
                continue
        raise TimeoutError("no answer from %s:%d" % self.addr)

    def load(self, lib, cfg=None, progress=False):
        w = M.lib_writes(lib)
        cfg = dict(cfg or {})
        cfg.setdefault("nsongs", len(lib.titles))
        w.append((3, 0, M.cfg_words(cfg)))
        for i, (reg, a, words) in enumerate(w):
            r = self.request(lambda q: M.dg_write(q, reg, a, words))
            assert r["kind"] == "K" and r["status"] == 0, r
            if progress and i % 20 == 0:
                print("  %d/%d" % (i, len(w)), flush=True)

    def recognize(self, samples):
        """one clip: 'S', the samples, 'E' -> the result. 'A' and 'E' are never sent twice: an 'A'
        the board took whose answer got lost would put its samples into the clip twice, and a second
        'E' would cut an empty clip and answer for that. After a timeout the whole clip starts again
        with an 'S'. The board counts frames in 13 bits, so a clip is cut to MAX_CLIP samples."""
        samples = np.asarray(samples)[:MAX_CLIP]
        for _ in range(self.tries):
            try:
                r = self.request(M.dg_start)
                assert r["status"] == 0, "the board's source is the microphone (SW15)"
                for c in M.audio_chunks(samples):
                    r = self.request(lambda q: M.dg_audio(q, c), tries=1)
                    assert r["status"] == 0, r
                return self.request(M.dg_end, tries=1)
            except TimeoutError:
                continue
        raise TimeoutError("no answer from %s:%d" % self.addr)

    def stats(self):
        return self.request(M.dg_query)


def clip(seed, at, secs, snr=None, rng=None, seconds=120.0):
    x = S.song(seed, seconds)
    i = int(at * M.FS)
    c = x[i:i + int(secs * M.FS)].astype(np.float64)
    if snr is not None:
        rng = rng or np.random.default_rng()
        c = c + rng.normal(0, np.sqrt(np.mean(c ** 2) / 10 ** (snr / 10)), len(c))
    return S.to_int16(c * 0.5)


def show(r, lib):
    t = lib.titles.get(r["s1"], "?")
    if r["match"]:
        return "MATCH %2d %-16s at %d:%02d  votes %d vs %d" % (r["s1"], t, r["secs"] // 60, r["secs"] % 60, r["c1"], r["c2"])
    return "no match (best %d: %d votes vs %d)" % (r["s1"], r["c1"], r["c2"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["library", "load", "recognize", "demo", "stats", "wav"])
    ap.add_argument("--board")
    ap.add_argument("--model", action="store_true")
    ap.add_argument("--lib", default="lib.npz")
    ap.add_argument("--out")
    ap.add_argument("--songs", type=int, default=0)
    ap.add_argument("--first", type=int, default=1, help="first seed of the synthesized songs")
    ap.add_argument("--wav", action="append", default=[])
    ap.add_argument("--seconds", type=float, default=120.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--at", type=float, default=30.0)
    ap.add_argument("--secs", type=float, default=5.0)
    ap.add_argument("--snr", type=float)
    ap.add_argument("--clips", type=int, default=20)
    a = ap.parse_args()

    if a.cmd == "library":
        seeds = list(range(a.first, a.first + a.songs))
        lib = make_library(seeds, a.wav, a.seconds)
        save_library(lib, a.out or a.lib, seeds, a.wav)
        print("%d songs, %d entries of %d (%.0f%%)" % (len(lib.titles), len(lib.words), M.P["MAXE"],
                                                     100.0 * len(lib.words) / M.P["MAXE"]))
        for s in sorted(lib.titles):
            print("  %2d %-16s %5d entries" % (s, lib.titles[s], lib.per_song[s]))
    elif a.cmd == "wav":
        # at the library's own rate: the synthesizer's output at another rate isn't quite the same
        # sound (its partials above 4 kHz fold differently), and any player plays an 8,138 Hz WAV
        write_wav(a.out or "song%d.wav" % a.seed, S.to_int16(S.song(a.seed, a.seconds)), M.FS)
    elif a.cmd == "stats":
        print(Board(a.board).stats())
    elif a.cmd == "load":
        lib = load_library(a.lib)
        Board(a.board).load(lib, progress=True)
        print("loaded %d songs, %d entries" % (len(lib.titles), len(lib.words)))
    elif a.cmd == "recognize":
        lib = load_library(a.lib)
        x = read_wav(a.wav[0]) if a.wav else clip(a.seed, a.at, a.secs, a.snr)
        x = x[:MAX_CLIP]
        mr = M.recognize(lib, x)
        print("model:", show(mr, lib))
        if a.board:
            r = Board(a.board).recognize(x)
            print("board:", show(r, lib), " (%d clocks, %.0fx real time)" % (
                r["cycles"], (len(x) / M.FS) / (r["cycles"] / 50e6)))
            print("same as the model" if all(r[k] == mr[k] for k in ("match", "s1", "c1", "s2", "c2", "off", "pairs", "hits"))
                  else "DIFFERENT from the model")
    elif a.cmd == "demo":
        lib = load_library(a.lib)
        b = None if a.model else Board(a.board)
        rng = np.random.default_rng(a.seed)
        seeds = lib.seeds
        right = same = 0
        for i in range(a.clips):
            k = int(rng.integers(len(seeds) + 1))
            seed = seeds[k] if k < len(seeds) else 1000 + int(rng.integers(1000))   # some not in the library
            at = float(rng.uniform(0, a.seconds - a.secs))
            x = clip(seed, at, a.secs, a.snr, rng)
            mr = M.recognize(lib, x)
            r = b.recognize(x) if b else mr
            ok = (r["match"] and k < len(seeds) and r["s1"] == k) or (not r["match"] and k == len(seeds))
            right += ok
            eq = all(r[q] == mr[q] for q in ("match", "s1", "c1", "s2", "c2", "off", "pairs", "hits"))
            same += eq
            truth = ("song %d at %.0f s" % (k, at)) if k < len(seeds) else "not in the library"
            print("%2d %-24s %s%s" % (i, truth, show(r, lib), "" if eq else "  (model differs)"))
        print("%d/%d right, %d/%d the same as the model" % (right, a.clips, same, a.clips))


if __name__ == "__main__":
    main()
