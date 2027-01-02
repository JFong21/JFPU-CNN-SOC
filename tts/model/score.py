"""Smooth listening scores for tuning (tune.py): how surprised a speech recognizer is by the right
words, given our audio. Teacher-forced cross-entropy (mean negative log-probability per reference
token, end token included) of

  Whisper tiny.en   the float ONNX export in sherpa-onnx's model folder (GPT-2 byte BPE via tiktoken)
  Moonshine tiny    the int8 ONNX export (its pieces, a shortest-split tokenizer)

Word error rate moves in whole words and is noisy; this moves a little with every small improvement,
so a coordinate search can follow it. Lower is better; eSpeak NG scores about 0.93 + 0.92.
Needs: pip install onnxruntime tiktoken librosa scipy.
"""
import base64
import os

import numpy as np

import lexicon as L

THREADS = int(os.environ.get("ORT_THREADS", 4))
_w = _m = None


def _resample16(x, fs):
    import scipy.signal as ss
    x = np.asarray(x, np.float64) / 32768.0
    if abs(fs - 16000) > 1:
        x = ss.resample(x, int(round(len(x) * 16000 / fs)))
    return x


class _Whisper:
    def __init__(self):
        import librosa
        import onnxruntime as ort
        import tiktoken
        d = os.path.join(L.DATA, "sherpa-onnx-whisper-tiny.en", "tiny.en-")
        ranks = {}
        for line in open(d + "tokens.txt"):
            t, i = line.split()
            if int(i) < 50256:
                ranks[base64.b64decode(t)] = int(i)
        self.enc = tiktoken.Encoding(
            "whisper-gpt2", mergeable_ranks=ranks, special_tokens={},
            pat_str=r"""'s|'t|'re|'ve|'m|'ll|'d| ?\p{L}+| ?\p{N}+| ?[^\s\p{L}\p{N}]+|\s+(?!\S)|\s+""")
        so = ort.SessionOptions()
        so.intra_op_num_threads = THREADS
        self.E = ort.InferenceSession(d + "encoder.onnx", so)
        self.D = ort.InferenceSession(d + "decoder.onnx", so)
        self.mel = librosa.filters.mel(sr=16000, n_fft=400, n_mels=80)
        self.librosa = librosa

    def logmel(self, x, fs):
        x = _resample16(x, fs)
        x = np.concatenate([x, np.zeros(max(0, 480000 - len(x)))])[:480000]
        st = self.librosa.stft(x.astype(np.float32), n_fft=400, hop_length=160, window="hann", center=True)
        m = np.log10(np.maximum(self.mel @ (np.abs(st[:, :-1]) ** 2), 1e-10))
        m = np.maximum(m, m.max() - 8.0)
        return ((m + 4.0) / 4.0).astype(np.float32)

    def ce(self, x, fs, text):
        ck, cv = self.E.run(None, {"mel": self.logmel(x, fs)[None]})
        toks = self.enc.encode(" " + text.strip())
        sot = [50257, 50362]                  # start of transcript, no timestamps (tiny.en)
        z = np.zeros((4, 1, 448, 384), np.float32)
        lg = self.D.run(None, {"tokens": np.array([sot + toks], np.int64), "in_n_layer_self_k_cache": z,
                               "in_n_layer_self_v_cache": z, "n_layer_cross_k": ck, "n_layer_cross_v": cv,
                               "offset": np.array([0], np.int64)})[0][0][len(sot) - 1:]
        return _nll(lg, toks + [50256])


class _Moonshine:
    def __init__(self):
        import onnxruntime as ort
        d = os.path.join(L.DATA, "sherpa-onnx-moonshine-tiny-en-int8") + "/"
        so = ort.SessionOptions()
        so.intra_op_num_threads = THREADS
        self.P = ort.InferenceSession(d + "preprocess.onnx", so)
        self.E = ort.InferenceSession(d + "encode.int8.onnx", so)
        self.D = ort.InferenceSession(d + "uncached_decode.int8.onnx", so)
        self.voc = {}
        for line in open(d + "tokens.txt", encoding="utf-8"):
            p = line.rstrip("\n").split("\t")
            if len(p) == 2:
                self.voc[p[0]] = int(p[1])
        self.maxl = max(len(k) for k in self.voc)

    def encode(self, text):
        s = "\u2581" + text.strip().replace(" ", "\u2581")
        best = [None] * (len(s) + 1)
        best[0] = []
        for i in range(len(s)):
            if best[i] is None:
                continue
            for j in range(i + 1, min(len(s), i + self.maxl) + 1):
                t = self.voc.get(s[i:j])
                if t is not None and (best[j] is None or len(best[j]) > len(best[i]) + 1):
                    best[j] = best[i] + [t]
        return best[len(s)]

    def ce(self, x, fs, text):
        a = _resample16(x, fs).astype(np.float32)[None]
        f = self.P.run(None, {"args_0": a})[0]
        e = self.E.run(None, {"args_0": f, "args_1": np.array([f.shape[1]], np.int32)})[0]
        toks = self.encode(text)
        lg = self.D.run(None, {"args_0": np.array([[1] + toks], np.int32), "args_1": e,
                               "args_2": np.array([e.shape[1]], np.int32)})[0][0]
        return _nll(lg, toks + [2])


def _nll(lg, tgt):
    m = lg.max(1, keepdims=True)
    lp = lg - m - np.log(np.exp(lg - m).sum(1, keepdims=True))
    return -float(np.mean([lp[k, t] for k, t in enumerate(tgt)]))


def whisper_ce(x, fs, text):
    global _w
    _w = _w or _Whisper()
    return _w.ce(x, fs, text)


def moonshine_ce(x, fs, text):
    global _m
    _m = _m or _Moonshine()
    return _m.ce(x, fs, text)


def score(x, fs, text):
    """the tuning objective: Whisper + Moonshine cross-entropy"""
    return whisper_ce(x, fs, text) + moonshine_ce(x, fs, text)
