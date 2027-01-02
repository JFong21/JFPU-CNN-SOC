"""An independent speech recognizer for the intelligibility numbers: Whisper tiny.en through
sherpa-onnx (pip install sherpa-onnx; the model from k2-fsa/sherpa-onnx's GitHub release
'asr-models', fetched by fetch_data.sh --asr into tts/data/). Text is compared after normalization."""
import os
import re

import numpy as np

import lexicon as L

MODEL = os.path.join(L.DATA, "sherpa-onnx-whisper-tiny.en", "tiny.en-")
_rec = None


def recognizer():
    global _rec
    if _rec is None:
        import sherpa_onnx
        _rec = sherpa_onnx.OfflineRecognizer.from_whisper(
            encoder=MODEL + "encoder.int8.onnx", decoder=MODEL + "decoder.int8.onnx",
            tokens=MODEL + "tokens.txt", num_threads=4)
    return _rec


def recognize(x, fs):
    """x: int16 samples"""
    r = recognizer()
    s = r.create_stream()
    s.accept_waveform(int(round(fs)), (np.asarray(x, np.float32) / 32768.0))
    r.decode_stream(s)
    return s.result.text


_NUM = {str(k): w for k, w in enumerate("zero one two three four five six seven eight nine ten".split())}


def norm(t):
    t = t.lower().replace("-", " ")
    t = re.sub(r"[^a-z0-9' ]", " ", t)
    return [_NUM.get(w, w) for w in t.split()]


def wer(ref, hyp):
    """word errors (edit distance) and reference words"""
    import lts
    r, h = norm(ref), norm(hyp)
    return lts.edit_distance(r, h), len(r)
