"""Independent speech recognizers for the intelligibility numbers, all through sherpa-onnx (pip install
sherpa-onnx; models from k2-fsa/sherpa-onnx's GitHub release 'asr-models', fetched by
fetch_data.sh --asr into tts/data/). Text is compared after normalization.

  whisper    Whisper tiny.en (OpenAI, MIT), int8: small and harsh on synthetic speech
  moonshine  Moonshine tiny (Useful Sensors, MIT), int8: another small model, another architecture
  parakeet   Parakeet TDT 0.6B v2 (NVIDIA, CC-BY-4.0), int8: a large transducer, closer to a patient
             human listener

The intelligibility tuning (model/tune.py) scored the voice with Whisper and Moonshine only; Parakeet
never took part in it, so its numbers are the cleanest check that the voice improved rather than
learned one recognizer's quirks.
"""
import os
import re

import numpy as np

import lexicon as L

MODELS = {
    "whisper": "sherpa-onnx-whisper-tiny.en",
    "moonshine": "sherpa-onnx-moonshine-tiny-en-int8",
    "parakeet": "sherpa-onnx-nemo-parakeet-tdt-0.6b-v2-int8",
}
NAMES = {"whisper": "Whisper tiny.en", "moonshine": "Moonshine tiny", "parakeet": "Parakeet TDT 0.6B"}
_rec = {}


def recognizer(name="whisper"):
    if name not in _rec:
        import sherpa_onnx as so
        d = os.path.join(L.DATA, MODELS[name]) + "/"
        if name == "whisper":
            m = d + "tiny.en-"
            r = so.OfflineRecognizer.from_whisper(
                encoder=m + "encoder.int8.onnx", decoder=m + "decoder.int8.onnx",
                tokens=m + "tokens.txt", num_threads=4)
        elif name == "moonshine":
            r = so.OfflineRecognizer.from_moonshine(
                preprocessor=d + "preprocess.onnx", encoder=d + "encode.int8.onnx",
                uncached_decoder=d + "uncached_decode.int8.onnx", cached_decoder=d + "cached_decode.int8.onnx",
                tokens=d + "tokens.txt", num_threads=4)
        else:
            r = so.OfflineRecognizer.from_transducer(
                encoder=d + "encoder.int8.onnx", decoder=d + "decoder.int8.onnx", joiner=d + "joiner.int8.onnx",
                tokens=d + "tokens.txt", model_type="nemo_transducer", num_threads=4)
        _rec[name] = r
    return _rec[name]


def recognize(x, fs, name="whisper"):
    """x: int16 samples"""
    r = recognizer(name)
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
