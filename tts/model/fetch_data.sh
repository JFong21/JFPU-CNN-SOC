#!/usr/bin/env bash
# Fetches the data the model's tools need into tts/data/ (not committed):
#   cmudict.dict   the CMU Pronouncing Dictionary (BSD-style licence, see tts/LICENSE-cmudict)
#   gutenberg/     NLTK's Project Gutenberg selection (public-domain books): word counts + test text
set -euo pipefail
D=$(cd "$(dirname "$0")/.." && pwd)/data; mkdir -p "$D"; cd "$D"
[ -f cmudict.dict ] || curl -sSLO https://raw.githubusercontent.com/cmusphinx/cmudict/master/cmudict.dict
[ -d gutenberg ] || { curl -sSL -o gutenberg.zip \
    https://raw.githubusercontent.com/nltk/nltk_data/gh-pages/packages/corpora/gutenberg.zip && unzip -q gutenberg.zip; }
echo "data in $D"
# --asr: the recognizers for the intelligibility numbers (sherpa-onnx models: Whisper tiny.en ~120 MB,
# Moonshine tiny ~110 MB, Parakeet TDT 0.6B v2 ~480 MB)
if [ "${1:-}" = "--asr" ]; then
    for m in sherpa-onnx-whisper-tiny.en sherpa-onnx-moonshine-tiny-en-int8 sherpa-onnx-nemo-parakeet-tdt-0.6b-v2-int8; do
        [ -d "$m" ] || curl -sSL https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/$m.tar.bz2 | tar xj
    done
fi
