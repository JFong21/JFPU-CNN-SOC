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
# --asr: the recognizer for the intelligibility numbers (Whisper tiny.en for sherpa-onnx, ~120 MB)
if [ "${1:-}" = "--asr" ] && [ ! -d sherpa-onnx-whisper-tiny.en ]; then
    curl -sSL -o st.tar.bz2 \
        https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/sherpa-onnx-whisper-tiny.en.tar.bz2
    tar xjf st.tar.bz2 && rm st.tar.bz2
fi
