#!/bin/sh
# Tiny Shakespeare (40,000 lines of Shakespeare's plays, public domain), as published in
# github.com/karpathy/char-rnn (MIT). 1,115,394 bytes.
set -e
cd "$(dirname "$0")"
mkdir -p build
[ -s build/input.txt ] || curl -sSfL -o build/input.txt \
    https://raw.githubusercontent.com/karpathy/char-rnn/master/data/tinyshakespeare/input.txt
echo "86c4e6aa9db7c042ec79f339dcb96d42b0075e16b8fc2e86bf0ca57e2dc565ed  build/input.txt" | sha256sum -c -
