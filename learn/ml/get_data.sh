#!/bin/sh
# The handwriting the learning build is evaluated on (guide 50), into learn/ml/data/:
#   MNIST (LeCun, Cortes, Burges): the training set (the 30 rehearsal images come from it) and the
#     10,000 test images (does the chip forget the original digits?), from PyTorch's mirror
#   QMNIST (Yadav & Bottou 2019, github.com/facebookresearch/qmnist, BSD): the 60,000 test images
#     with each one's NIST writer number. The 50,000 that MNIST left out are by writers MNIST's
#     training set never saw, about 100 digits each: one person's handwriting to adapt to
set -e
cd "$(dirname "$0")"
mkdir -p data
get() { [ -s "data/$2" ] || curl -sSfL -o "data/$2" "$1/$2"; }
M=https://ossci-datasets.s3.amazonaws.com/mnist
Q=https://raw.githubusercontent.com/facebookresearch/qmnist/master
get $M train-images-idx3-ubyte.gz
get $M train-labels-idx1-ubyte.gz
get $M t10k-images-idx3-ubyte.gz
get $M t10k-labels-idx1-ubyte.gz
get $Q qmnist-test-images-idx3-ubyte.gz
get $Q qmnist-test-labels-idx2-int.gz
cd data && sha256sum -c - <<SUM
440fcabf73cc546fa21475e81ea370265605f56be210a4024d2ca8f203523609  train-images-idx3-ubyte.gz
3552534a0a558bbed6aed32b30c495cca23d567ec52cac8be1a0730e8010255c  train-labels-idx1-ubyte.gz
8d422c7b0a1c1c79245a5bcf07fe86e33eeafee792b84584aec276f5a2dbc4e6  t10k-images-idx3-ubyte.gz
f7ae60f92e00ec6debd23a6088c31dbd2371eca3ffa0defaefb259924204aec6  t10k-labels-idx1-ubyte.gz
43fc22bf7498b8fc98de98369d72f752d0deabc280a43a7bcc364ab19e57b375  qmnist-test-images-idx3-ubyte.gz
9fbcbe594c3766fdf4f0b15c5165dc0d1e57ac604e01422608bb72c906030d06  qmnist-test-labels-idx2-int.gz
SUM
