#!/bin/sh
# Downloads the training and test pictures into sr/ml/data/ (not kept in git, ~700 MB of zips).
#   training: T91 (Yang et al. 2010) + BSD200 (the Berkeley segmentation set's 200 training
#             pictures), from the DCSCN repository's data folder
#   test:     Set5, Set14, BSD100, Urban100 x2 (HR + the MATLAB-bicubic LR that the super-
#             resolution papers use), from the SelfExSR repository's data folder
# The two sets don't overlap: BSD100 is the Berkeley set's test split, BSD200 its training split
# (sr/ml/srdata.py checks the file names).
set -e
cd "$(dirname "$0")"
mkdir -p data && cd data
if [ ! -d train ]; then
    curl -sL -o d.zip https://codeload.github.com/jiny2001/dcscn-super-resolution/zip/refs/heads/master
    unzip -q d.zip 'dcscn-super-resolution-master/data/yang91/*' 'dcscn-super-resolution-master/data/bsd200/*'
    mkdir -p train
    mv dcscn-super-resolution-master/data/yang91 train/t91
    mv dcscn-super-resolution-master/data/bsd200 train/bsd200
    rm -rf d.zip dcscn-super-resolution-master
fi
if [ ! -d test ]; then
    curl -sL -o s.zip https://codeload.github.com/jbhuang0604/SelfExSR/zip/refs/heads/master
    unzip -q s.zip 'SelfExSR-master/data/Set5/image_SRF_2/*' 'SelfExSR-master/data/Set14/image_SRF_2/*' \
        'SelfExSR-master/data/BSD100/image_SRF_2/*' 'SelfExSR-master/data/Urban100/image_SRF_2/*'
    mkdir -p test
    for s in Set5 Set14 BSD100 Urban100; do mv SelfExSR-master/data/$s/image_SRF_2 test/$s; done
    rm -rf s.zip SelfExSR-master
fi
