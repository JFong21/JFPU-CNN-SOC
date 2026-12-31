#!/usr/bin/env bash
# Fetches the stereo benchmarks into stereo/data/ (not committed: see stereo/.gitignore).
#   Middlebury 2001 + 2003 stereo pictures with ground truth (D. Scharstein and R. Szeliski),
#   as kept in OpenCV's test data on GitHub (opencv/opencv_extra). Middlebury asks that papers
#   using them cite the dataset papers; they are not ours to redistribute, so only fetched.
#   KITTI 2015 stereo (M. Menze and A. Geiger, CC BY-NC-SA 3.0), the official 1.7 GB download;
#   only the training pairs (frame 10) and their disparity ground truth are unpacked (~390 MB).
#   ./fetch.sh            both        ./fetch.sh mb      Middlebury only (~3 MB)
set -euo pipefail
cd "$(dirname "$0")"
BASE=https://raw.githubusercontent.com/opencv/opencv_extra/4.x/testdata/cv/stereomatching/datasets
for s in tsukuba venus teddy cones sawtooth poster bull barn2; do
    mkdir -p "mb/$s"
    for f in im2.png im6.png disp2.png; do
        [ -s "mb/$s/$f" ] || curl -sSfL -o "mb/$s/$f" "$BASE/$s/$f"
    done
done
echo "Middlebury: $(ls mb | wc -l) sets"
[ "${1:-all}" = mb ] && exit 0
if [ ! -d kitti/training/disp_occ_0 ]; then
    mkdir -p kitti
    [ -s kitti/data_scene_flow.zip ] || curl -sSfL -o kitti/data_scene_flow.zip \
        https://s3.eu-central-1.amazonaws.com/avg-kitti/data_scene_flow.zip
    (cd kitti && unzip -q -o data_scene_flow.zip 'training/image_2/*_10.png' 'training/image_3/*_10.png' \
        'training/disp_noc_0/*' 'training/disp_occ_0/*' && rm data_scene_flow.zip)
fi
echo "KITTI: $(ls kitti/training/disp_occ_0 | wc -l) pairs"
