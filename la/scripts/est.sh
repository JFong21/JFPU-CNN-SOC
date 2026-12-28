#!/usr/bin/env bash
# Size and logic depth of the logic analyzer on its own (study/timing's open-source flow, tools
# from study/timing/setup.sh). Estimates, not sign-off: docs/learn/31.
#   la/scripts/est.sh [W] [AW] [TSW]     (default 64 12 16, the console build) -> build/timing/la_W<W>_AW<AW>/
#   stat.txt   cells        paths.txt  depth.py's worst register-to-register paths (either clock)
set -euo pipefail
W=${1:-64}; AW=${2:-12}; TSW=${3:-16}
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/la_W${W}_AW${AW}; mkdir -p "$O"
cd "$R"
SRCS=$(sed 's#^#la/rtl/#' la/rtl/la.f | tr '\n' ' ')
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare -DSYNTHESIS $SRCS --top la \
  -G W=$W -G AW=$AW -G TSW=$TSW; hierarchy -top la; write_rtlil -readable $O/la.il"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/la.il; synth_xilinx -flatten -abc9 -arch xc7 -top la; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" la -n 20 > "$O/paths.txt"
grep -E "LUT[1-6]$|FD[CPRS]E|RAMB|CARRY4|MUXF|RAM[0-9]" "$O/stat.txt"
head -8 "$O/paths.txt"
