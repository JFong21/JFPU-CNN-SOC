#!/usr/bin/env bash
# Size and timing estimate of the wind tunnel board top without Vivado (study/timing's open-source
# flow; tools from study/timing/setup.sh). Estimates, not sign-off: docs/learn/31.
#   wind/scripts/est.sh [seeds]      -> build/timing/wind/
#   stat_flat.txt  cells (flattened)        paths.txt   depth.py's worst paths by block pair
#   blocks.txt     per-block LUT/FF/DSP/BRAM  pnr_s<N>.log nextpnr-xilinx, if it is installed
set -euo pipefail
SEEDS=${1:-"1"}
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
NEXTPNR=${NEXTPNR:-$TOOLS/nextpnr-xilinx/build/nextpnr-xilinx}; CHIPDB=${CHIPDB:-$TOOLS/xc7a100t.bin}
O=$R/build/timing/wind; mkdir -p "$O"
cd "$R"          # yowasp (WebAssembly) only sees files under the directory it starts in
SRCS="$(sed -e 's#^\.\./\.\./##' -e 's#^\(wt_[a-z_0-9]*\.sv\)#wind/rtl/\1#' wind/rtl/board.f | tr '\n' ' ')"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=10000000 -DSYNTHESIS -DWT_NO_MMCM \
  -I wind/rtl $SRCS wind/board/nexys_a7_wt_top.sv --top nexys_a7_wt_top; \
  hierarchy -top nexys_a7_wt_top; write_rtlil -readable $O/wt.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/wt.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_wt_top; \
    tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" nexys_a7_wt_top -n 3000 > "$O/paths_all.txt"
python3 "$T/group.py" "$O/wt.il" 20 < "$O/paths_all.txt" > "$O/paths.txt"
"$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/wt.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_wt_top; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$T/hier.py" "$O/stat_hier.txt" nexys_a7_wt_top 300 4 > "$O/blocks.txt" 2>/dev/null || true
if [ -x "$NEXTPNR" ] && [ -f "$CHIPDB" ]; then
    grep -E "PACKAGE_PIN|create_clock" wind/constraints/nexys_a7_wt.xdc | sed 's/ PULLUP true//' > "$O/pnr.xdc"
    for S in $SEEDS; do
        "$NEXTPNR" --chipdb "$CHIPDB" --xdc "$O/pnr.xdc" --json "$O/net.json" --freq 100 --seed "$S" \
            --report "$O/report_s$S.json" -l "$O/pnr_s$S.log" > /dev/null 2>&1 || echo "nextpnr failed (seed $S)"
        echo "seed $S: $(grep -E 'Max frequency' "$O/pnr_s$S.log" | tail -1 | sed 's/.*: //')"
    done
fi
grep -E "cells$|LUT|FD|RAMB|DSP|SRL|CARRY" "$O/stat_flat.txt" || true
head -30 "$O/paths.txt"
