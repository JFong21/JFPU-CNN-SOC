#!/usr/bin/env bash
# Size and timing estimate of the console's board top without Vivado (study/timing's
# open-source flow; tools from study/timing/setup.sh). Estimates, not sign-off: docs/learn/31.
#   gb/scripts/est.sh [seeds]      -> build/timing/gb/
#   LA=1 gb/scripts/est.sh         with the logic analyzer (la/, docs/learn/60) -> build/timing/gb_la/
#   stat_flat.txt  cells (flattened)        paths.txt   depth.py's worst paths by block pair
#   blocks.txt     per-block LUT/FF/DSP/BRAM  pnr_s<N>.log nextpnr-xilinx (its "Max frequency")
set -euo pipefail
SEEDS=${1:-"1 2 3"}
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
NEXTPNR=${NEXTPNR:-$TOOLS/nextpnr-xilinx/build/nextpnr-xilinx}; CHIPDB=${CHIPDB:-$TOOLS/xc7a100t.bin}
LA=${LA:-0}
if [ "$LA" = 1 ]; then O=$R/build/timing/gb_la; else O=$R/build/timing/gb; fi; mkdir -p "$O"
cd "$R"          # yowasp (WebAssembly) only sees files under the directory it starts in
SRCS="$(sed 's#^#gb/rtl/#' gb/rtl/gb.f | tr '\n' ' ') $(sed -e 's#^\.\./\.\./##' -e 's#^\([a-z_]*\.sv\)#gb/rtl/\1#' gb/rtl/gb_board.f | tr '\n' ' ')"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=1000000 -DSYNTHESIS \
  -I gb/rtl -I synth/rtl $SRCS gb/board/nexys_a7_gb_top.sv --top nexys_a7_gb_top \
  -G ROM_INIT=\"$M/demo/catcher.hex\" -G LA=$LA; hierarchy -top nexys_a7_gb_top; write_rtlil -readable $O/gb.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/gb.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_gb_top; \
    tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" nexys_a7_gb_top -n 3000 > "$O/paths_all.txt"
python3 "$T/group.py" "$O/gb.il" 20 < "$O/paths_all.txt" > "$O/paths.txt"
"$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/gb.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_gb_top; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$T/hier.py" "$O/stat_hier.txt" nexys_a7_gb_top 300 4 > "$O/blocks.txt" 2>/dev/null || true
# nextpnr-xilinx reads pins and the clock from the XDC; it ignores the false paths and PULLUP
grep -E "PACKAGE_PIN|create_clock" gb/constraints/nexys_a7_gb.xdc | sed 's/ PULLUP true//' > "$O/pnr.xdc"
for S in $SEEDS; do
    "$NEXTPNR" --chipdb "$CHIPDB" --xdc "$O/pnr.xdc" --json "$O/net.json" --freq 100 --seed "$S" \
        --report "$O/report_s$S.json" -l "$O/pnr_s$S.log" > /dev/null 2>&1 || echo "nextpnr failed (seed $S)"
    echo "seed $S: $(grep -E 'Max frequency' "$O/pnr_s$S.log" | tail -1 | sed 's/.*: //')"
done
grep -A40 "Number of cells" "$O/stat_flat.txt" | head -45
head -30 "$O/paths.txt"
