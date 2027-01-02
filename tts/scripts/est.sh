#!/usr/bin/env bash
# Size and timing estimate of the talking keyboard's board top without Vivado (study/timing's
# open-source flow; tools from study/timing/setup.sh). Estimates, not sign-off: docs/learn/31.
#   tts/scripts/est.sh [seeds]     -> build/timing/tts/
#   stat_flat.txt  cells (flattened)        paths.txt   depth.py's worst paths by block pair
#   blocks.txt     per-block LUT/FF/DSP/BRAM  pnr_s<N>.log nextpnr-xilinx, if it is installed
set -euo pipefail
SEEDS=${1:-"1"}
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
NEXTPNR=${NEXTPNR:-$TOOLS/nextpnr-xilinx/build/nextpnr-xilinx}; CHIPDB=${CHIPDB:-$TOOLS/xc7a100t.bin}
O=$R/build/timing/tts; mkdir -p "$O"
cd "$R"          # yowasp (WebAssembly) only sees files under the directory it starts in
# $readmemh paths: the ROM images are read relative to the directory Yosys runs in
for f in tts/mem/*.hex; do cp "$R/$f" "$R/$(basename "$f")"; done   # (yowasp cannot follow links)
trap 'for f in tts/mem/*.hex; do rm -f "$R/$(basename "$f")"; done' EXIT
SRCS="synth/rtl/sy_pkg.sv $(sed 's#^#tts/rtl/#' tts/rtl/tt.f | tr '\n' ' ')synth/rtl/sy_ps2.sv synth/rtl/sy_out.sv"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=10000000 -DSYNTHESIS -DOSS_EST \
  -I tts/rtl -I synth/rtl $SRCS tts/board/nexys_a7_tts_top.sv --top nexys_a7_tts_top; \
  hierarchy -top nexys_a7_tts_top; write_rtlil -readable $O/tts.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/tts.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_tts_top; \
    tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" nexys_a7_tts_top -n 3000 > "$O/paths_all.txt"
python3 "$T/group.py" "$O/tts.il" 20 < "$O/paths_all.txt" > "$O/paths.txt"
"$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/tts.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_tts_top; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$T/hier.py" "$O/stat_hier.txt" nexys_a7_tts_top 300 4 > "$O/blocks.txt" 2>/dev/null || true
if [ -x "$NEXTPNR" ] && [ -f "$CHIPDB" ]; then
    grep -E "PACKAGE_PIN|create_clock" tts/constraints/nexys_a7_tts.xdc | sed 's/ PULLUP true//' > "$O/pnr.xdc"
    for S in $SEEDS; do
        "$NEXTPNR" --chipdb "$CHIPDB" --xdc "$O/pnr.xdc" --json "$O/net.json" --freq 100 --seed "$S" \
            --report "$O/report_s$S.json" -l "$O/pnr_s$S.log" > /dev/null 2>&1 || echo "nextpnr failed (seed $S)"
        echo "seed $S: $(grep -E 'Max frequency' "$O/pnr_s$S.log" | tail -1 | sed 's/.*: //')"
    done
fi
grep -A40 "Number of cells" "$O/stat_flat.txt" | head -45
head -30 "$O/paths.txt"
