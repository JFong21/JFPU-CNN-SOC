#!/usr/bin/env bash
# Size and timing estimate of the galaxy simulator board top without Vivado (study/timing's
# open-source flow; tools from study/timing/setup.sh). Estimates, not sign-off: docs/learn/31.
#   gx/scripts/est.sh [seeds]      -> build/timing/gx/
#   stat_flat.txt  cells (flattened)        paths.txt   depth.py's worst paths by block pair
#   blocks.txt     per-block LUT/FF/DSP/BRAM  pnr_s<N>.log nextpnr-xilinx, if it is installed
# (OSS_EST: one clock, the pin's, stands in for both of the MMCM's.)
set -euo pipefail
SEEDS=${1:-"1"}
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
NEXTPNR=${NEXTPNR:-$TOOLS/nextpnr-xilinx/build/nextpnr-xilinx}; CHIPDB=${CHIPDB:-$TOOLS/xc7a100t.bin}
O=$R/build/timing/gx; mkdir -p "$O"
cd "$R"          # yowasp (WebAssembly) only sees files under the directory it starts in
NET="$(for f in net_pkg rmii_rx rmii_tx net_rx net_engine net_ram net_stack; do printf 'netstack/rtl/%s.sv ' $f; done)"
SRCS="$NET synth/rtl/sy_ps2.sv $(sed 's#^#gx/rtl/#' gx/rtl/gx.f | tr '\n' ' ')"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=10000000 -DSYNTHESIS -DOSS_EST \
  -I gx/rtl $SRCS gx/rtl/gx_udp.sv gx/board/nexys_a7_gx_top.sv --top nexys_a7_gx_top; \
  hierarchy -top nexys_a7_gx_top; write_rtlil -readable $O/gx.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/gx.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_gx_top; \
    tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" nexys_a7_gx_top -n 3000 > "$O/paths_all.txt"
python3 "$T/group.py" "$O/gx.il" 20 < "$O/paths_all.txt" > "$O/paths.txt"
"$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/gx.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_gx_top; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$T/hier.py" "$O/stat_hier.txt" nexys_a7_gx_top 300 4 > "$O/blocks.txt" 2>/dev/null || true
if [ -x "$NEXTPNR" ] && [ -f "$CHIPDB" ]; then
    grep -E "PACKAGE_PIN|create_clock" gx/constraints/nexys_a7_gx.xdc | sed 's/ PULLUP true//' > "$O/pnr.xdc"
    for S in $SEEDS; do
        "$NEXTPNR" --chipdb "$CHIPDB" --xdc "$O/pnr.xdc" --json "$O/net.json" --freq 100 --seed "$S" \
            --report "$O/report_s$S.json" -l "$O/pnr_s$S.log" > /dev/null 2>&1 || echo "nextpnr failed (seed $S)"
        echo "seed $S: $(grep -E 'Max frequency' "$O/pnr_s$S.log" | tail -1 | sed 's/.*: //')"
    done
fi
grep -A40 "Number of cells" "$O/stat_flat.txt" | head -45
head -30 "$O/paths.txt"
