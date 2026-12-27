#!/usr/bin/env bash
# Size and timing estimate of the synthesizer's board top without Vivado (study/timing's
# open-source flow; tools from study/timing/setup.sh). Estimates, not sign-off: docs/learn/31.
#   synth/scripts/est.sh [seeds]      -> build/timing/synth/
#   stat_flat.txt  cells (flattened)        paths.txt   depth.py's worst paths by block pair
#   blocks.txt     per-block LUT/FF/DSP/BRAM  pnr_s<N>.log nextpnr-xilinx (its "Max frequency")
set -euo pipefail
SEEDS=${1:-"1 2 3"}
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
NEXTPNR=${NEXTPNR:-$TOOLS/nextpnr-xilinx/build/nextpnr-xilinx}; CHIPDB=${CHIPDB:-$TOOLS/xc7a100t.bin}
O=$R/build/timing/synth; mkdir -p "$O"
cd "$R"          # yowasp (WebAssembly) only sees files under the directory it starts in
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=1000000 -DSYNTHESIS \
  -I synth/rtl -I spectro/rtl \
  $(sed -e 's#^\.\./##' -e 's#^rtl/#synth/rtl/#' synth/rtl/sy.f | tr '\n' ' ') synth/board/nexys_a7_synth_top.sv \
  --top nexys_a7_synth_top \
  -G NOTE_INIT=\"$M/mem/sy_note.hex\" -G SINE_INIT=\"$M/mem/sy_sine.hex\" -G SCAN_INIT=\"$M/mem/sy_scan.hex\" \
  -G KOFS_INIT=\"$M/mem/sy_kofs.hex\" -G HANN_INIT=\"$R/spectro/mem/sp_hann.hex\" \
  -G TW_INIT=\"$R/spectro/mem/sp_twiddle.hex\" -G CMAP_INIT=\"$R/spectro/mem/sp_cmap.hex\"; \
  hierarchy -top nexys_a7_synth_top; write_rtlil -readable $O/synth.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/synth.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_synth_top; \
    tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" nexys_a7_synth_top -n 3000 > "$O/paths_all.txt"
python3 "$T/group.py" "$O/synth.il" 20 < "$O/paths_all.txt" > "$O/paths.txt"
"$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/synth.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_synth_top; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$T/hier.py" "$O/stat_hier.txt" nexys_a7_synth_top 300 4 > "$O/blocks.txt" 2>/dev/null || true
# nextpnr-xilinx can't legalize the spectrogram's cascaded column RAM ("BRAM cascade ... cannot
# build"), so it places and routes the same top with SPEC=0 (no spectrogram; the synth itself
# unchanged). It reads pins and the clock from the XDC and ignores the false paths and PULLUP.
yowasp-yosys -q -l "$O/read_nospec.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=1000000 -DSYNTHESIS \
  -I synth/rtl -I spectro/rtl \
  $(sed -e 's#^\.\./##' -e 's#^rtl/#synth/rtl/#' synth/rtl/sy.f | tr '\n' ' ') synth/board/nexys_a7_synth_top.sv \
  --top nexys_a7_synth_top -G SPEC=0 \
  -G NOTE_INIT=\"$M/mem/sy_note.hex\" -G SINE_INIT=\"$M/mem/sy_sine.hex\" -G SCAN_INIT=\"$M/mem/sy_scan.hex\" \
  -G KOFS_INIT=\"$M/mem/sy_kofs.hex\"; hierarchy -top nexys_a7_synth_top; write_rtlil -readable $O/nospec.il"
"$YOSYS" -q -l "$O/synth_nospec.log" -p "read_rtlil $O/nospec.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_synth_top; \
    tee -q -o $O/stat_nospec.txt stat; write_json $O/net_nospec.json"
grep -E "PACKAGE_PIN|create_clock" synth/constraints/nexys_a7_synth.xdc | sed 's/ PULLUP true//' > "$O/pnr.xdc"
for S in $SEEDS; do
    "$NEXTPNR" --chipdb "$CHIPDB" --xdc "$O/pnr.xdc" --json "$O/net_nospec.json" --freq 100 --seed "$S" \
        --report "$O/report_s$S.json" -l "$O/pnr_s$S.log" > /dev/null 2>&1 || echo "nextpnr failed (seed $S)"
    echo "seed $S: $(grep -E 'Max frequency' "$O/pnr_s$S.log" | tail -1 | sed 's/.*: //')"
done
grep -A40 "Number of cells" "$O/stat_flat.txt" | head -45
head -30 "$O/paths.txt"
