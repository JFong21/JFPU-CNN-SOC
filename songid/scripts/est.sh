#!/usr/bin/env bash
# Size and timing estimate of the song recognizer board top without Vivado (study/timing's open-source
# flow; tools from study/timing/setup.sh). Estimates, not sign-off: docs/learn/31.
#   songid/scripts/est.sh [seeds]      -> build/timing/songid/
#   stat_flat.txt  cells (flattened)        paths.txt   depth.py's worst paths by block pair
#   blocks.txt     per-block LUT/FF/DSP/BRAM  pnr_s<N>.log nextpnr-xilinx, if it is installed
set -euo pipefail
SEEDS=${1:-"1"}
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
NEXTPNR=${NEXTPNR:-$TOOLS/nextpnr-xilinx/build/nextpnr-xilinx}; CHIPDB=${CHIPDB:-$TOOLS/xc7a100t.bin}
O=$R/build/timing/songid; mkdir -p "$O"
cd "$R"          # yowasp (WebAssembly) only sees files under the directory it starts in
NET="$(for f in net_pkg rmii_rx rmii_tx net_rx net_engine net_ram net_stack; do printf 'netstack/rtl/%s.sv ' $f; done)"
BF="beamformer/rtl/bf_pkg.sv beamformer/rtl/pdm_rx.sv beamformer/rtl/cic_decim.sv beamformer/rtl/fir_dc.sv "
SRCS="$NET$BF spectro/rtl/sp_pkg.sv spectro/rtl/sp_fft.sv $(sed 's#^#songid/rtl/#' songid/rtl/songid.f | tr '\n' ' ')"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=10000000 -DSYNTHESIS -DOSS_EST \
  -DBF_NMIC_OVERRIDE=2 -I songid/rtl -I spectro/rtl -I beamformer/rtl -I chesshw/rtl \
  $SRCS songid/rtl/si_udp.sv songid/board/nexys_a7_si_top.sv --top nexys_a7_si_top \
  -G COEF_INIT=\"$R/beamformer/mem/fir_coef.hex\" -G TW_INIT=\"$R/spectro/mem/sp_twiddle.hex\"; \
  hierarchy -top nexys_a7_si_top; write_rtlil -readable $O/songid.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/songid.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_si_top; \
    tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" nexys_a7_si_top -n 3000 > "$O/paths_all.txt"
python3 "$T/group.py" "$O/songid.il" 20 < "$O/paths_all.txt" > "$O/paths.txt"
"$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/songid.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_si_top; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$T/hier.py" "$O/stat_hier.txt" nexys_a7_si_top 300 4 > "$O/blocks.txt" 2>/dev/null || true
if [ -x "$NEXTPNR" ] && [ -f "$CHIPDB" ]; then
    grep -E "PACKAGE_PIN|create_clock" songid/constraints/nexys_a7_si.xdc | sed 's/ PULLUP true//' > "$O/pnr.xdc"
    for S in $SEEDS; do
        "$NEXTPNR" --chipdb "$CHIPDB" --xdc "$O/pnr.xdc" --json "$O/net.json" --freq 50 --seed "$S" \
            --report "$O/report_s$S.json" -l "$O/pnr_s$S.log" > /dev/null 2>&1 || echo "nextpnr failed (seed $S)"
        echo "seed $S: $(grep -E 'Max frequency' "$O/pnr_s$S.log" | tail -1 | sed 's/.*: //')"
    done
fi
grep -A40 "Number of cells" "$O/stat_flat.txt" | head -45
head -30 "$O/paths.txt"
