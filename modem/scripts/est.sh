#!/usr/bin/env bash
# Size and timing estimate of the modem's board top without Vivado (study/timing's open-source
# flow; tools from study/timing/setup.sh). Estimates, not sign-off: docs/learn/31.
#   modem/scripts/est.sh [seeds]      -> build/timing/modem/
#   stat_flat.txt  cells (flattened)        paths.txt   depth.py's worst paths by block pair
#   blocks.txt     per-block LUT/FF/DSP/BRAM  pnr_s<N>.log nextpnr-xilinx (its "Max frequency")
set -euo pipefail
SEEDS=${1:-"1 2 3"}
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
NEXTPNR=${NEXTPNR:-$TOOLS/nextpnr-xilinx/build/nextpnr-xilinx}; CHIPDB=${CHIPDB:-$TOOLS/xc7a100t.bin}
O=$R/build/timing/modem; mkdir -p "$O"
cd "$R"          # yowasp (WebAssembly) only sees files under the directory it starts in
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=1000000 -DSYNTHESIS \
  -DBF_NMIC_OVERRIDE=2 -I modem/rtl -I beamformer/rtl -I spectro/rtl \
  $(sed -e 's#^\.\./##' -e 's#^rtl/#modem/rtl/#' modem/rtl/am.f | tr '\n' ' ') modem/board/nexys_a7_modem_top.sv \
  --top nexys_a7_modem_top \
  -G COEF_INIT=\"$R/beamformer/mem/fir_coef.hex\" -G TW_INIT=\"$R/spectro/mem/sp_twiddle.hex\" \
  -G COMB_INIT=\"$M/mem/am_comb.hex\" -G VDL_INIT=\"$M/mem/am_vdl.hex\" -G COS_INIT=\"$M/mem/am_cos.hex\" \
  -G PRE_INIT=\"$M/mem/am_pre.hex\" -G REF_INIT=\"$M/mem/am_ref.hex\" -G ILV_INIT=\"$M/mem/am_ilv.hex\"; \
  hierarchy -top nexys_a7_modem_top; write_rtlil -readable $O/modem.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/modem.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_modem_top; \
    tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" nexys_a7_modem_top -n 3000 > "$O/paths_all.txt"
python3 "$T/group.py" "$O/modem.il" 20 < "$O/paths_all.txt" > "$O/paths.txt"
"$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/modem.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_modem_top; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$T/hier.py" "$O/stat_hier.txt" nexys_a7_modem_top 300 4 > "$O/blocks.txt" || true
# nextpnr-xilinx reads pins and the clock from the XDC; it ignores the false paths
grep -E "PACKAGE_PIN|create_clock" modem/constraints/nexys_a7_modem.xdc > "$O/pnr.xdc"
for S in $SEEDS; do
    "$NEXTPNR" --chipdb "$CHIPDB" --xdc "$O/pnr.xdc" --json "$O/net.json" --freq 100 --seed "$S" \
        --report "$O/report_s$S.json" -l "$O/pnr_s$S.log" > /dev/null 2>&1 || echo "nextpnr failed (seed $S)"
    echo "seed $S: $(grep -E 'Max frequency' "$O/pnr_s$S.log" | tail -1 | sed 's/.*: //')"
done
grep -A40 "Number of cells" "$O/stat_flat.txt" | head -45
head -30 "$O/paths.txt"
