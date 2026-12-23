#!/usr/bin/env bash
# Detector build (nexys_a7_det_top, -prog detect) through synthesis only.
#   soc/run_soc.sh [wmem=1] [hier]     -> build/timing/soc_wmem<W>/
#   stat_flat.txt  cell counts, flattened (what the board gets)
#   paths.txt      depth.py's worst paths, grouped by start -> end block (post-synth estimate)
#   stat_hier.txt  with "hier": a second run that keeps the hierarchy, for hier.py's per-block table
# read_slang (yowasp Yosys) elaborates the SystemVerilog; native Yosys does synth_xilinx (ABC can't
# run under WebAssembly). The hand-off is RTLIL written with -readable, which Yosys 0.60 can read.
# The MIG is replaced by soc/mig_stub.sv (its own logic is not counted); two files get small
# estimation-only edits (soc/mk_est_copies.py), the repo's RTL is not touched.
set -euo pipefail
WMEM=${1:-1}; MODE=${2:-flat}
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/soc_wmem$WMEM; mkdir -p "$O"
python3 "$HERE/mk_est_copies.py" "$R" "$O"
cd "$R"; C=ip/riscv-core
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=1000000 -DSYNTHESIS \
  -I beamformer/rtl -I spectro/rtl -I kws/rtl \
  $(sed "s#^#$C/#" $C/rv32i_core.f | tr '\n' ' ') $(sed "s#rtl/video_eth.sv#$O/video_eth_est.sv#" rtl/soc.f | tr '\n' ' ') \
  $O/det_top_est.sv $HERE/mig_stub.sv $HERE/prims.sv --top nexys_a7_det_top \
  -G FW_HEX=\"$R/fw/hex/detect.hex\" -G WEIGHT_INIT=\"$R/mem/weights.hex\" -G BIAS_INIT=\"$R/mem/bias.hex\" \
  -G IMAGE_INIT=\"$R/mem/images.hex\" -G SND_COEF=\"$R/beamformer/mem/fir_coef.hex\" \
  -G SND_DELAY=\"$R/beamformer/mem/delay_tab_ring.hex\" -G SND_RING=1 -G CLK_MHZ=100 -G WMEM=$WMEM; \
  hierarchy -top nexys_a7_det_top; delete MMCME2_BASE BUFG ODDR IOBUF; write_rtlil -readable $O/det.il"
if [ "$MODE" = hier ]; then
    "$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/det.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_det_top; \
        tee -q -o $O/stat_hier.txt stat"
    python3 "$HERE/../hier.py" "$O/stat_hier.txt" nexys_a7_det_top 300 4
else
    "$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/det.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_det_top; \
        tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
    python3 "$HERE/../depth.py" "$O/net.json" nexys_a7_det_top -n 4000 > "$O/paths_all.txt"
    python3 "$HERE/../group.py" "$O/det.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
fi
