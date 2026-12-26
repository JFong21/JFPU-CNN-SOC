#!/usr/bin/env bash
# The learning build's board top (nexys_a7_learn_top, -prog learn, guide 51) through synthesis.
#   study/timing/learn/run_learn_top.sh   -> build/timing/learn_top/ (~3 min)
#   stat_flat.txt  cell counts, flattened (what the board gets)
#   paths.txt      depth.py's worst paths, grouped by start -> end block (raw x 0.865 is the
#                  calibrated Vivado post-synth estimate, guide 31)
# Same flow as llm/run_llm_top.sh: yowasp read_slang elaborates, native Yosys 0.60 runs synth_xilinx;
# the board top's two-reset flop gets soc/mk_est_copies.py's estimation-only edit. No MIG here.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd); S=$HERE/../soc
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/learn_top; mkdir -p "$O"
python3 "$S/mk_est_copies.py" "$R" "$O" learn
cd "$R"; C=ip/riscv-core
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=1000000 -DSYNTHESIS \
  -I beamformer/rtl -I spectro/rtl -I kws/rtl \
  $(sed "s#^#$C/#" $C/rv32i_core.f | tr '\n' ' ') $(sed "s#rtl/video_eth.sv#$O/video_eth_est.sv#" rtl/soc.f | tr '\n' ' ') \
  $O/learn_top_est.sv $S/prims.sv --top nexys_a7_learn_top \
  -G FW_HEX=\"$R/fw/hex/learn.hex\" -G WEIGHT_INIT=\"$R/mem/weights.hex\" -G BIAS_INIT=\"$R/mem/bias.hex\" \
  -G IMAGE_INIT=\"$R/mem/learn/images.hex\" -G CLK_MHZ=100; \
  hierarchy -top nexys_a7_learn_top; delete MMCME2_BASE BUFG ODDR IOBUF; write_rtlil -readable $O/learn.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/learn.il; setattr -set fsm_encoding \"none\" w:*; \
    synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_learn_top; tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$HERE/../depth.py" "$O/net.json" nexys_a7_learn_top -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/learn.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
