#!/usr/bin/env bash
# The many-core chip (manycore/, guide 66) through synthesis: size and the worst post-synth
# paths. ESTIMATES, not Vivado: same flow as deflate/run_deflate.sh (guide 31): yowasp read_slang
# elaborates, native Yosys 0.60 runs synth_xilinx, depth.py estimates the paths (raw x 0.865 =
# the calibrated Vivado post-synth estimate, +-4% on the core it was fitted to; Yosys counts
# ~20% more LUTs than Vivado).
#   study/timing/manycore/run_manycore.sh [top]     top = board (default), router, tile
#     -> build/timing/manycore/<top>/{stat.txt,paths.txt}
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
WHAT=${1:-board}
O=$R/build/timing/manycore/$WHAT; mkdir -p "$O"
cd "$R"
make -s -C manycore/fw > /dev/null
CORE=$(sed 's#^#ip/riscv-core/#' ip/riscv-core/rv32i_core.f | tr '\n' ' ')
MC=$(sed 's#^#manycore/rtl/#' manycore/rtl/manycore.f | tr '\n' ' ')
case $WHAT in
  board)  TOP=nexys_a7_mc_top; G="-G HEX=\"manycore/fw/build/demo.hex\"";;
  router) TOP=noc_router; G="-G X=1 -G Y=1";;
  tile)   TOP=mc_tile; G="-G X=1 -G Y=1 -G HEX=\"manycore/fw/build/demo.hex\"";;
esac
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=1000000 -DSYNTHESIS -DOSS_EST \
  $CORE rtl/uart.sv $MC manycore/board/nexys_a7_mc_top.sv --top $TOP $G; hierarchy -top $TOP; write_rtlil -readable $O/top.il"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/top.il; synth_xilinx -flatten -abc9 -arch xc7 -top $TOP; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
grep -E "Number of cells|LUT[1-6]|FDCE|FDRE|FDPE|FDSE|RAMB|DSP48|RAM[0-9]+[MSX]|CARRY4" "$O/stat.txt" | head -40
python3 "$HERE/../depth.py" "$O/net.json" $TOP -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/top.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; head -40 "$O/paths.txt"
