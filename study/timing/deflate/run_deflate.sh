#!/usr/bin/env bash
# The gzip compressor's board top (deflate/board/nexys_a7_gzip_top.sv: netstack + dfl_udp +
# dfl_gzip) through synthesis: size and the worst post-synth paths. ESTIMATES, not Vivado: same
# flow as jpeg/run_jpeg.sh (guide 31): yowasp read_slang elaborates, native Yosys 0.60 runs
# synth_xilinx, depth.py estimates the paths (raw x 0.865 = the calibrated Vivado post-synth
# estimate, +-4% on the core it was fitted to; Yosys counts ~20% more LUTs than Vivado).
#   study/timing/deflate/run_deflate.sh   -> build/timing/deflate/{stat.txt,paths.txt}
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/deflate; mkdir -p "$O"
cd "$R"
NET="netstack/rtl/net_pkg.sv netstack/rtl/rmii_rx.sv netstack/rtl/rmii_tx.sv netstack/rtl/net_rx.sv \
     netstack/rtl/net_engine.sv netstack/rtl/net_ram.sv netstack/rtl/net_stack.sv"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=1000000 -DSYNTHESIS -DOSS_EST \
  $NET $(sed 's#^#deflate/rtl/#' deflate/rtl/deflate.f | tr '\n' ' ') deflate/board/nexys_a7_gzip_top.sv \
  --top nexys_a7_gzip_top; hierarchy -top nexys_a7_gzip_top; write_rtlil -readable $O/top.il"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/top.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_gzip_top; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
python3 "$HERE/../depth.py" "$O/net.json" nexys_a7_gzip_top -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/top.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
