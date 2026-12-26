#!/usr/bin/env bash
# The on-device learning engine (learn/rtl/odl.sv, guide 50) alone through synthesis: size and the
# worst post-synth paths.
#   study/timing/learn/run_odl.sh   -> build/timing/learn/{stat.txt,paths_all.txt,paths.txt}
# Same flow as sboot/run_sboot.sh: yowasp read_slang elaborates, native Yosys 0.60 runs synth_xilinx,
# depth.py estimates the paths (raw x 0.865 is the calibrated Vivado post-synth estimate, guide 31).
# Default parameters (NSLOT=64, NIN=400), as in the LEARN=1 build.
# The bus ports are left unregistered, so paths from/to them are only half-paths here.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/learn; mkdir -p "$O"
cd "$R"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare -DSYNTHESIS \
  learn/rtl/odl.sv --top odl; hierarchy -top odl; write_rtlil -readable $O/odl.il"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/odl.il; synth_xilinx -flatten -abc9 -arch xc7 -top odl; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
python3 "$HERE/../depth.py" "$O/net.json" odl -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/odl.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
