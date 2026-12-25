#!/usr/bin/env bash
# The graphics unit (gfx_unit) alone through synthesis: size and the worst post-synth paths.
#   study/timing/gfx/run_gfx.sh   -> build/timing/gfx/{stat.txt,paths_all.txt,paths.txt}
# Same flow as soc/run_soc.sh: yowasp read_slang elaborates, native Yosys 0.60 runs synth_xilinx,
# depth.py estimates the paths (raw x 0.865 is the calibrated Vivado post-synth estimate, guide 31).
# The unit's ports are left unregistered, so paths from/to the bus and DDR ports are only
# half-paths here.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/gfx; mkdir -p "$O"
cd "$R"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=1000000 -DSYNTHESIS \
  $(sed 's#^#gfx/#' gfx/rtl/gfx.f | tr '\n' ' ') --top gfx_unit; hierarchy -top gfx_unit; write_rtlil -readable $O/gfx.il"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/gfx.il; synth_xilinx -flatten -abc9 -arch xc7 -top gfx_unit; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
python3 "$HERE/../depth.py" "$O/net.json" gfx_unit -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/gfx.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
