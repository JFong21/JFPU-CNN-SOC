#!/usr/bin/env bash
# The matrix-vector engine (mve, LLM build) alone through synthesis: size and the worst post-synth paths.
#   study/timing/llm/run_mve.sh   -> build/timing/llm/{stat.txt,paths_all.txt,paths.txt}
# Same flow as soc/run_soc.sh: yowasp read_slang elaborates, native Yosys 0.60 runs synth_xilinx,
# depth.py estimates the paths (raw x 0.865 is the calibrated Vivado post-synth estimate, guide 31).
# The unit's ports are left unregistered, so paths from/to the bus and DDR ports are only
# half-paths here.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/llm; mkdir -p "$O"
cd "$R"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=1000000 -DSYNTHESIS \
  $(sed 's#^#llm/#' llm/rtl/llm.f | tr '\n' ' ') --top mve; hierarchy -top mve; write_rtlil -readable $O/mve.il"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/mve.il; synth_xilinx -flatten -abc9 -arch xc7 -top mve; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
python3 "$HERE/../depth.py" "$O/net.json" mve -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/mve.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
