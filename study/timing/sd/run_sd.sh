#!/usr/bin/env bash
# The microSD controller (sd_spi, guide 44) alone through synthesis: size and the worst post-synth
# paths, then nextpnr-xilinx place and route on the XC7A100T for a second (pessimistic) opinion.
#   study/timing/sd/run_sd.sh   -> build/timing/sd/{stat.txt,paths_all.txt,paths.txt,pnr.log}
# Same flow as gfx/run_gfx.sh: yowasp read_slang elaborates, native Yosys 0.60 runs synth_xilinx,
# depth.py estimates the paths (raw x 0.865 is the calibrated Vivado post-synth estimate, guide 31).
# The bus ports are left unregistered, so paths from/to them are only half-paths here.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/sd; mkdir -p "$O"
cd "$R"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare -DSYNTHESIS \
  sd/rtl/sd_pkg.sv sd/rtl/sd_spi.sv --top sd_spi; hierarchy -top sd_spi; write_rtlil -readable $O/sd.il"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/sd.il; synth_xilinx -flatten -abc9 -arch xc7 -top sd_spi; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
python3 "$HERE/../depth.py" "$O/net.json" sd_spi -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/sd.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
