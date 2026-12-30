#!/usr/bin/env bash
# Size and timing estimate of the SAT solver board top without Vivado (study/timing's open-source
# flow; native Yosys from study/timing/setup.sh). Estimates, not sign-off: docs/learn/31.
#   sat/scripts/est.sh      -> build/timing/sat/
#   stat_flat.txt  cells (flattened)      paths.txt   depth.py's worst paths by block pair
#   blocks.txt     per-block LUT/FF/BRAM  (raw depth x 0.865 = calibrated Vivado post-synth estimate)
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/sat; mkdir -p "$O"
cd "$R"          # yowasp (WebAssembly) only sees files under the directory it starts in
SRCS="$(sed 's#^#sat/rtl/#' sat/rtl/board.f | tr '\n' ' ') chesshw/rtl/ch_uart.sv synth/rtl/sy_ps2.sv"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=10000000 -DSYNTHESIS -DSAT_NO_MMCM \
  -I sat/rtl -I chesshw/rtl $SRCS sat/board/nexys_a7_sat_top.sv --top nexys_a7_sat_top; \
  hierarchy -top nexys_a7_sat_top; write_rtlil -readable $O/sat.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/sat.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_sat_top; \
    tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" nexys_a7_sat_top -n 3000 > "$O/paths_all.txt"
python3 "$T/group.py" "$O/sat.il" 20 < "$O/paths_all.txt" > "$O/paths.txt"
"$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/sat.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_sat_top; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$T/hier.py" "$O/stat_hier.txt" nexys_a7_sat_top 300 4 > "$O/blocks.txt" 2>/dev/null || true
grep -E "LUT|FD|RAM|DSP|CARRY" "$O/stat_flat.txt" || true
head -30 "$O/paths.txt"
