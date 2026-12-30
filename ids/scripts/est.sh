#!/usr/bin/env bash
# Size and timing estimate of the network threat detector board top without Vivado
# (study/timing's open-source flow; native Yosys from study/timing/setup.sh). Estimates, not
# sign-off: docs/learn/31.
#   ids/scripts/est.sh      -> build/timing/ids/
#   stat_flat.txt  cells (flattened)      paths.txt   depth.py's worst paths by block pair
#   blocks.txt     per-block LUT/FF/BRAM  (raw depth x 0.865 = calibrated Vivado post-synth estimate)
# Blind spot (memory of the gzip build): Yosys makes LUT RAM where Vivado would build flip-flops
# for an array written in an always_ff with an async reset, or read by many readers. ids_* keeps
# every RAM in ids_ram (no reset) and the per-position masks in plain flops on purpose.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing; S=$T/soc
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/ids; mkdir -p "$O"
cd "$R"          # yowasp (WebAssembly) only sees files under the directory it starts in
NET="$(for f in net_pkg rmii_rx rmii_tx net_rx net_engine net_ram net_stack; do printf 'netstack/rtl/%s.sv ' $f; done)"
SRCS="$NET$(sed 's#^#ids/rtl/#' ids/rtl/ids.f | tr '\n' ' ') ids/board/nexys_a7_ids_top.sv"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=10000000 -DSYNTHESIS \
  -DOSS_EST $SRCS ${S#$R/}/prims.sv --top nexys_a7_ids_top; \
  hierarchy -top nexys_a7_ids_top; delete MMCME2_BASE BUFG ODDR IOBUF; write_rtlil -readable $O/ids.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/ids.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_ids_top; \
    tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" nexys_a7_ids_top -n 3000 > "$O/paths_all.txt"
python3 "$T/group.py" "$O/ids.il" 20 < "$O/paths_all.txt" > "$O/paths.txt"
"$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/ids.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_ids_top; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$T/hier.py" "$O/stat_hier.txt" nexys_a7_ids_top 300 4 > "$O/blocks.txt" 2>/dev/null || true
grep -E "cells|LUT|FD|RAM|CARRY|DSP" "$O/stat_flat.txt" | head -30 || true
head -30 "$O/paths.txt"
