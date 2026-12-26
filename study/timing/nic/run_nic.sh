#!/usr/bin/env bash
# The Ethernet controller (nic, guide 45) alone through synthesis: size and the worst post-synth
# paths in each clock domain.
#   study/timing/nic/run_nic.sh   -> build/timing/nic/{stat.txt,paths_all.txt,paths.txt}
# Same flow as sd/run_sd.sh: yowasp read_slang elaborates, native Yosys 0.60 runs synth_xilinx,
# depth.py estimates the paths (raw x 0.865 is the calibrated Vivado post-synth estimate, guide 31).
# The bus ports and RMII pins are left unregistered, so paths from/to them are only half-paths.
# depth.py doesn't know about clocks: a path that starts in one domain and ends in the other is a
# synchronizer's first flop (no timing requirement; the XDC would carry set_max_delay or
# set_false_path on them), so read those rows as "not a real path".
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/nic; mkdir -p "$O"
cd "$R"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare -DSYNTHESIS \
  netstack/rtl/net_pkg.sv netstack/rtl/rmii_rx.sv netstack/rtl/rmii_tx.sv \
  nic/rtl/nic_pkg.sv nic/rtl/nic_ram.sv nic/rtl/nic.sv --top nic; hierarchy -top nic; \
  write_rtlil -readable $O/nic.il"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/nic.il; synth_xilinx -flatten -abc9 -arch xc7 -top nic; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
python3 "$HERE/../depth.py" "$O/net.json" nic -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/nic.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
