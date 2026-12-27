#!/usr/bin/env bash
# The GPS unit (gps_unit: netstack UDP input + clock-crossing FIFO + gps_core, guide 56) alone
# through synthesis: size and the worst post-synth paths.
#   study/timing/gps/run_gps.sh   -> build/timing/gps/{stat.txt,paths_all.txt,paths.txt}
# Same flow as nic/run_nic.sh: yowasp read_slang elaborates, native Yosys 0.60 runs synth_xilinx,
# depth.py estimates the paths (raw x 0.865 is the calibrated Vivado post-synth estimate, guide 31).
# The bus ports and RMII pins are left unregistered, so paths from/to them are only half-paths;
# rows that start in one clock domain and end in the other are synchronizer inputs, not real paths.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
TOP=${TOP:-gps_unit}
O=$R/build/timing/gps/$TOP; mkdir -p "$O"
cd "$R"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare -DSYNTHESIS \
  netstack/rtl/net_pkg.sv netstack/rtl/rmii_rx.sv netstack/rtl/rmii_tx.sv netstack/rtl/net_rx.sv \
  netstack/rtl/net_engine.sv netstack/rtl/net_ram.sv netstack/rtl/net_stack.sv rtl/ddr/async_fifo.sv \
  gps/rtl/gps_pkg.sv gps/rtl/gps_ca.sv gps/rtl/gps_chan.sv gps/rtl/gps_loop.sv gps/rtl/gps_acq.sv \
  gps/rtl/gps_core.sv gps/rtl/gps_udp.sv gps/rtl/gps_unit.sv --top $TOP; hierarchy -top $TOP; \
  write_rtlil -readable $O/gps.il"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/gps.il; synth_xilinx -flatten -abc9 -arch xc7 -top $TOP; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
python3 "$HERE/../depth.py" "$O/net.json" "$TOP" -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/gps.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
