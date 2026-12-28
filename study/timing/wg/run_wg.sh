#!/usr/bin/env bash
# The WireGuard unit (wg_unit, guide 62: netstack + clock crossing + wg_engine + x25519_core) alone
# through synthesis, and each crypto block on its own: size and the worst post-synth paths.
#   study/timing/wg/run_wg.sh   -> build/timing/wg/{stat.txt,hier.txt,paths.txt}
# Same flow as nic/run_nic.sh: yowasp read_slang elaborates, native Yosys 0.60 runs synth_xilinx,
# depth.py estimates the paths (raw x 0.865 is the calibrated Vivado post-synth estimate, guide 31).
# Bus ports and RMII pins are unregistered, so paths from/to them are half-paths; paths between
# eth_clk and the system clock are synchronizer first flops (no timing requirement).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/wg; mkdir -p "$O"
cd "$R"
SRC="rtl/soc_pkg.sv rtl/ddr/async_fifo.sv netstack/rtl/net_pkg.sv netstack/rtl/rmii_rx.sv netstack/rtl/rmii_tx.sv \
  netstack/rtl/net_rx.sv netstack/rtl/net_engine.sv netstack/rtl/net_ram.sv netstack/rtl/net_stack.sv \
  wg/rtl/chacha20_core.sv wg/rtl/poly1305_core.sv wg/rtl/wg_aead.sv wg/rtl/wg_replay.sv wg/rtl/wg_engine.sv \
  wg/rtl/x25519_core.sv wg/rtl/wg_unit.sv"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare -DSYNTHESIS $SRC --top wg_unit; \
  hierarchy -top wg_unit; write_rtlil -readable $O/wg.il"
yowasp-yosys -q -l "$O/read_h.log" -p "read_slang -j 1 --allow-use-before-declare --best-effort-hierarchy -DSYNTHESIS $SRC \
  --top wg_unit; hierarchy -top wg_unit; write_rtlil -readable $O/wg_h.il"
"$YOSYS" -q -l "$O/synth_h.log" -p "read_rtlil $O/wg_h.il; synth_xilinx -abc9 -arch xc7 -top wg_unit; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$HERE/../hier.py" "$O/stat_hier.txt" wg_unit 50 3 > "$O/hier.txt"; cat "$O/hier.txt"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/wg.il; synth_xilinx -flatten -abc9 -arch xc7 -top wg_unit; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
python3 "$HERE/../depth.py" "$O/net.json" wg_unit -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/wg.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
