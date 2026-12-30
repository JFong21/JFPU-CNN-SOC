#!/usr/bin/env bash
# Size and timing estimate of the key-value store board top without Vivado (study/timing's
# open-source flow; native Yosys from study/timing/setup.sh). Estimates, not sign-off: docs/learn/31.
#   kvs/scripts/est.sh      -> build/timing/kvs/
#   stat_flat.txt  cells (flattened)      paths.txt   depth.py's worst paths by block pair
#   blocks.txt     per-block LUT/FF/BRAM  (raw depth x 0.865 = calibrated Vivado post-synth estimate)
# The MIG is study/timing/soc/mig_stub.sv: its own ~6k LUTs are not counted.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
T=$R/study/timing; S=$T/soc
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/kvs; mkdir -p "$O"
cd "$R"          # yowasp (WebAssembly) only sees files under the directory it starts in
# the stand-in MMCM takes integer parameters
sed -E '/MMCME2_BASE #\(/,/\) u_mmcm/ s/\(([0-9]+)\.[0-9]+\)/(\1)/' kvs/board/nexys_a7_kv_top.sv > "$O/kv_top_est.sv"
NET="$(for f in net_pkg rmii_rx rmii_tx net_rx net_engine net_ram net_stack; do printf 'netstack/rtl/%s.sv ' $f; done)"
SRCS="$NET$(sed 's#^#kvs/rtl/#' kvs/rtl/kvs.f | tr '\n' ' ') rtl/ddr/async_fifo.sv rtl/ddr/ddr_bridge.sv"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare --unroll-limit=10000000 -DSYNTHESIS \
  $SRCS ${O#$R/}/kv_top_est.sv ${S#$R/}/mig_stub.sv ${S#$R/}/prims.sv --top nexys_a7_kv_top; \
  hierarchy -top nexys_a7_kv_top; delete MMCME2_BASE BUFG ODDR IOBUF; write_rtlil -readable $O/kvs.il"
"$YOSYS" -q -l "$O/synth_flat.log" -p "read_rtlil $O/kvs.il; synth_xilinx -flatten -abc9 -arch xc7 -top nexys_a7_kv_top; \
    tee -q -o $O/stat_flat.txt stat; write_json $O/net.json"
python3 "$T/depth.py" "$O/net.json" nexys_a7_kv_top -n 3000 > "$O/paths_all.txt"
python3 "$T/group.py" "$O/kvs.il" 20 < "$O/paths_all.txt" > "$O/paths.txt"
"$YOSYS" -q -l "$O/synth_hier.log" -p "read_rtlil $O/kvs.il; synth_xilinx -abc9 -arch xc7 -top nexys_a7_kv_top; \
    tee -q -o $O/stat_hier.txt stat"
python3 "$T/hier.py" "$O/stat_hier.txt" nexys_a7_kv_top 300 4 > "$O/blocks.txt" 2>/dev/null || true
grep -A40 "Number of cells" "$O/stat_flat.txt" | head -45
head -30 "$O/paths.txt"
