#!/usr/bin/env bash
# Open-source size and delay estimate of the fabric (Yosys synth_xilinx for the Artix-7, then
# study/timing/depth.py). Estimates, not sign-off: docs/learn/31. Needs only a Yosys with
# synth_xilinx (Ubuntu's apt yosys 0.33 works); -abc9 can't map the fabric, whose routing has
# combinational loops by design, so the board top uses plain abc.
#   efpga/scripts/est.sh            -> build/timing/efpga/
#   board_stat.txt   cells of the whole board top (LUTs, flip-flops)
#   tile_stat.txt    cells of one tile
#   elements.txt     depth.py on scripts/ef_mux_est.sv: one wire mux, one BLE input mux, one LUT,
#                    each between flip-flops (the numbers behind flow/device.py's Delays)
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); M=$(cd "$HERE/.." && pwd); R=$(cd "$M/.." && pwd)
YOSYS=${YOSYS:-yosys}
O=$R/build/timing/efpga; mkdir -p "$O"
"$YOSYS" -q -l "$O/mux.log" -p "read_verilog -sv $M/scripts/ef_mux_est.sv; \
    synth_xilinx -flatten -abc9 -arch xc7 -top ef_mux_est; write_json $O/mux.json"
python3 "$R/study/timing/depth.py" "$O/mux.json" ef_mux_est -n 50 | grep -v 'port:' > "$O/elements.txt"
"$YOSYS" -q -l "$O/tile.log" -p "read_verilog -sv $M/rtl/ef_tile.sv; synth_xilinx -flatten -arch xc7 -top ef_tile; \
    tee -q -o $O/tile_stat.txt stat" > /dev/null 2>&1
"$YOSYS" -q -l "$O/board.log" -p "read_verilog -sv $R/la/rtl/la_uart.sv $M/rtl/ef_loader.sv $M/rtl/ef_tile.sv \
    $M/rtl/ef_fabric.sv $M/board/nexys_a7_ef_top.sv; synth_xilinx -flatten -arch xc7 -top nexys_a7_ef_top; \
    tee -q -o $O/board_stat.txt stat" > /dev/null 2>&1
echo "== one tile";        grep -E "LUT[1-6] |FD[CPRS]E|MUXF" "$O/tile_stat.txt"
echo "== board top";       grep -E "Number of cells|LUT[1-6] |FD[CPRS]E|MUXF|RAMB|CARRY" "$O/board_stat.txt"
echo "== elements (ns between flip-flops, incl. clock-to-out and setup)"; cat "$O/elements.txt"
