#!/usr/bin/env bash
# Core out of context: synthesize rv32i_core at one commit, estimate its paths, place and route it.
#   core/run_core.sh <commit> <imem_sync> <dmem_sync> ["seeds"]      e.g. core/run_core.sh 85dfa65 1 1 "1 2 3"
# DEBUG=1 in the environment builds the core's JTAG debug module (cores that have one).
# The commit is looked up in ip/riscv-core. Results: build/timing/core/<commit>_i<I>d<D>/
#   stat.txt   cell counts            paths.txt  depth.py's worst paths (post-synth estimate)
#   pnr_s<N>.log  nextpnr-xilinx with seed N (its "Max frequency" line is the post-route estimate)
set -euo pipefail
C=$1; I=$2; D=$3; SEEDS=${4:-"1 2 3"}
HERE=$(cd "$(dirname "$0")" && pwd); ROOT=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}
YOSYS=${YOSYS:-$TOOLS/yosys/yosys}; SV2V=${SV2V:-$TOOLS/sv2v}
NEXTPNR=${NEXTPNR:-$TOOLS/nextpnr-xilinx/build/nextpnr-xilinx}; CHIPDB=${CHIPDB:-$TOOLS/xc7a100t.bin}
OUT=$ROOT/build/timing/core/${C}_i${I}d${D}; SRC=$OUT/src
rm -rf "$SRC"; mkdir -p "$SRC"
git -C "$ROOT/ip/riscv-core" archive "$C" | tar -x -C "$SRC"
IRQ=""; grep -q irq_ext_i "$SRC/rtl/rv32i_core.sv" && IRQ=".irq_ext_i(sh[37]),"
DBG=${DEBUG:-0}; DEFS=("-DIRQ=$IRQ" "-DDBGP=" "-DDBGPARAM=")
if grep -q jtag_tck "$SRC/rtl/rv32i_core.sv"; then
    DEFS=("-DIRQ=$IRQ" "-DHAS_DBG" "-DDBGPARAM=, .DEBUG($DBG)"
          "-DDBGP=.dbg_rst_n(rst_n), .jtag_tck(sh[34]), .jtag_tms(sh[35]), .jtag_tdi(sh[36]), .jtag_tdo(tdo), .ndmreset_o(ndm),")
elif [ "$DBG" = 1 ]; then echo "$C has no debug module"; exit 1; fi
[ "$DBG" = 1 ] && OUT=${OUT}_dbg && SRC=$OUT/src && rm -rf "$SRC" && mkdir -p "$SRC" && git -C "$ROOT/ip/riscv-core" archive "$C" | tar -x -C "$SRC"
cd "$SRC"     # IMEM_HEXFILE's default path is relative to the core's root
"$SV2V" "${DEFS[@]}" $(tr '\n' ' ' < rv32i_core.f) "$HERE/core_wrap.sv" > "$OUT/core.v"
"$YOSYS" -q -l "$OUT/yosys.log" -p "read_verilog $OUT/core.v; chparam -set IMEM_SYNC $I -set DMEM_SYNC $D core_wrap; \
    synth_xilinx -flatten -abc9 -arch xc7 -top core_wrap; tee -q -o $OUT/stat.txt stat; write_json $OUT/net.json"
python3 "$HERE/../depth.py" "$OUT/net.json" core_wrap -n 10 > "$OUT/paths.txt"
echo "$C i${I}d${D} post-synth estimate: $(head -1 "$OUT/paths.txt")"
for S in $SEEDS; do
    "$NEXTPNR" --chipdb "$CHIPDB" --xdc "$HERE/wrap.xdc" --json "$OUT/net.json" --freq 100 --seed "$S" \
        --report "$OUT/report_s$S.json" -l "$OUT/pnr_s$S.log" > /dev/null 2>&1 || echo "nextpnr failed (seed $S)"
    echo "$C i${I}d${D} seed $S: $(grep -E 'Max frequency' "$OUT/pnr_s$S.log" | tail -1 | sed 's/.*: //')"
done
