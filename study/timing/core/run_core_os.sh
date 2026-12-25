#!/usr/bin/env bash
# The core built for an operating system, out of context: rv32i_core with 256+256-set caches,
# IMEM_SYNC = DMEM_SYNC = 1 and the given MMU / A_EXT, at one commit of ip/riscv-core.
#   core/run_core_os.sh <commit> <MMU> <A_EXT> ["seeds"]      e.g. core/run_core_os.sh HEAD 1 1 "1 2"
# The SystemVerilog goes through read_slang (yowasp-yosys, formal/setup.sh): sv2v can't take the
# MMU's arrays of structs. Then the native Yosys, depth.py and nextpnr as in run_core.sh.
# Results: build/timing/core_os/<commit>_m<MMU>a<A_EXT>/ (stat.txt, paths.txt, pnr_s<N>.log)
set -euo pipefail
C=$1; M=$2; A=$3; SEEDS=${4:-""}
HERE=$(cd "$(dirname "$0")" && pwd); ROOT=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}
YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
NEXTPNR=${NEXTPNR:-$TOOLS/nextpnr-xilinx/build/nextpnr-xilinx}; CHIPDB=${CHIPDB:-$TOOLS/xc7a100t.bin}
OUT=$ROOT/build/timing/core_os/${C}_m${M}a${A}; SRC=$OUT/src
rm -rf "$SRC"; mkdir -p "$SRC"
git -C "$ROOT/ip/riscv-core" archive "$C" | tar -x -C "$SRC"
cp "$HERE/core_wrap_os.sv" "$SRC/"
cd "$SRC"     # yowasp-yosys reads only files under the current directory
yowasp-yosys -q -p "read_slang -j 1 $(tr '\n' ' ' < rv32i_core.f) core_wrap_os.sv --top core_wrap -G MMU=$M -G A_EXT=$A; \
    setattr -set fsm_encoding \"none\" w:*; write_rtlil -readable $OUT/front.il" > "$OUT/front.log" 2>&1
"$YOSYS" -q -l "$OUT/yosys.log" -p "read_rtlil $OUT/front.il; \
    synth_xilinx -flatten -abc9 -arch xc7 -top core_wrap; tee -q -o $OUT/stat.txt stat; write_json $OUT/net.json"
python3 "$HERE/../depth.py" "$OUT/net.json" core_wrap -n 10 > "$OUT/paths.txt"
echo "$C MMU=$M A_EXT=$A post-synth estimate: $(head -1 "$OUT/paths.txt")"
for S in $SEEDS; do
    "$NEXTPNR" --chipdb "$CHIPDB" --xdc "$HERE/wrap.xdc" --json "$OUT/net.json" --freq 100 --seed "$S" \
        -l "$OUT/pnr_s$S.log" > /dev/null 2>&1 || echo "nextpnr failed (seed $S)"
    echo "$C MMU=$M A_EXT=$A seed $S: $(grep -E 'Max frequency' "$OUT/pnr_s$S.log" | tail -1 | sed 's/.*: //')"
done
