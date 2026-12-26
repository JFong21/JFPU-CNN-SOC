#!/usr/bin/env bash
# The secure boot unit (sbu + sha256_core, guide 49) alone through synthesis: size and the worst
# post-synth paths.
#   study/timing/sboot/run_sboot.sh   -> build/timing/sboot/{stat.txt,paths_all.txt,paths.txt}
# Same flow as sd/run_sd.sh: yowasp read_slang elaborates, native Yosys 0.60 runs synth_xilinx,
# depth.py estimates the paths (raw x 0.865 is the calibrated Vivado post-synth estimate, guide 31).
# KEYHASH is the test key's hash, as in `make sb-test` (it is a constant: it costs a few LUTs of read mux).
# The bus ports are left unregistered, so paths from/to them are only half-paths here.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); R=$(cd "$HERE/../../.." && pwd)
TOOLS=${TOOLS:-$HOME/fpga-tools}; YOSYS=${YOSYS:-$TOOLS/yosys/yosys}
O=$R/build/timing/sboot; mkdir -p "$O"
cd "$R"
KH=$(python3 -c "import json;print(json.load(open('sboot/keys/TEST-ONLY-key.json'))['keyhash'])")
# a wrapper sets the parameters (a 256-bit -G value doesn't survive Yosys's command quoting)
W=build/timing/sboot/sbu_est.sv
sed -n '/^module sbu/,/^);/p' sboot/rtl/sbu.sv | sed -e 's/^module sbu *#(/module sbu_est/' -e '/parameter/d' \
  -e 's/^) *(/(/' > "$W"
printf '    sbu #(.KEYHASH(256'"'"'h%s), .MIN_SVN(32'"'"'d1)) u (.*);\nendmodule\n' "$KH" >> "$W"
yowasp-yosys -q -l "$O/read.log" -p "read_slang -j 1 --allow-use-before-declare -DSYNTHESIS \
  sboot/rtl/sha256_core.sv sboot/rtl/sbu.sv $W --top sbu_est; \
  hierarchy -top sbu_est; rename sbu_est sbu; write_rtlil -readable $O/sbu.il"
"$YOSYS" -q -l "$O/synth.log" -p "read_rtlil $O/sbu.il; synth_xilinx -flatten -abc9 -arch xc7 -top sbu; \
    tee -q -o $O/stat.txt stat; write_json $O/net.json"
python3 "$HERE/../depth.py" "$O/net.json" sbu -n 4000 > "$O/paths_all.txt"
python3 "$HERE/../group.py" "$O/sbu.il" 30 < "$O/paths_all.txt" > "$O/paths.txt"; cat "$O/paths.txt"
