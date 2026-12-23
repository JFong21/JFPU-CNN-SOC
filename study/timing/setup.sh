#!/usr/bin/env bash
# Builds the open-source Xilinx 7-series flow used by study/timing into $TOOLS (default ~/fpga-tools).
# Takes ~40 min on 4 cores, ~6 GB of disk: Yosys 0.60 from source (native, so it has ABC: the
# pip/WebAssembly Yosys can't run synth_xilinx's ABC step), sv2v (a release binary), and
# nextpnr-xilinx (openXC7) with a chip database for the XC7A100T built from prjxray-db.
# Also needs yowasp-yosys (formal/setup.sh) for read_slang.
set -euo pipefail
TOOLS=${TOOLS:-$HOME/fpga-tools}; mkdir -p "$TOOLS"; cd "$TOOLS"
apt-get install -y bison flex libreadline-dev tcl-dev libffi-dev gawk zlib1g-dev cmake \
    libboost-all-dev libeigen3-dev python3-dev pypy3 build-essential
[ -d yosys ] || git clone --depth 1 --branch v0.60 https://github.com/YosysHQ/yosys
(cd yosys && git submodule update --init --depth 1 && make config-gcc && make -j"$(nproc)" ENABLE_TCL=0)
[ -x sv2v ] || { curl -sSL -o sv2v.zip https://github.com/zachjs/sv2v/releases/latest/download/sv2v-Linux.zip \
                 && unzip -o -q sv2v.zip && cp sv2v-Linux/sv2v . ; }
[ -d nextpnr-xilinx ] || git clone --depth 1 https://github.com/openXC7/nextpnr-xilinx
cd nextpnr-xilinx
git submodule update --init --depth 1 xilinx/external/prjxray-db xilinx/external/nextpnr-xilinx-meta
mkdir -p build && (cd build && cmake -DARCH=xilinx -DBUILD_GUI=OFF -DBUILD_PYTHON=OFF -DCMAKE_BUILD_TYPE=Release .. && make -j"$(nproc)")
if [ ! -f "$TOOLS/xc7a100t.bin" ]; then
    pypy3 xilinx/python/bbaexport.py --device xc7a100tcsg324-1 --bba "$TOOLS/xc7a100t.bba"   # ~6 min
    build/bbasm --l "$TOOLS/xc7a100t.bba" "$TOOLS/xc7a100t.bin" && rm "$TOOLS/xc7a100t.bba"
fi
echo "tools in $TOOLS"
