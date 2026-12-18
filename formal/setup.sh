#!/usr/bin/env bash
# Installs the open-source formal tools into a Linux machine or the cloud container.
#   yowasp-yosys  Yosys 0.5x+ with the slang SystemVerilog frontend, SymbiYosys (sby) and
#                 yosys-smtbmc, as a Python package (WebAssembly, so no compiler needed)
#   yices-solver  the Yices 2 SMT solver, the engine every .sby here uses
# The yowasp tools are named yowasp-*; sby calls plain "yosys", "yosys-smtbmc" and
# "yosys-abc", so this links those names to them. Run with sudo if /usr/local/bin needs it.
set -euo pipefail
pip install yowasp-yosys yices-solver
bin=$(dirname "$(command -v yowasp-yosys)")
for t in yosys yosys-smtbmc yosys-witness sby; do
    ln -sf "$bin/yowasp-$t" "$bin/$t"
done
yosys -V
sby --help > /dev/null && echo "sby ok"
yices --version | head -1
