# The FPGA inside the FPGA (docs/learn/63-fpga-in-an-fpga.md): a small LUT fabric in RTL, its
# loader on the USB-UART, and an open-source flow that turns Verilog into a bitstream for it.
#
#   make test        flow + fabric model + RTL fabric + board top + formal proofs (~10 min)
#   make lint        Verilator lint of the board top
#   make examples    every example through the flow -> build/<name>.jfb, .rpt, .svg
#   make prove       formal equivalence of every example's bitstream with its Verilog
#   make est         open-source size and delay estimate -> ../build/timing/efpga
#   make bit         Vivado bitstream of the fabric itself (needs Vivado 2023.2)
#   make fabric-sta  after bit + examples: each example timed by Vivado on the routed board
#                    (scripts/fabric_sta.tcl, the bitstream as case analysis) -> build/<name>.fabric_sta.txt,
#                    .fabric_ends.csv; refit the delays: python3 flow/calibrate.py build/*.fabric_ends.csv
# One design:  python3 flow/efflow.py my.v --top my --pins my.pins -o build/my.jfb
# On the board: python3 host/efprog.py --port COM6 program build/my.jfb
PY ?= python3
EXAMPLES = blinky adder knight hexcount lock mult
RTL = ../la/rtl/la_uart.sv rtl/ef_loader.sv rtl/ef_tile.sv rtl/ef_fabric.sv board/nexys_a7_ef_top.sv

.PHONY: test lint examples prove est bit fabric-sta
test:
	$(PY) -m pytest -q -rs dv/test_ef.py

lint:
	verilator --lint-only -Wall -Wno-UNOPTFLAT -Wno-GENUNNAMED $(RTL) --top-module nexys_a7_ef_top

examples:
	mkdir -p build
	for e in $(EXAMPLES); do $(PY) flow/efflow.py examples/$$e.v --top $$e --pins examples/$$e.pins -o build/$$e.jfb || exit 1; done

# hexcount at its test size: PDR proves it in seconds; with its 16- and 10-bit counters it takes far longer
prove:
	for e in $(filter-out hexcount,$(EXAMPLES)); do echo "== $$e"; $(PY) flow/efprove.py examples/$$e.v --top $$e --pins examples/$$e.pins || exit 1; done
	echo "== hexcount"; $(PY) flow/efprove.py examples/hexcount.v --top hexcount --pins examples/hexcount.pins -P AUTO=6 -P REFRESH=4

est:
	bash scripts/est.sh

bit:
	vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl

# Vivado's own post-route timing of each example's bitstream (the board XDC can't time fabric
# designs: setup between fabric flip-flops is a false path there). Needs build/post_route.dcp.
fabric-sta:
	for e in $(EXAMPLES); do $(PY) flow/casefile.py build/$$e.jfb || exit 1; \
		vivado -mode batch -nojournal -log build/$$e.fabric_sta.log -source scripts/fabric_sta.tcl -tclargs build/$$e.case.tcl || exit 1; done
	cat build/*.fabric_sta.txt
